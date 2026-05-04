/**
 * @file       esp8266_driver.c
 * @brief      ESP8266 WiFi 模块驱动 — 实现
 *
 * ═══════════════════════════════════════════════════════════════════════
 *   底层极简: 中断只做一件事，塞数据进环形缓冲区
 *   中层健壮: 暴力寻帧，不被垃圾数据干扰
 *   顶层清爽: 专注于协议解析和业务逻辑
 * ═══════════════════════════════════════════════════════════════════════
 */
#include "esp8266_driver.h"
#include "stm32f4xx_hal.h"
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"
#include <stdio.h>

/* 引用 CubeMX 生成的串口句柄 */
extern UART_HandleTypeDef huart3;

/* ESP 任务句柄定义（供其他文件通过 extern 引用） */
osThreadId_t g_task_esp_handle;

/* ================================================================ */
/* ===================== 1. 无锁环形缓冲区 ======================== */
/* ================================================================ */

static esp_ring_buffer_t s_rx_buf = {
    .buffer = {0},
    .pW = 0,
    .pR = 0
};

void esp_ring_buffer_write(unsigned char c)
{
    unsigned int wp = s_rx_buf.pW;
    unsigned int rp = s_rx_buf.pR;
    unsigned int next = (wp + 1) % ESP_BUFFER_SIZE;

    if (next != rp) {
        s_rx_buf.buffer[wp] = c;
        s_rx_buf.pW = next;
    }
}

int esp_ring_buffer_read(unsigned char *c)
{
    if (s_rx_buf.pR == s_rx_buf.pW) {
        return -1;
    }
    unsigned int rp = s_rx_buf.pR;
    *c = s_rx_buf.buffer[rp];
    s_rx_buf.pR = (rp + 1) % ESP_BUFFER_SIZE;
    return 0;
}

void esp_ring_buffer_clear(void)
{
    s_rx_buf.pR = s_rx_buf.pW;
}

/* ================================================================ */
/* ===================== 2. 硬件串口中断核心 ====================== */
/* ================================================================ */

void ESP8266_USART3_IRQHandler(void)
{
    if ((USART3->SR & (1U << 5)) != 0) {
        unsigned char c = (unsigned char)USART3->DR;
        esp_ring_buffer_write(c);
    }
}

/* ================================================================ */
/* ===================== 3. AT 指令发送与校验引擎 ================= */
/* ================================================================ */

/**
 * @brief  发送 AT 指令并等待期望响应
 *
 *   发送策略: 分两次发送 —— 第一次发指令本身，第二次发 \r\n
 *   这样完全避免 snprintf 和大栈帧变量，稳定性极高
 *
 * @param  cmd        AT 指令字符串（不含 \r\n）
 * @param  expected   期望在响应中出现的字符串
 * @param  timeout    超时时间 (ms)
 * @retval  1  成功 (收到 expected)
 * @retval  0  超时失败
 */
int esp8266_send_cmd_wait(const char *cmd, const char *expected, uint32_t timeout)
{
    esp_ring_buffer_clear();
    __HAL_UART_CLEAR_OREFLAG(&huart3);

    HAL_UART_Transmit(&huart3, (uint8_t *)cmd, strlen(cmd), 100);
    HAL_UART_Transmit(&huart3, (uint8_t *)"\r\n", 2, 50);

    char local_buf[512] = {0}; 
    int idx = 0;
    uint32_t start_time = osKernelGetTickCount();

    while ((osKernelGetTickCount() - start_time) < timeout) {
        unsigned char c;
        while (esp_ring_buffer_read(&c) == 0) {
            
            // 【🌟 终极防弹滤网：屏蔽一切幽灵乱码 🌟】
            // 只允许标准可打印字符 (32~126) 以及回车('\r')换行('\n')进入缓冲区
            // 彻底杜绝 \0 和高位二进制乱码导致 strstr 变瞎！
            if (c != '\r' && c != '\n' && (c < 32 || c > 126)) {
                continue; // 遇到乱码，直接扔掉，看都不看！
            }
            
            // 存入当前合法字符
            if (idx < sizeof(local_buf) - 1) {
                local_buf[idx++] = (char)c;
                local_buf[idx] = '\0';
            } else {
                // 滚动窗口防溢出
                int shift = sizeof(local_buf) / 2;
                memmove(local_buf, local_buf + shift, idx - shift);
                idx = idx - shift;
                local_buf[idx++] = (char)c;
                local_buf[idx] = '\0';
            }
            
            // 此时 local_buf 里干干净净，全是有效字母，strstr 绝对秒杀！
            if (strstr(local_buf, expected) != NULL) {
                return 1; 
            }
        }
        osDelay(1); 
    }
    
    printf("[ESP] CMD: %s\r\n", cmd);
    printf("[ESP] Timeout! Expected: %s\r\n", expected);
    printf("[ESP] Received clean: %s\r\n", local_buf); 
    return 0;
}

/* ================================================================ */
/* ===================== 4. 对外暴露的业务 API ==================== */
/* ================================================================ */

int ESP8266_Init_TCP_Server(void)
{
    printf("[ESP] Init start (115200 baud)...\r\n");

    if (!esp8266_send_cmd_wait("AT", "OK", 2000)) {
        printf("[ESP] ERR: AT test failed\r\n");
        return 0;
    }

    if (!esp8266_send_cmd_wait("AT+RST", "ready", 5000)) {
        printf("[ESP] ERR: AT+RST failed\r\n");
        return 0;
    }
    vTaskDelay(pdMS_TO_TICKS(2000));

    if (!esp8266_send_cmd_wait("AT+CWMODE=2", "OK", 3000) &&
        !esp8266_send_cmd_wait("AT+CWMODE=2", "no change", 3000)) {
        printf("[ESP] ERR: AT+CWMODE failed\r\n");
        return 0;
    }

    /* SSID="PingPong_Robot", 无密码, 信道=1 */
    if (!esp8266_send_cmd_wait(
            "AT+CWSAP=\"Lingjun_Robot\",\"\",1,0", "OK", 3000)) {
        printf("[ESP] ERR: AT+CWSAP failed\r\n");
        return 0;
    }

    if (!esp8266_send_cmd_wait("AT+CIPMUX=1", "OK", 3000)) {
        printf("[ESP] ERR: AT+CIPMUX failed\r\n");
        return 0;
    }

    if (!esp8266_send_cmd_wait("AT+CIPSERVER=1,8080", "OK", 3000)) {
        printf("[ESP] ERR: AT+CIPSERVER failed\r\n");
        return 0;
    }

    printf("[ESP] Init SUCCESS! AP: PingPong_Robot Port: 8080\r\n");
    esp_ring_buffer_clear();
    return 1;
}

void ESP8266_Send_To_APP(uint8_t *data, uint16_t len)
{
    // 【修复1】发送前必须清空旧的缓冲区，并清除可能的硬件溢出标志
    esp_ring_buffer_clear();
    __HAL_UART_CLEAR_OREFLAG(&huart3);

    /* 手动拼接 "AT+CIPSEND=0,xx\r\n" —— 避免任何标准库函数 */
    uint8_t prefix_buf[24];
    prefix_buf[0] = 'A'; prefix_buf[1] = 'T'; prefix_buf[2] = '+'; prefix_buf[3] = 'C';
    prefix_buf[4] = 'I'; prefix_buf[5] = 'P'; prefix_buf[6] = 'S'; prefix_buf[7] = 'E';
    prefix_buf[8] = 'N'; prefix_buf[9] = 'D'; prefix_buf[10] = '='; prefix_buf[11] = '0';
    prefix_buf[12] = ',';
    
    if (len >= 100) {
        prefix_buf[13] = '0' + (uint8_t)(len / 100);
        prefix_buf[14] = '0' + (uint8_t)((len / 10) % 10);
        prefix_buf[15] = '0' + (uint8_t)(len % 10);
        prefix_buf[16] = '\r'; prefix_buf[17] = '\n';
        HAL_UART_Transmit(&huart3, prefix_buf, 18, 100);
    } else if (len >= 10) {
        prefix_buf[13] = '0' + (uint8_t)(len / 10);
        prefix_buf[14] = '0' + (uint8_t)(len % 10);
        prefix_buf[15] = '\r'; prefix_buf[16] = '\n';
        HAL_UART_Transmit(&huart3, prefix_buf, 17, 100);
    } else {
        prefix_buf[13] = '0' + (uint8_t)len;
        prefix_buf[14] = '\r'; prefix_buf[15] = '\n';
        HAL_UART_Transmit(&huart3, prefix_buf, 16, 100);
    }

    /* 等待 '>' 提示符 */
    char local_buf[64] = {0};
    int idx = 0;
    uint32_t start_time = HAL_GetTick();
    
    while ((HAL_GetTick() - start_time) < 3000) {
        unsigned char c;
        while (esp_ring_buffer_read(&c) == 0) {
            
            // 【修复2】加入滑动窗口！就算前面有几百个乱码，也能保证最新的字符被匹配到
            if (idx < sizeof(local_buf) - 1) {
                local_buf[idx++] = (char)c;
                local_buf[idx] = '\0';
            } else {
                int shift = sizeof(local_buf) / 2;
                memmove(local_buf, local_buf + shift, idx - shift);
                idx = idx - shift;
                local_buf[idx++] = (char)c;
                local_buf[idx] = '\0';
            }

            // 【修复3】快速失败！如果模块拒收（比如连接断开），立刻退出，不傻等！
            if (strstr(local_buf, "ERROR") != NULL || strstr(local_buf, "link is not valid") != NULL) {
                printf("[ESP] ERR: CIPSEND refused (link dead or error)\r\n");
                return;
            }

            // 成功等到 '>'，立刻灌入真正的核心数据！
            if (strstr(local_buf, ">") != NULL) {
                HAL_UART_Transmit(&huart3, data, len, 100);
                return;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(2)); // 给点喘息时间，防止任务卡死
    }
    
    printf("[ESP] ERR: CIPSEND timeout waiting for '>'\r\n");
}
/**
 * @brief  向手机 APP 汇报发球结果（傻瓜式封装）
 * @param  target_area    落点区域编号 (例如: 1代表A1区)
 * @param  flight_time_ms 飞行时间 (单位: 毫秒, 最大65535)
 * @param  hit_count      落球累计数 (最大65535)
 */
void Send_Ball_Status_To_APP(uint8_t target_area, uint16_t flight_time_ms, uint16_t hit_count)
{
    uint8_t tx_buffer[10];

    tx_buffer[0] = 0xAA;
    tx_buffer[1] = 0xBB;
    tx_buffer[2] = 0x01; // 命令字
    
    // 【修正点1】飞行时间拆分
    tx_buffer[3] = (flight_time_ms >> 8) & 0xFF; // TimeH
    tx_buffer[4] = flight_time_ms & 0xFF;        // TimeL
    
    // 【修正点2】Area 严格对应映射表 (A1=0, A2=1...)
    tx_buffer[5] = target_area; 
    
    // 【修正点3】Count 强制只占 1 字节（为了对齐你给我的 10 字节表）
    tx_buffer[6] = (uint8_t)(hit_count & 0xFF); 

    // 【核心：计算校验和】
    uint8_t sum = 0;
    for(int i = 0; i <= 6; i++) { // 严格按照表格累加 0~6
        sum += tx_buffer[i];
    }
    tx_buffer[7] = sum; 
    
    tx_buffer[8] = 0x0D; // 帧尾 1
    tx_buffer[9] = 0x0A; // 帧尾 2

    // 【盲发逻辑】
    // 1. 发送长度通知
    HAL_UART_Transmit(&huart3, (uint8_t *)"AT+CIPSEND=0,10\r\n", 17, 100);
    
    // 2. 强制死等 20ms，给 ESP8266 反应时间，不用判断 '>'
    osDelay(20); 
    
    // 3. 直接灌入二进制数据
    HAL_UART_Transmit(&huart3, tx_buffer, 10, 100);
    
    printf("[ESP] 盲发完成: Area=%d, Time=%dms\r\n", target_area, flight_time_ms);
}
int ESP8266_Recv_From_APP(uint8_t *buf,
                          uint16_t max_len,
                          uint32_t timeout_ms)
{
    uint32_t start_time = HAL_GetTick();
    char sync_buf[16] = {0};
    unsigned char c;
    int finding_ipd = 1;
    int data_idx = 0;

    while ((HAL_GetTick() - start_time) < timeout_ms) {
        while (esp_ring_buffer_read(&c) == 0) {
            if (finding_ipd) {
                memmove(sync_buf, sync_buf + 1, 15);
                sync_buf[15] = (char)c;

                if (strstr(sync_buf, "+IPD,0,9:") != NULL) {
                    finding_ipd = 0;
                    data_idx = 0;
                }
            } else {
                if (data_idx < max_len && data_idx < ESP_RECV_FRAME_LEN) {
                    buf[data_idx++] = c;
                }
                if (data_idx >= ESP_RECV_FRAME_LEN) {
                    return ESP_RECV_FRAME_LEN;
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    return 0;
}

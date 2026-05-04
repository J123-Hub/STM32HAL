/**
 * @file       esp8266_driver.h
 * @brief      ESP8266 WiFi 模块驱动 — 头文件
 *
 * ═══════════════════════════════════════════════════════════════════════
 *   硬件: USART3 (PB10=TX, PB11=RX)  波特率: 115200
 *   功能: ESP8266 作为 AP 模式 TCP Server (端口 8080)
 *         接收手机 APP 发送的 9 字节控制帧
 *         发送落点数据/状态回 APP
 * ═══════════════════════════════════════════════════════════════════════
 *
 * 【通信协议 — 9 字节控制帧 (APP → MCU)】
 *   Byte[0]: 0xAA  (帧头高)
 *   Byte[1]: 0xBB  (帧头低)
 *   Byte[2]: 0x02  (指令类型: 开火)
 *   Byte[3]: 0x00  (保留)
 *   Byte[4]: 0x00  (保留)
 *   Byte[5]: 目标区编号 (0~9，对应 ShootTarget_e)
 *   Byte[6]: 校验和 (Byte[0]~Byte[5] 之和)
 *   Byte[7]: 0x0D  (帧尾 CR)
 *   Byte[8]: 0x0A  (帧尾 LF)
 *
 * 【TCP 数据包格式 (+IPD 透传)】
 *   手机 APP 通过 TCP 连接 0 发来数据:
 *   +IPD,0,9:<9字节控制帧>
 *
 * 【AT 指令序列 (初始化)】
 *   AT                          → "OK"
 *   AT+RST                      → "ready"
 *   AT+CWMODE=2                 → "OK"   (AP 模式)
 *   AT+CWSAP="PingPong_Robot","",1,0 → "OK"
 *   AT+CIPMUX=1                → "OK"   (多连接)
 *   AT+CIPSERVER=1,8080         → "OK"   (开启 8080 端口 TCP Server)
 *
 * 【发送帧格式 (MCU → APP)】
 *   [0xAA][0xBB][CMD][...payload...][0x0D][0x0A]
 */
#ifndef ESP8266_DRIVER_H
#define ESP8266_DRIVER_H

#include <stdint.h>
#include <stdbool.h>

/* ================================================================ */
/* ===================== 常量定义 ================================ */
/* ================================================================ */

#define ESP_BUFFER_SIZE     512
#define ESP_RECV_FRAME_LEN  9       /**< 控制帧固定长度 */
#define ESP_AP_SSID         "PingPong_Robot"
#define ESP_TCP_PORT        8080

/* ================================================================ */
/* ===================== 环形缓冲区 ============================ */
/* ================================================================ */

/**
 * @brief  无锁环形缓冲区
 *         写端: USART3 中断 (ISR)
 *         读端: ESP8266 任务 (主循环)
 *         关键: 写指针和读指针分别是 volatile 类型，
 *               ISR 和主线程各自操作自己的指针，不加锁也能安全
 */
typedef struct {
    unsigned char buffer[ESP_BUFFER_SIZE];
    volatile unsigned int pW; /**< 写指针 (ISR 控制) */
    volatile unsigned int pR; /**< 读指针 (任务控制) */
} esp_ring_buffer_t;

/* ================================================================ */
/* ===================== 驱动 API ============================== */
/* ================================================================ */

/**
 * @brief  向环形缓冲区写入一个字节 (ISR 中调用)
 */
void esp_ring_buffer_write(unsigned char c);

/**
 * @brief  从环形缓冲区读取一个字节 (任务中调用)
 * @retval  0  读取成功
 * @retval -1  缓冲区为空
 */
int esp_ring_buffer_read(unsigned char *c);

/**
 * @brief  清空环形缓冲区 (发送指令前调用，防止旧数据干扰)
 */
void esp_ring_buffer_clear(void);

/* ================================================================ */
/* ===================== 底层中断处理 ======================== */
/* ================================================================ */

/**
 * @brief  USART3 中断处理函数 (供 stm32f4xx_it.c 调用)
 *         极致精简: 只读取 RXNE 寄存器并写入环形缓冲区
 *         不调用 HAL_UART_IRQHandler，避免中断被处理两次
 */
void ESP8266_USART3_IRQHandler(void);

/* ================================================================ */
/* ===================== AT 指令引擎 ========================== */
/* ================================================================ */

/**
 * @brief  发送 AT 指令并等待期望响应
 * @param  cmd        AT 指令字符串
 * @param  expected   期望在响应中出现的字符串
 * @param  timeout    超时时间 (ms)
 * @retval  1  成功 (收到 expected)
 * @retval  0  超时失败
 */
int esp8266_send_cmd_wait(const char *cmd,
                          const char *expected,
                          uint32_t timeout);

/* ================================================================ */
/* ===================== 业务 API ============================ */
/* ================================================================ */

/**
 * @brief  初始化 ESP8266 为 AP 模式 TCP Server
 *         依次执行 AT 指令序列，阻塞到全部成功
 * @retval  1  初始化成功
 * @retval  0  初始化失败
 */
int ESP8266_Init_TCP_Server(void);

/**
 * @brief  通过 TCP 0 号连接向手机 APP 发送数据
 * @param  data  数据指针
 * @param  len   数据长度 (字节)
 */
void ESP8266_Send_To_APP(uint8_t *data, uint16_t len);

/**
 * @brief  从 TCP 0 号连接接收手机 APP 发来的 9 字节控制帧
 *         内部实现暴力寻帧 (匹配 +IPD,0,9:)
 * @param  buf        接收缓冲区 (至少 9 字节)
 * @param  max_len    缓冲区最大长度
 * @param  timeout_ms 超时时间 (ms)
 * @retval  9  成功收到完整 9 字节
 * @retval  0  超时未收到
 */
int ESP8266_Recv_From_APP(uint8_t *buf,
                          uint16_t max_len,
                          uint32_t timeout_ms);
/**
 * @brief  向手机 APP 汇报发球结果（傻瓜式封装）
 * @param  target_area    落点区域编号 (例如: 1代表A1区)
 * @param  flight_time_ms 飞行时间 (单位: 毫秒, 最大65535)
 * @param  hit_count      落球累计数 (最大65535)
 */
void Send_Ball_Status_To_APP(uint8_t target_area, uint16_t flight_time_ms, uint16_t hit_count);
#endif /* ESP8266_DRIVER_H */

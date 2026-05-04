/**
 * @file       screen_protocol.c
 * @brief      串口屏通信模块 — 实现（简化版）
 *
 * ═══════════════════════════════════════════════════════════════════════
 *   USART5 半双工总线，复用视觉传感器 DMA 硬件
 *
 * 接收帧格式 (定长 9 字节):
 *   [0xAA][0x09][MODE][SPIN][ORIGIN][T1][T2][T3][0x55]
 *
 *   MODE   : 0=单发  1=连发
 *   SPIN   : 0=无旋  1=上旋  2=下旋
 *   ORIGIN : 0=a点  1=b点  2=c点
 *   T1/T2/T3: 目标区域编号 (0~9)
 *
 *   单发时只读取 T1，T2/T3 忽略
 *   连发时 T1/T2/T3 全部有效，三个目标可相同可不同
 *
 * 发送帧格式 (定长 9 字节):
 *   [0xAA][0x55][0x07][ACT_H][ACT_L][CNT][0x00][0x55][0xAA]
 *
 * 目标区域编号:
 *   0=A1  1=A2  2=A2上  3=A2下  4=A3
 *   5=B1  6=B2  7=B2上  8=B2下  9=B3
 * ═══════════════════════════════════════════════════════════════════════
 */
#include "screen_protocol.h"
#include "vision_protocol.h"

/* ===== 调试打印宏 ===== */
#define SCR_DEBUG_PRINT  0

#if SCR_DEBUG_PRINT
#define SCR_PRINT(...)   printf("[SCR] " __VA_ARGS__)
#else
#define SCR_PRINT(...)   ((void)0)
#endif
#include "usart.h"
#include "app_tasks.h"
#include <string.h>
#include <stdio.h>

/* ================================================================ */
/* ===== 外部引用 ===== */
/* ================================================================ */

extern UART_HandleTypeDef huart5;
extern UART_HandleTypeDef huart2;
extern DMA_HandleTypeDef  hdma_uart5_rx;
extern DMA_HandleTypeDef  hdma_usart2_rx;

/* FreeRTOS 任务句柄 */
osThreadId_t g_task_screen_handle = NULL;
extern osThreadId_t g_task_vision_handle;
extern VisionV2_t g_VisionV2;  /* vision_protocol.c 中的全局结构体 */

/* ================================================================ */
/* ===== 内部静态变量 ===== */
/* ================================================================ */

/** 接收 DMA 环形缓冲区（128字节，与 DMA 传输长度匹配） */
static uint8_t      s_rx_buf[128];
static volatile uint16_t s_rx_head;
static uint16_t     s_rx_tail;

/** TX DMA 发送缓冲区（定长 9 字节） */
static uint8_t      s_tx_frame[9];

/** 互斥锁 */
static osMutexId_t  s_config_mutex;

/** 全局配置结构体 */
static ScreenConfig_t s_screen_config;

/** TX DMA 正在发送标志 */
static volatile bool s_tx_busy;

/** 模块是否已初始化 */
static bool s_is_init = false;

/** 是否有新的有效配置到达（供 Task_ControlLogic 轮询） */
static volatile bool s_has_new_config = false;

/* ================================================================ */
/* ===== 内部辅助函数 ===== */
/* ================================================================ */

/**
 * @brief  验证目标编号是否在有效范围内 (0~9)
 */
static inline bool target_valid(uint8_t t)
{
    return t <= 9;
}

/**
 * @brief  提交解析后的帧配置到全局结构体（互斥锁保护）
 */
 void commit_config(const ScreenConfig_t *cfg)
{
    if (cfg == NULL) return;

    osMutexAcquire(s_config_mutex, osWaitForever);
    memcpy(&s_screen_config, cfg, sizeof(ScreenConfig_t));

    SCR_PRINT("mode=%u spin=%u origin=%u cnt=%u targets=%u %u %u\r\n",
           cfg->work_mode, cfg->shoot_spin, cfg->shoot_origin,
           cfg->target_count,
           cfg->targets[0],
           cfg->targets[1],
           cfg->targets[2]);

    /* 通知 Task_ControlLogic：有新配置到达 */
    Screen_SignalConfigReady();

    osMutexRelease(s_config_mutex);          // ← 锁最后释放
}

/* ================================================================ */
/* ===== 公共 API 实现 ===== */
/* ================================================================ */

void Screen_InitModule(void)
{
    if (s_is_init) return;

    memset(s_rx_buf, 0, sizeof(s_rx_buf));
    s_rx_head       = 0;
    s_rx_tail       = 0;

    memset(&s_screen_config, 0, sizeof(ScreenConfig_t));

    osMutexAttr_t mutex_attr = {
        .name      = "ScreenCfgMutex",
        .attr_bits = osMutexPrioInherit,
    };
    s_config_mutex = osMutexNew(&mutex_attr);

    s_tx_busy = false;
    s_is_init  = true;

    SCR_PRINT("initialized\r\n");
}

/**
 * @brief  从 UART5 DMA 环形缓冲区解析串口屏指令帧
 *
 * 简化解析逻辑（定长9字节）：
 *   1. 检查帧头 0xAA + 帧尾 0x55
 *   2. 合法性检查
 *   3. 根据 MODE 填充 ScreenConfig_t
 */
bool Screen_ParseRxData(void)
{
    if (!s_is_init) return false;

    /* 更新 DMA 读取位置 */
    uint16_t ndtr = hdma_uart5_rx.Instance->NDTR;
    s_rx_head = (uint16_t)((128 - ndtr) & 127);

    /* 检查是否有 10 字节可读 */
    uint16_t avail = (s_rx_head >= s_rx_tail)
                     ? (s_rx_head - s_rx_tail)
                     : (128 + s_rx_head - s_rx_tail);

    if (avail < SCREEN_FRAME_LEN) {
        SCR_PRINT("avail=%u < 9, waiting... head=%u tail=%u\r\n",
               (unsigned)avail, (unsigned)s_rx_head, (unsigned)s_rx_tail);
        return false;
    }

    /* 读取一帧数据到本地缓冲区 */
    for (uint8_t i = 0; i < SCREEN_FRAME_LEN; i++) {
        s_rx_buf[i] = s_rx_buf[(s_rx_tail + i) & 127];
    }
    s_rx_tail = (s_rx_tail + SCREEN_FRAME_LEN) & 127;

    /* 【调试2】原始9字节hex */
    SCR_PRINT("RAW bytes: %02X %02X %02X %02X %02X %02X %02X %02X %02X\r\n",
           s_rx_buf[0], s_rx_buf[1], s_rx_buf[2], s_rx_buf[3],
           s_rx_buf[4], s_rx_buf[5], s_rx_buf[6], s_rx_buf[7], s_rx_buf[8]);

    /* ---- 步骤1：帧头帧尾检查 ---- */
    if (s_rx_buf[0] != SCREEN_PROTOCOL_HEAD || s_rx_buf[8] != SCREEN_PROTOCOL_TAIL) {
        SCR_PRINT("Frame check failed: HEAD=0x%02X TAIL=0x%02X\r\n",
               s_rx_buf[0], s_rx_buf[8]);
        return false;
    }

    /* ---- 步骤2：字段解析 ---- */
    uint8_t mode   = s_rx_buf[2];   /* 0=单发 1=连发 */
    uint8_t spin   = s_rx_buf[3];   /* 0=无旋 1=上旋 2=下旋 */
    uint8_t origin = s_rx_buf[4];   /* 0=a 1=b 2=c */
    uint8_t t1 = s_rx_buf[5], t2 = s_rx_buf[6], t3 = s_rx_buf[7];

    /* ---- 步骤3：合法性检查 ---- */
    if (mode > 1 || spin > 2 || origin > 2) {
        SCR_PRINT("Invalid param: mode=%u spin=%u origin=%u\r\n",
               mode, spin, origin);
        return false;
    }
    if (!target_valid(t1) || !target_valid(t2) || !target_valid(t3)) {
        SCR_PRINT("Invalid target: t1=%u t2=%u t3=%u\r\n", t1, t2, t3);
        return false;
    }

    /* ---- 步骤4：填充配置结构体 ---- */
    ScreenConfig_t cfg;
    cfg.work_mode    = mode;
    cfg.shoot_spin   = (ShootSpin_e)  spin;
    cfg.shoot_origin = (ShootOrigin_e)origin;
    cfg.target_count = (mode == SCREEN_MODE_SINGLE) ? 1 : 3;
    cfg.targets[0]   = (ShootTarget_e)t1;
    cfg.targets[1]   = (ShootTarget_e)t2;
    cfg.targets[2]   = (ShootTarget_e)t3;

    commit_config(&cfg);
    SCR_PRINT("Frame OK: mode=%u spin=%u origin=%u\r\n", mode, spin, origin);
    return true;
}

bool ScreenConfig_GetCopy(ScreenConfig_t *out)
{
    if (out == NULL || s_config_mutex == NULL) return false;
    osMutexAcquire(s_config_mutex, osWaitForever);
    memcpy(out, &s_screen_config, sizeof(ScreenConfig_t));
    osMutexRelease(s_config_mutex);
    return true;
}

bool Screen_ReportResult(ShootTarget_e first_ball_target, uint8_t ball_count)
{
    if (s_tx_busy) return false;

    /* 发送帧 (9 字节): [AA][55][07][ACT_H][ACT_L][CNT][00][55][AA] */
    s_tx_frame[0] = 0xAA;
    s_tx_frame[1] = 0x55;
    s_tx_frame[2] = 0x07;
    s_tx_frame[3] = (uint8_t)(first_ball_target >> 8);
    s_tx_frame[4] = (uint8_t)(first_ball_target & 0xFF);
    s_tx_frame[5] = ball_count;
    s_tx_frame[6] = 0x00;
    s_tx_frame[7] = 0x55;
    s_tx_frame[8] = 0xAA;

    s_tx_busy = true;
    HAL_StatusTypeDef ret = HAL_UART_Transmit_DMA(&huart5, s_tx_frame, 9);
    if (ret != HAL_OK) {
        s_tx_busy = false;
        return false;
    }

    SCR_PRINT("TX: target=%u cnt=%u\r\n", first_ball_target, ball_count);
    return true;
}

osThreadId_t *Screen_GetTaskHandlePtr(void)
{
    return &g_task_screen_handle;
}

void Screen_SignalConfigReady(void)
{
    s_has_new_config = true;
    SCR_PRINT("SignalConfigReady -> has_new=TRUE\r\n");
}

bool Screen_HasNewConfig(void)
{
    return s_has_new_config;
}

void Screen_ClearNewConfigFlag(void)
{
    SCR_PRINT("ClearNewConfigFlag\r\n");
    s_has_new_config = false;
}

/* ================================================================ */
/* ===== 中断回调实现 ===== */
/* ================================================================ */

/* 重定义 HAL 弱定义，实现真正的 RxEvent 回调
 * HAL_UART_IRQHandler 内部会调用 huart->RxEventCallback，
 * 现在它指向这里的实现而不是空函数。
 *
 * 同时处理 UART5（串口屏）和 USART2（视觉模块）的 RxEvent。 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    (void)Size;
    extern SystemStatus_t g_system_status;

    /* ---- UART5 串口屏处理 ---- */
    if (huart->Instance == UART5) {
        g_system_status.uart5_irq_count++;
        uint16_t ndtr = hdma_uart5_rx.Instance->NDTR;
        s_rx_head = (uint16_t)((128 - ndtr) & 127);

        if (g_task_screen_handle != NULL) {
            osThreadFlagsSet(g_task_screen_handle, 0x01);
        }
        return;
    }

    /* ---- USART2 视觉模块处理 ---- */
    if (huart->Instance == USART2) {
        VisionV2_t *dev = &g_VisionV2;
        uint16_t ndtr     = hdma_usart2_rx.Instance->NDTR;
        uint16_t received  = (uint16_t)((VISION_V2_DMA_SIZE - ndtr) & VISION_V2_DMA_MASK);
        dev->dma_head = received;

        printf("[VIS] RxEvent received=%u\r\n", received);

        if (g_task_vision_handle != NULL) {
            osThreadFlagsSet(g_task_vision_handle, received & 0xFF);
        }
        return;
    }
}

void Screen_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != UART5) return;
    s_tx_busy = false;
    /* 全双工模式下 TX 完成后 RX DMA 继续自动运行，无需重启 */
}

/* 重定义 HAL weak 函数，处理 UART 错误 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    /* ---- UART5 串口屏错误处理 ---- */
    if (huart->Instance == UART5) {
        SCR_PRINT("UART Err! SR=0x%08X DMA_LISR=0x%08X DMA_NDTR=%lu\r\n",
               (unsigned int)UART5->SR,
               (unsigned int)DMA1->LISR,
               (unsigned long)DMA1_Stream0->NDTR);
        HAL_UARTEx_ReceiveToIdle_DMA(&huart5, (uint8_t *)s_rx_buf, 128);
        return;
    }

    /* ---- USART2 视觉模块错误处理 ---- */
    if (huart->Instance == USART2) {
        VisionV2_t *dev = &g_VisionV2;
        uint32_t error = HAL_UART_GetError(huart);
        printf("[VIS] UART ERROR 0x%02lX\r\n", error);
        dev->conn_status = VISION_V2_STATUS_ERROR;
        HAL_UARTEx_ReceiveToIdle_DMA(&huart2, dev->dma_buf, VISION_V2_DMA_SIZE);
        return;
    }
}

/* ================================================================ */
/* ===== 串口屏任务入口 ===== */
/* ================================================================ */

void Task_Screen(void *argument)
{
    (void)argument;

    while (osKernelGetState() != osKernelRunning) {
        osDelay(1);
    }

    osDelay(500);
    SCR_PRINT("Task_Screen started\r\n");
    HAL_UARTEx_ReceiveToIdle_DMA(&huart5, (uint8_t *)s_rx_buf, 128);

    for (;;) {
        uint32_t flags = osThreadFlagsWait(0x01, osFlagsWaitAny, osWaitForever);
        if ((flags & 0x80000000U) == 0) {
            Screen_ParseRxData();
        }
    }
}

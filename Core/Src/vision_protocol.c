/**
 * @file       vision_protocol.c
 * @brief      USART2 视觉传感器双向通信模块 — 实现
 * @details    发送: 单字节 0xFF
 *             接收: 空闲中断 + DMA 循环模式 + 状态机解析
 *
 * 协议: 帧长 9 字节
 *   [0x55][0xAA][0x04][area][time_H][time_L][checksum][0x0D][0x0A]
 *
 * 校验和: checksum = (buf[0]~buf[5]) 累加取低 8 位
 * 大小端: flight_time_ms 大端 (Big-Endian): buf[4] << 8 | buf[5]
 *
 * @note       USART2: PA2=TX, PA3=RX, DMA1 Stream5 Ch4 (CubeMX 已配置)
 */
#include "vision_protocol.h"
#include "usart.h"
#include <string.h>
#include <stdio.h>
#include "esp8266_driver.h"
/* ===== 调试打印宏 ===== */
#define VISION_V2_DEBUG_PRINT  1

#if VISION_V2_DEBUG_PRINT
#define V2_PRINT(...)   printf("[VIS] " __VA_ARGS__)
#else
#define V2_PRINT(...)   ((void)0)
#endif

/* ================================================================ */
/* ===== 外部引用 (CubeMX 生成的句柄) ===== */

extern UART_HandleTypeDef huart2;
extern DMA_HandleTypeDef hdma_usart2_rx;
extern osThreadId_t g_task_vision_handle;

/* ================================================================ */
/* ===== 内部辅助函数 ===== */

/**
 * @brief  从 DMA 环形缓冲区读取一个字节
 * @retval true 读取成功, false 无新数据
 */
static bool read_byte(VisionV2_t *dev, uint8_t *byte)
{
    if (dev->dma_head == dev->rx_tail) {
        return false;
    }
    *byte = dev->dma_buf[dev->rx_tail];
    dev->rx_tail = (uint16_t)((dev->rx_tail + 1) & VISION_V2_DMA_MASK);
    return true;
}

/**
 * @brief  重置解析状态机
 */
static void reset_parser(VisionV2_t *dev)
{
    dev->parse_state = VISION_V2_PARSE_IDLE;
    dev->frame_index = 0;
}

/**
 * @brief  从已解析帧中提取数据并发送到消息队列
 */
static void extract_data(VisionV2_t *dev)
{
    const uint8_t *f = dev->frame_buf;

    uint8_t  area_id = f[3];
    uint16_t time_ms = (uint16_t)((uint16_t)(f[4] << 8) | f[5]);
    uint8_t  cmd     = f[2];

    /* 更新内部数据 (需互斥保护) */
    osMutexAcquire(dev->data_mutex, osWaitForever);

    dev->data.area_id        = area_id;
    dev->data.flight_time_ms = time_ms;
    dev->data.cmd           = cmd;
    dev->data.timestamp      = osKernelGetTickCount();
    dev->data.valid         = true;

    dev->area_id        = area_id;
    dev->flight_time_ms = time_ms;

    osMutexRelease(dev->data_mutex);

    /* 更新连接状态 */
    dev->conn_status    = VISION_V2_STATUS_CONNECTED;
    dev->last_recv_tick = osKernelGetTickCount();
    dev->timeout_count  = 0;

    V2_PRINT("Frame #%lu | cmd=0x%02X | area=%u | time=%u ms\r\n",
             (unsigned long)dev->frame_count,
             cmd, area_id, time_ms);

    /* 通过消息队列将数据发送给消费方 (Task_ControlLogic) */
    if (g_vision_queue != NULL) {
        VisionData_t msg = {
            .area_id        = area_id,
            .flight_time_ms = time_ms,
            .cmd            = cmd,
            .timestamp      = dev->data.timestamp,
            .valid          = true
        };
				//printf("first id :%d\r\n",msg.area_id);
				Send_Ball_Status_To_APP((uint8_t)msg.area_id,msg.flight_time_ms,1);
        //osStatus_t qret = osMessageQueuePut(g_vision_queue, &msg, 0, 0);
//        if (qret != osOK) {
//            V2_PRINT("Queue full, drop frame\r\n");
//        }
    }
}

/* ================================================================ */
/* ===== 方法实现 ===== */

/**
 * @brief  Init — 初始化 DMA 缓冲区、状态机、互斥量
 */
static bool vision_v2_init(VisionV2_t *dev)
{
    if (dev == NULL) {
        return false;
    }

    memset(dev->dma_buf, 0, VISION_V2_DMA_SIZE);
    dev->dma_head = 0;
    dev->rx_tail  = 0;

    reset_parser(dev);

    dev->data.area_id        = 0;
    dev->data.flight_time_ms = 0;
    dev->data.cmd            = 0;
    dev->data.timestamp      = 0;
    dev->data.valid          = false;
    dev->area_id        = 0;
    dev->flight_time_ms = 0;

    dev->conn_status          = VISION_V2_STATUS_DISCONNECTED;
    dev->last_recv_tick       = 0;
    dev->timeout_thresh_ms    = VISION_V2_TIMEOUT_MS;
    dev->timeout_count        = 0;

    dev->total_bytes      = 0;
    dev->frame_count      = 0;
    dev->head_error_count = 0;
    dev->tail_error_count = 0;
    dev->chksum_error_count = 0;
    dev->cmd_error_count  = 0;

    dev->huart = &huart2;
    dev->hdma  = &hdma_usart2_rx;

    return true;
}

/**
 * @brief  ParseData — 状态机解析 DMA 缓冲区中的数据
 *
 * 解析策略:
 *  1. 逐字节从 DMA 环形缓冲区读取
 *  2. 状态机按协议顺序处理每个字节
 *  3. 找到 0x55 0xAA 双帧头 → 接收命令字/区域/时间/校验和
 *  4. 校验和正确且帧尾 0x0D 0x0A 匹配 → 解析并发送到队列
 *  5. 任意一步失败 → 丢弃并重新搜索帧头
 *
 * 鲁棒性设计:
 *  - 状态机容忍半包: 中途断流后下次继续解析
 *  - 状态机容忍粘包: 连续多帧自动逐帧解析
 *  - 错误恢复: 任意位置失败均进入 ERROR 状态，滑动搜索 0x55 帧头
 */
static bool vision_v2_parse_data(VisionV2_t *dev)
{
    if (dev == NULL) {
        return false;
    }

    bool frame_parsed = false;
    uint8_t byte;
    uint16_t loop_guard = 0;
    const uint16_t max_loop = VISION_V2_DMA_SIZE * 2;

    while (read_byte(dev, &byte) && (++loop_guard < max_loop)) {
        dev->total_bytes++;

        switch (dev->parse_state) {

            /* ---- 等待帧头 0x55 ---- */
            case VISION_V2_PARSE_IDLE:
                if (byte == VISION_V2_HEAD1) {
                    dev->frame_buf[0] = byte;
                    dev->frame_index  = 1;
                    dev->parse_state  = VISION_V2_PARSE_GOT_HEAD1;
                }
                break;

            /* ---- 已收到 0x55，等待帧头 0xAA ---- */
            case VISION_V2_PARSE_GOT_HEAD1:
                if (byte == VISION_V2_HEAD2) {
                    dev->frame_buf[dev->frame_index++] = byte;
                    dev->parse_state = VISION_V2_PARSE_GOT_HEAD2;
                } else if (byte == VISION_V2_HEAD1) {
                    /* 粘包: 收到新的 0x55，替代旧的帧头 */
                    dev->frame_buf[0] = byte;
                    dev->frame_index  = 1;
                } else {
                    /* 帧头 2 不匹配，回到 IDLE 搜索 */
                    dev->head_error_count++;
                    dev->parse_state = VISION_V2_PARSE_ERROR;
                }
                break;

            /* ---- 已收到 0xAA，等待命令字 ---- */
            case VISION_V2_PARSE_GOT_HEAD2:
                dev->frame_buf[dev->frame_index++] = byte;
                dev->parse_state = VISION_V2_PARSE_GOT_CMD;
                break;

            /* ---- 已收到命令字，等待落点区域 ---- */
            case VISION_V2_PARSE_GOT_CMD:
                dev->frame_buf[dev->frame_index++] = byte;
                dev->parse_state = VISION_V2_PARSE_GOT_AREA;
                break;

            /* ---- 已收到 area_id，等待飞行时间高字节 ---- */
            case VISION_V2_PARSE_GOT_AREA:
                dev->frame_buf[dev->frame_index++] = byte;
                dev->parse_state = VISION_V2_PARSE_GOT_TIME_H;
                break;

            /* ---- 已收到时间高字节，等待低字节 ---- */
            case VISION_V2_PARSE_GOT_TIME_H:
                dev->frame_buf[dev->frame_index++] = byte;
                dev->parse_state = VISION_V2_PARSE_GOT_TIME_L;
                break;

            /* ---- 已收到时间低字节，等待校验和 ---- */
            case VISION_V2_PARSE_GOT_TIME_L: {
                dev->frame_buf[dev->frame_index++] = byte;
                dev->parse_state = VISION_V2_PARSE_GOT_CHKSUM;

                /* 提前校验: 收齐 6 字节后立即验证校验和 */
                if (dev->frame_index >= 6) {
                    uint8_t expected = (uint8_t)(
                        dev->frame_buf[0] + dev->frame_buf[1] +
                        dev->frame_buf[2] + dev->frame_buf[3] +
                        dev->frame_buf[4] + dev->frame_buf[5]
                    );
                    if (byte != expected) {
                        dev->chksum_error_count++;
                        V2_PRINT("ChkSumErr exp=0x%02X got=0x%02X\r\n",
                                  expected, byte);
                        dev->parse_state = VISION_V2_PARSE_ERROR;
                    }
                }
                break;
            }

            /* ---- 已收到校验和，等待帧尾 0x0D ---- */
            case VISION_V2_PARSE_GOT_CHKSUM:
                dev->frame_buf[dev->frame_index++] = byte;

                if (byte == VISION_V2_TAIL1) {
                    dev->parse_state = VISION_V2_PARSE_GOT_TAIL1;
                } else {
                    /* 帧尾 0x0D 不匹配 */
                    dev->tail_error_count++;
                    V2_PRINT("Tail1Err got=0x%02X\r\n", byte);
                    dev->parse_state = VISION_V2_PARSE_ERROR;
                }
                break;

            /* ---- 已收到 0x0D，等待帧尾 0x0A ---- */
            case VISION_V2_PARSE_GOT_TAIL1:
                dev->frame_buf[dev->frame_index++] = byte;

                if (byte == VISION_V2_TAIL2) {
                    if (dev->frame_index >= VISION_V2_FRAME_LEN) {
                        V2_PRINT("Raw: %02X %02X %02X %02X %02X %02X %02X %02X %02X\r\n",
                                 dev->frame_buf[0], dev->frame_buf[1],
                                 dev->frame_buf[2], dev->frame_buf[3],
                                 dev->frame_buf[4], dev->frame_buf[5],
                                 dev->frame_buf[6], dev->frame_buf[7],
                                 dev->frame_buf[8]);
                        dev->parse_state = VISION_V2_PARSE_COMPLETE;
                        extract_data(dev);
                        dev->frame_count++;
                        frame_parsed = true;
                        reset_parser(dev);
                    }
                } else {
                    /* 帧尾 0x0A 不匹配 */
                    dev->tail_error_count++;
                    V2_PRINT("Tail2Err got=0x%02X\r\n", byte);
                    dev->parse_state = VISION_V2_PARSE_ERROR;
                }
                break;

            /* ---- 已解析完整帧，继续消费粘包 ---- */
            case VISION_V2_PARSE_COMPLETE:
                if (byte == VISION_V2_HEAD1) {
                    dev->frame_buf[0] = byte;
                    dev->frame_index  = 1;
                    dev->parse_state  = VISION_V2_PARSE_GOT_HEAD1;
                }
                break;

            /* ---- 错误状态: 丢弃字节，滑动搜索帧头 0x55 ---- */
            case VISION_V2_PARSE_ERROR:
                if (byte == VISION_V2_HEAD1) {
                    dev->frame_buf[0] = byte;
                    dev->frame_index  = 1;
                    dev->parse_state  = VISION_V2_PARSE_GOT_HEAD1;
                } else {
                    dev->head_error_count++;
                }
                break;

            default:
                reset_parser(dev);
                break;
        }
    }

    return frame_parsed;
}

/**
 * @brief  GetData — 获取最新视觉数据 (线程安全)
 */
static bool vision_v2_get_data(VisionV2_t *dev, VisionData_t *out)
{
    if (dev == NULL || out == NULL) {
        return false;
    }

    osMutexAcquire(dev->data_mutex, osWaitForever);

    if (!dev->data.valid) {
        osMutexRelease(dev->data_mutex);
        return false;
    }

    *out = dev->data;

    osMutexRelease(dev->data_mutex);

    return true;
}

/**
 * @brief  GetStatus — 获取连接状态
 */
static VisionV2Status_t vision_v2_get_status(VisionV2_t *dev)
{
    if (dev == NULL) {
        return VISION_V2_STATUS_ERROR;
    }
    return dev->conn_status;
}

/**
 * @brief  CheckTimeout — 检查通信超时 (掉线检测)
 * @note   需要在任务中定期调用
 */
static void vision_v2_check_timeout(VisionV2_t *dev)
{
    if (dev == NULL) {
        return;
    }

    uint32_t now = osKernelGetTickCount();
    uint32_t elapsed_ms;

    if (now >= dev->last_recv_tick) {
        elapsed_ms = (now - dev->last_recv_tick) * portTICK_PERIOD_MS;
    } else {
        elapsed_ms = (0xFFFFFFFFU - dev->last_recv_tick + now + 1) * portTICK_PERIOD_MS;
    }

    if (elapsed_ms > dev->timeout_thresh_ms) {
        if (dev->conn_status == VISION_V2_STATUS_CONNECTED) {
            dev->conn_status = VISION_V2_STATUS_TIMEOUT;
            dev->timeout_count++;
        }
    }
}

/**
 * @brief  Flush — 清空 DMA 缓冲区和解析状态
 */
static void vision_v2_flush(VisionV2_t *dev)
{
    if (dev == NULL) {
        return;
    }

    osMutexAcquire(dev->data_mutex, osWaitForever);

    dev->dma_head    = 0;
    dev->rx_tail     = 0;
    dev->total_bytes = 0;
    reset_parser(dev);

    osMutexRelease(dev->data_mutex);
}

/* ================================================================ */
/* ===== 方法表 (函数指针初始化) ===== */

static bool            vision_v2_init_fn(VisionV2_t *dev)                             { return vision_v2_init(dev); }
static bool            vision_v2_parse_fn(VisionV2_t *dev)                            { return vision_v2_parse_data(dev); }
static bool            vision_v2_getdata_fn(VisionV2_t *dev, VisionData_t *out)        { return vision_v2_get_data(dev, out); }
static VisionV2Status_t vision_v2_status_fn(VisionV2_t *dev)                          { return vision_v2_get_status(dev); }
static void            vision_v2_timeout_fn(VisionV2_t *dev)                           { vision_v2_check_timeout(dev); }
static void            vision_v2_flush_fn(VisionV2_t *dev)                             { vision_v2_flush(dev); }

/* ================================================================ */
/* ===== 全局单例定义 ===== */

static osMutexId_t s_vision_v2_mutex = NULL;

VisionV2_t g_VisionV2 = {
    .huart       = NULL,
    .hdma        = NULL,

    .dma_buf     = {0},
    .dma_head    = 0,
    .rx_tail     = 0,

    .parse_state = VISION_V2_PARSE_IDLE,
    .frame_buf   = {0},
    .frame_index = 0,

    .data_mutex  = NULL,
    .data        = {.area_id = 0, .flight_time_ms = 0, .cmd = 0, .timestamp = 0, .valid = false},
    .area_id     = 0,
    .flight_time_ms = 0,

    .conn_status          = VISION_V2_STATUS_DISCONNECTED,
    .last_recv_tick       = 0,
    .timeout_thresh_ms    = VISION_V2_TIMEOUT_MS,
    .timeout_count        = 0,

    .total_bytes        = 0,
    .frame_count        = 0,
    .head_error_count   = 0,
    .tail_error_count   = 0,
    .chksum_error_count = 0,
    .cmd_error_count    = 0,

    .Init         = vision_v2_init_fn,
    .ParseData    = vision_v2_parse_fn,
    .GetData      = vision_v2_getdata_fn,
    .GetStatus    = vision_v2_status_fn,
    .CheckTimeout = vision_v2_timeout_fn,
    .Flush        = vision_v2_flush_fn,
};

/* ================================================================ */
/* ===== 全局视觉队列定义 ===== */

osMessageQueueId_t g_vision_queue = NULL;

/* ================================================================ */
/* ===== 辅助函数实现 ===== */

/**
 * @brief  初始化视觉协议模块的静态资源
 * @note   在 FreeRTOS 调度器启动前调用
 */
void VisionV2_InitModule(void)
{
    osMutexAttr_t mutex_attr = {
        .name      = "VisionV2Mutex",
        .attr_bits = osMutexPrioInherit,
    };
    s_vision_v2_mutex = osMutexNew(&mutex_attr);
    g_VisionV2.data_mutex = s_vision_v2_mutex;

    osMessageQueueAttr_t q_attr = {
        .name = "VisionQueue",
    };
    g_vision_queue = osMessageQueueNew(
        VISION_QUEUE_LENGTH,
        VISION_QUEUE_ITEM_SIZE,
        &q_attr
    );

    V2_PRINT("Module initialized, queue=%p\r\n", g_vision_queue);
}

/**
 * @brief  启动 DMA 接收 (循环模式，空闲中断触发解析)
 * @retval true  启动成功
 * @retval false 启动失败
 */
bool VisionV2_StartReceive(void)
{
    VisionV2_t *dev = &g_VisionV2;

    dev->Init(dev);

    HAL_StatusTypeDef ret = HAL_UARTEx_ReceiveToIdle_DMA(
        &huart2,
        dev->dma_buf,
        VISION_V2_DMA_SIZE
    );

    if (ret != HAL_OK) {
        V2_PRINT("StartReceive failed: %d\r\n", ret);
        return false;
    }

    V2_PRINT("DMA receive started\r\n");
    return true;
}

/**
 * @brief  向视觉传感器发送发球标志 (单字节 0xFF)
 */
void Vision_SendLaunchFlag(void)
{
    const uint8_t launch_byte = 0xFF;

    HAL_StatusTypeDef ret = HAL_UART_Transmit(
        &huart2,
        &launch_byte,
        1,
        HAL_MAX_DELAY
    );

    if (ret == HAL_OK) {
        V2_PRINT("LaunchFlag 0xFF sent\r\n");
    } else {
        V2_PRINT("LaunchFlag send failed: %d\r\n", ret);
    }
}

/* ================================================================ */
/* ===== USART2 回调已在 screen_protocol.c 的统一 HAL_UARTEx_RxEventCallback 中处理 ===== */
/* ================================================================ */

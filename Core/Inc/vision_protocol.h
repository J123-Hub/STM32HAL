/**
 * @file       vision_protocol.h
 * @brief      USART2 视觉传感器双向通信模块
 * @details    发送: 单字节 0xA5 发球标志
 *             接收: DMA 环形缓冲区 + 空闲中断，状态机解析 9 字节定长帧
 *
 * 帧协议 (9 字节固定长度):
 *   Byte 0: 帧头 1     = 0x55 (固定)
 *   Byte 1: 帧头 2     = 0xAA (固定)
 *   Byte 2: 命令字     = 0x04 (代表视觉带有时间的命中报告)
 *   Byte 3: 落点区域   = 0x00~0x09 (A1~A3 / B1~B3 / C1~C3)
 *   Byte 4: 飞行时间   = flight_time_ms 高字节 (大端/Big-Endian)
 *   Byte 5: 飞行时间   = flight_time_ms 低字节 (大端/Big-Endian)
 *   Byte 6: 校验和     = [0]~[5] 累加取低 8 位
 *   Byte 7: 帧尾 1     = 0x0D ('\r')
 *   Byte 8: 帧尾 2     = 0x0A ('\n')
 *
 * 大小端说明:
 *   - 当前配置为 大端 (Big-Endian, 高位在前)
 *   - time_ms = (uint16_t)(buf[4] << 8) | buf[5]
 *
 * 校验和计算:
 *   - checksum = (buf[0] + buf[1] + buf[2] + buf[3] + buf[4] + buf[5]) & 0xFF
 *
 * @note       USART2 硬件配置已由 CubeMX 完成 (PA2=TX, PA3=RX, DMA1 Stream5 Ch4)
 *             只需调用 VisionV2_StartReceive() 启动接收即可
 */
#ifndef VISION_PROTOCOL_H
#define VISION_PROTOCOL_H

#include "base_peripheral.h"
#include "cmsis_os.h"
#include <stdint.h>
#include <stdbool.h>

/* ================================================================ */
/* ===== 协议常量定义 ===== */

#define VISION_V2_HEAD1            0x55   /**< 帧头第 1 字节 */
#define VISION_V2_HEAD2            0xAA   /**< 帧头第 2 字节 */
#define VISION_V2_CMD_HIT_REPORT   0x04   /**< 命令字: 带飞行时间的命中报告 */
#define VISION_V2_TAIL1            0x0D   /**< 帧尾第 1 字节 ('\r') */
#define VISION_V2_TAIL2            0x0A   /**< 帧尾第 2 字节 ('\n') */
#define VISION_V2_FRAME_LEN        9      /**< 每帧总字节数 */

/** DMA 接收缓冲区大小
 *  设为协议帧长度的 7 倍，容纳最多 7 帧
 *  必须是 2 的幂次方，便于取模运算 */
#define VISION_V2_DMA_SIZE         128
#define VISION_V2_DMA_MASK        (VISION_V2_DMA_SIZE - 1)

/* 视觉掉线判定阈值 (ms)
 * 若超过此时间未收到新帧，判定为掉线 */
#define VISION_V2_TIMEOUT_MS       1500

/* ================================================================ */
/* ===== 视觉数据解析状态机 ===== */

typedef enum {
    VISION_V2_PARSE_IDLE = 0,    /**< 等待帧头 1 (0x55) */
    VISION_V2_PARSE_GOT_HEAD1,    /**< 已收到 0x55，等待帧头 2 (0xAA) */
    VISION_V2_PARSE_GOT_HEAD2,    /**< 已收到 0xAA，等待命令字 */
    VISION_V2_PARSE_GOT_CMD,      /**< 已收到命令字，等待落点区域 */
    VISION_V2_PARSE_GOT_AREA,     /**< 已收到 area_id，等待飞行时间高字节 */
    VISION_V2_PARSE_GOT_TIME_H,   /**< 已收到时间高字节，等待低字节 */
    VISION_V2_PARSE_GOT_TIME_L,   /**< 已收到时间低字节，等待校验和 */
    VISION_V2_PARSE_GOT_CHKSUM,   /**< 已收到校验和，等待帧尾 1 (0x0D) */
    VISION_V2_PARSE_GOT_TAIL1,    /**< 已收到帧尾 1，等待帧尾 2 (0x0A) */
    VISION_V2_PARSE_COMPLETE,     /**< 帧解析完成 */
    VISION_V2_PARSE_ERROR         /**< 解析错误 */
} VisionV2ParseState_t;

/* ================================================================ */
/* ===== 视觉传感器连接状态 ===== */

typedef enum {
    VISION_V2_STATUS_DISCONNECTED = 0,
    VISION_V2_STATUS_CONNECTED,
    VISION_V2_STATUS_TIMEOUT,
    VISION_V2_STATUS_ERROR
} VisionV2Status_t;

/* ================================================================ */
/* ===== 视觉数据帧结构体 (线程安全读取) ===== */

typedef struct {
    uint8_t   area_id;        /**< 落点区域 ID (0x00~0x09) */
    uint16_t  flight_time_ms;  /**< 飞行时间 (ms) */
    uint8_t   cmd;            /**< 命令字 (0x04) */
    uint32_t  timestamp;       /**< 接收到该帧的时间戳 (ms) */
    bool      valid;            /**< 数据是否有效 */
} VisionData_t;

/* ================================================================ */
/* ===== 视觉传感器模块 (VisionV2_t) ===== */

typedef struct VisionV2 {
    /* ---- 底层硬件句柄 ---- */
    void               *huart;
    void               *hdma;

    /* ---- DMA 环形缓冲区 ---- */
    uint8_t             dma_buf[VISION_V2_DMA_SIZE];
    volatile uint16_t   dma_head;  /**< DMA 写入位置 (硬件更新) */
    volatile uint16_t   rx_tail;   /**< 应用读取位置 */

    /* ---- 解析状态机 ---- */
    VisionV2ParseState_t parse_state;
    uint8_t             frame_buf[VISION_V2_FRAME_LEN];
    uint8_t             frame_index;

    /* ---- 最新数据 (需互斥保护) ---- */
    osMutexId_t         data_mutex;
    VisionData_t         data;
    uint8_t             area_id;
    uint16_t            flight_time_ms;

    /* ---- 连接状态 ---- */
    VisionV2Status_t    conn_status;
    volatile uint32_t   last_recv_tick;
    uint32_t            timeout_thresh_ms;
    uint32_t            timeout_count;

    /* ---- 统计 ---- */
    uint32_t            total_bytes;
    uint32_t            frame_count;
    uint32_t            head_error_count;
    uint32_t            tail_error_count;
    uint32_t            chksum_error_count;
    uint32_t            cmd_error_count;

    /* ---- 方法表 (函数指针) ---- */
    bool   (*Init)(struct VisionV2 *dev);
    bool   (*ParseData)(struct VisionV2 *dev);
    bool   (*GetData)(struct VisionV2 *dev, VisionData_t *out);
    VisionV2Status_t (*GetStatus)(struct VisionV2 *dev);
    void   (*CheckTimeout)(struct VisionV2 *dev);
    void   (*Flush)(struct VisionV2 *dev);

} VisionV2_t;

/* ================================================================ */
/* ===== 协议层错误码 ===== */

typedef enum {
    VISION_V2_OK = 0,
    VISION_V2_ERR_NOT_INIT,
    VISION_V2_ERR_HW_FAILURE,
    VISION_V2_ERR_TIMEOUT,
    VISION_V2_ERR_INVALID_FRAME
} VisionV2Error_t;

/* ================================================================ */
/* ===== 全局单例声明 ===== */

extern VisionV2_t g_VisionV2;

/* ===== 全局视觉数据队列声明 ===== */
/** 视觉数据接收队列，供其他任务消费 */
extern osMessageQueueId_t g_vision_queue;
#define VISION_QUEUE_LENGTH   32
#define VISION_QUEUE_ITEM_SIZE sizeof(VisionData_t)

/* ================================================================ */
/* ===== 模块初始化入口 ===== */

/**
 * @brief  视觉协议模块初始化
 * @note   在 FreeRTOS 调度器启动前调用，创建互斥量
 */
void VisionV2_InitModule(void);

/**
 * @brief  启动 DMA 接收 (循环模式)
 * @note   在任务中调用，或系统初始化阶段调用
 * @retval true  启动成功
 * @retval false 启动失败
 */
bool VisionV2_StartReceive(void);

/* ================================================================ */
/* ===== 发送接口 ===== */

/**
 * @brief  向视觉传感器发送发球标志
 * @details 通过 USART2 发送单字节 0xA5，通知视觉传感器发球动作已完成
 * @note   该函数在舵机推球动作完成后调用 (cli_shoot / comp 状态机)
 */
void Vision_SendLaunchFlag(void);

#endif /* VISION_PROTOCOL_H */

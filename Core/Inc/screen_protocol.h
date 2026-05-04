/**
 * @file       screen_protocol.h
 * @brief      串口屏通信模块 — 乒乓发球系统配置下发 & 结果上报
 *
 * ═══════════════════════════════════════════════════════════════════════
 *   USART5 半双工总线 (PC12=TX, PD2=RX)
 *   - RX: DMA1_Stream0 (CIRCULAR) — 复用视觉传感器的 DMA 硬件
 *   - TX: DMA1_Stream7 (NORMAL)   — 独占，支持多帧排队发送
 * ═══════════════════════════════════════════════════════════════════════
 *
 * 接收帧格式 (定长 9 字节):
 *   [0xAA][0x09][MODE][SPIN][ORIGIN][T1][T2][T3][0x55]
 *
 *   MODE   : 0=单发  1=连发
 *   SPIN   : 0=无旋  1=上旋  2=下旋
 *   ORIGIN : 0=a点  1=b点  2=c点
 *   T1/T2/T3: 目标区域编号 (0~9)
 *     0=A1  1=A2  2=A2上  3=A2下  4=A3
 *     5=B1  6=B2  7=B2上  8=B2下  9=B3
 *
 *   单发时只读取 T1，T2/T3 忽略（填任意值）
 *   连发时 T1/T2/T3 全部有效，三个目标可相同可不同
 *
 * 发送帧格式 (定长 9 字节):
 *   [0xAA][0x55][0x07][ACT_H][ACT_L][CNT][0x00][0x55][0xAA]
 *   ACT = first_ball_target (uint16_t, big-endian)
 *   CNT = ball_count (uint8_t)
 */
#ifndef SCREEN_PROTOCOL_H
#define SCREEN_PROTOCOL_H

#include "base_peripheral.h"
#include "cmsis_os.h"
#include <stdint.h>
#include <stdbool.h>
#include "control_logic.h"

/* ================================================================ */
/* ===== 协议常量 ===== */
/* ================================================================ */

#define SCREEN_PROTOCOL_HEAD        0xAA   /**< 帧头字节 */
#define SCREEN_PROTOCOL_TAIL        0x55   /**< 帧尾字节 */
#define SCREEN_FRAME_LEN            9     /**< 接收帧定长字节数 */

/* ================================================================ */
/* ===== 串口屏工作模式枚举 ===== */
/* ================================================================ */
/* 与 ScreenConfig_t.work_mode 共用枚举，0=单发 1=连发 */

#define SCREEN_MODE_SINGLE   0    /**< 单发 */
#define SCREEN_MODE_BURST   1    /**< 连发（3连发） */
/* 兼容旧代码别名 */
#define SCREEN_MODE_BURST_3 SCREEN_MODE_BURST
#define SCREEN_MODE_COUNT   2

/* ================================================================ */
/* ===== 串口屏配置结构体 ===== */
/* ================================================================ */

/**
 * @brief  串口屏下发配置结构体（线程安全写入对象）
 * @note   由串口屏通过 Screen_ParseRxData 写入，由其他任务通过
 *         ScreenConfig_GetCopy 读取（互斥锁保护）
 */
typedef struct {
    uint8_t         work_mode;       /**< 工作模式: 0=单发  1=连发 */
    ShootSpin_e       shoot_spin;      /**< 旋转模式: 0=无旋  1=上旋  2=下旋 */
    ShootOrigin_e     shoot_origin;    /**< 发球起点: 0=A  1=B  2=C */
    uint8_t         target_count;    /**< 有效目标数量: 单发=1  连发=3 */
    ShootTarget_e   targets[3];       /**< 目标区域列表 (最多3个) */
} ScreenConfig_t;

/* ================================================================ */
/* ===== 全局单例声明 ===== */
/* ================================================================ */

extern osThreadId_t g_task_screen_handle;

/* ================================================================ */
/* ===== 公共 API ===== */
/* ================================================================ */

/**
 * @brief  串口屏模块静态初始化
 * @note   在 FreeRTOS 启动前调用（osKernelInitialize 之前）
 */
void Screen_InitModule(void);

/**
 * @brief  从 UART5 DMA 环形缓冲区解析串口屏指令帧
 * @retval true  解析出完整有效帧并更新了全局配置
 * @retval false 缓冲区中无完整帧或帧校验失败
 */
bool Screen_ParseRxData(void);

/**
 * @brief  线程安全读取当前串口屏配置
 * @param  out[out]  输出缓冲区指针
 * @return true  读取成功
 * @return false out 为 NULL
 */
bool ScreenConfig_GetCopy(ScreenConfig_t *out);

/**
 * @brief  向串口屏发送发球结果帧
 *
 * 发送帧格式 (9 字节):
 *   [0xAA][0x55][0x07][ACT_H][ACT_L][CNT][0x00][0x55][0xAA]
 *
 * @param  first_ball_target  首次落球对应的区域编号 (ShootTarget_e)
 * @param  ball_count        落球数量 (0~255)
 * @return true  帧已提交 DMA 发送
 * @return false 发送失败（硬件忙或参数无效）
 */
bool Screen_ReportResult(ShootTarget_e first_ball_target, uint8_t ball_count);

/**
 * @brief  获取串口屏任务句柄指针
 */
osThreadId_t *Screen_GetTaskHandlePtr(void);

/**
 * @brief  标记配置就绪（通知 Task_ControlLogic 可以启动了）
 * @note   由 Screen_ParseRxData 解析成功帧后调用
 */
void Screen_SignalConfigReady(void);

/**
 * @brief  查询是否有新的有效配置到达（供 Task_ControlLogic 轮询）
 * @retval true  有新配置未读取
 * @retval false 无新配置
 */
bool Screen_HasNewConfig(void);

/**
 * @brief  清除新配置标记（供 Task_ControlLogic 消费后调用）
 */
void Screen_ClearNewConfigFlag(void);

/* ================================================================ */
/* ===== 任务入口 ===== */
/* ================================================================ */

void Task_Screen(void *argument);
/**
 * @brief  提交解析后的帧配置到全局结构体（互斥锁保护）
 */
 void commit_config(const ScreenConfig_t *cfg);
#endif /* SCREEN_PROTOCOL_H */

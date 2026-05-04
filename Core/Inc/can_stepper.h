/**
 * @file       can_stepper.h
 * @brief      张大头 Emm_V5.0 步进闭环 CAN 通信模块
 *
 * ╔══════════════════════════════════════════════════════════════════╗
 * ║  STM32F407 + FreeRTOS + CAN1 (500kbps) + 4 节点            ║
 * ║  ID 1-2: 云台 (位置模式 0xFD)   ID 3-4: 摩擦轮 (速度模式 0xF6) ║
 * ║                                                                  ║
 * ║  【协议纠偏 — Emm_V5 ExtId 规范】                           ║
 * ║  ExtId 高 8 位 = node_id，低 8 位 = 分包序号 (Packet Index)  ║
 * ║  功能码 (0xF6/0xFD/0xFF) 必须放在 Data[0]，绝不能放 ExtId！   ║
 * ╚══════════════════════════════════════════════════════════════════╝
 *
 * 使用方法:
 *   1. CubeMX 生成 MX_CAN1_Init() 后，在 can.c 的 USER CODE BEGIN 区域
 *      调用 CAN1_Filter_Init(&hcan1)（已完成，无需手动添加）
 *   2. 操作 Gimbal_Yaw / Gimbal_Pitch / Fric_Left / Fric_Right 全局实例
 */
#ifndef CAN_STEPPER_H
#define CAN_STEPPER_H

#include "base_peripheral.h"
#include "cmsis_os.h"
#include <stdint.h>
#include <stdbool.h>

/* ================================================================ */
/* ===================== 节点 ID ================================ */
/* ================================================================ */

#define ZDT_NODE_ID_YAW       1U   /* 云台方位轴 */
#define ZDT_NODE_ID_PITCH     2U   /* 云台俯仰轴 */
#define ZDT_NODE_ID_FRICTION1 3U   /* 摩擦轮左 (Fric_L) */
#define ZDT_NODE_ID_FRICTION2 4U   /* 摩擦轮右 (Fric_R) */

/* ================================================================ */
/* =================== CAN 协议命令字 =========================== */
/* ================================================================ */

/* 使能/失能 — [0xF3] [0xAB] [state] [0x00] [0x00] [0x6B]  (DLC=6, StdId=node_id) */
#define ZDT_CMD_ENABLE        0xF3
#define ZDT_CMD_ENABLE_MAGIC1 0xAB

/* 速度模式 0xF6 — DLC=7, ExtId=node_id<<8|0x00
 * Data = {0xF6, dir, speed_H, speed_L, acc, sync_flag, 0x6B} */
#define ZDT_CMD_SET_SPEED     0xF6

/* 绝对位置模式 0xFD — 分两包，DLC=8+5, ExtId=node_id<<8|PacketIndex
 * Packet0: Data = {0xFD, dir, speed_H, speed_L, acc, P3, P2, P1}
 * Packet1: Data = {0xFD, P0, 0x01, sync_flag, 0x6B} */
#define ZDT_CMD_SET_POSITION  0xFD

/* 查询实时位置 0x36 — DLC=8, StdId=node_id
 * Data = {0x36, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00} */
#define ZDT_CMD_QUERY_POS     0x36

/* 查询状态 0x31 — DLC=8, StdId=node_id */
#define ZDT_CMD_QUERY_STATUS  0x31

/* 多机同步广播帧 0xFF — DLC=3, ExtId=0x0000
 * Data = {0xFF, 0x66, 0x6B} */
#define ZDT_CMD_SYNC_TRIGGER  0xFF
#define ZDT_SYNC_MAGIC        0x66

/* 帧尾固定校验字节 */
#define ZDT_FRAME_TAIL        0x6B

/* ================================================================ */
/* =================== 驱动器细分数 ============================= */
/* ================================================================ */

/**
 * @brief 驱动器细分数宏
 * @note  请根据张大头驱动器实际配置修改此值：
 *          16 细分 → 3200 脉冲/圈  (ZDT_MICROSTEP_16)
 *          32 细分 → 6400 脉冲/圈  (ZDT_MICROSTEP_32)
 *          默认: 16 细分
 */
#define ZDT_MICROSTEP         16U
#if ZDT_MICROSTEP == 16
    #define ZDT_PULSES_PER_ROTATION  3200U
#elif ZDT_MICROSTEP == 32
    #define ZDT_PULSES_PER_ROTATION  6400U
#elif ZDT_MICROSTEP == 64
    #define ZDT_PULSES_PER_ROTATION  12800U
#else
    #define ZDT_PULSES_PER_ROTATION  3200U  /* 默认 16 细分 */
#endif

/* ================================================================ */
/* =================== CAN 邮箱超时 ============================= */
/* ================================================================ */

#define ROBOT_CAN_TIMEOUT     5000U   /* 微秒: 发送邮箱等待超时上限 */
#define ROBOT_CAN_POLL_US      10U     /* 微秒: 轮询间隔 */

/* ================================================================ */
/* =================== 电机类型枚举 ============================= */
/* ================================================================ */

typedef enum {
    MOTOR_GIMBAL   = 0,   /* 云台 — 位置模式 */
    MOTOR_FRICTION = 1,   /* 摩擦轮 — 速度模式 */
} Motor_Type_e;

/* ================================================================ */
/* =================== 方向枚举 ================================ */
/* ================================================================ */

typedef enum {
    DIR_CW  = 0,  /* forward / clockwise */
    DIR_CCW = 1,  /* reverse / counter-clockwise */
} MotorDir_t;

/* ================================================================ */
/* =================== ZDT 步进电机对象 ========================= */
/* ================================================================ */

typedef struct ZDT_Stepper_t ZDT_Stepper_t;

/**
 * @brief ZDT 步进电机对象 (面向对象风格)
 *
 * 云台电机 (Gimbal_Yaw/Pitch):
 *   Gimbal_Yaw.Enable(&Gimbal_Yaw, 1);
 *   Gimbal_Yaw.SetPosition(&Gimbal_Yaw, 0, 5000, 5, 20000);  // 绝对位置模式
 *   Gimbal_Yaw.SetSpeed(&Gimbal_Yaw, 0, 3000, 8, 0);         // 速度模式 (PID 闭环用)
 *
 * 摩擦轮电机 (Fric_Left/Right):
 *   Fric_Left.SetSpeed(&Fric_Left, 0, 1500, 10, 1);          // 速度模式
 *
 * 便捷接口:
 *   FricWheel_SetSpeed(3000);  // 两侧摩擦轮同步启动
 */
struct ZDT_Stepper_t {
    /* ---- 属性 ---- */
    uint8_t       node_id;         /* CAN 节点 ID (1~4) */
    Motor_Type_e  type;            /* 电机类型 */

    /* 反馈数据 (由 CAN Rx 中断更新，主线程只读) */
    int32_t       current_angle;   /* 当前脉冲数 (原始) */
    float         current_deg;     /* 当前角度 (度, 由脉冲换算) */
    int16_t       current_speed;    /* 当前速度 */
    uint8_t       is_online;       /* 在线状态 */
    uint8_t       is_enabled;      /* 使能状态 */

    /* ---- 方法 ---- */
    void  (*Enable)(ZDT_Stepper_t *self, uint8_t state);
    int8_t (*SetSpeed)(ZDT_Stepper_t *self, uint8_t dir, uint16_t speed_rpm,
                       uint8_t acc, uint8_t sync_flag);
    void  (*SetPosition)(ZDT_Stepper_t *self, uint8_t dir, uint16_t speed_rpm,
                         uint8_t acc, uint32_t pulses);
    void  (*RequestStatus)(ZDT_Stepper_t *self);
    void  (*RequestPosition)(ZDT_Stepper_t *self);
};

/* ================================================================ */
/* =================== 函数接口 ================================ */
/* ================================================================ */

/**
 * @brief  ZDT 步进系统初始化
 * @note   必须在 osKernelStart() 之前调用
 */
void ZDT_System_Init(CAN_HandleTypeDef *hcan);

/**
 * @brief  CAN1 过滤器初始化 (内部使用)
 *         配置两个 Filter Bank 实现双 FIFO 负载均衡:
 *           Bank 0 (→ FIFO0): 放行 ExtId 高 8 位 = 0x01/0x02 (云台 ID 1,2)
 *           Bank 1 (→ FIFO1): 放行 ExtId 高 8 位 = 0x03/0x04 (摩擦轮 ID 3,4)
 * @retval 0  成功
 * @retval -1 过滤器配置失败
 * @retval -2 CAN 启动失败
 * @retval -3 中断使能失败
 */
int8_t CAN1_Filter_Init(CAN_HandleTypeDef *hcan);

/**
 * @brief  CAN Rx FIFO0 回调 (由 stm32f4xx_it.c → HAL_CAN_RxFifo0MsgPendingCallback 调用)
 *         解析 ExtId 高 8 位 = 0x01/0x02 的扩展帧
 */
void CanStepper_RxCallback_FIFO0(void);

/**
 * @brief  CAN Rx FIFO1 回调 (由 stm32f4xx_it.c → HAL_CAN_RxFifo1MsgPendingCallback 调用)
 *         解析 ExtId 高 8 位 = 0x03/0x04 的扩展帧
 */
void CanStepper_RxCallback_FIFO1(void);

/* ================================================================ */
/* =================== 摩擦轮便捷接口 ========================== */
/* ================================================================ */

/**
 * @brief  设置摩擦轮速度 (带方向对冲 + 多机同步)
 *
 * @param rpm  目标转速 (RPM)，正值表示轮子向内卷球
 *
 * 防呆设计:
 *   - 地址 3 (Fric_L): 强制 CW (0x00) — 向内卷
 *   - 地址 4 (Fric_R): 强制 CCW (0x01) — 向内卷
 *   - sync_flag: 两个轮子均设 0x01，分别向 ID=3 和 ID=4 发送 0xFF 同步触发
 *
 * @note  调用此函数前应确保两个摩擦轮已使能 (Enable)
 */
void FricWheel_SetSpeed(uint16_t rpm);

/**
 * @brief  停止摩擦轮
 */
void FricWheel_Stop(void);

/* ================================================================ */
/* =================== 全局单例 ================================ */
/* ================================================================ */

extern ZDT_Stepper_t Gimbal_Yaw;
extern ZDT_Stepper_t Gimbal_Pitch;
extern ZDT_Stepper_t Fric_Left;
extern ZDT_Stepper_t Fric_Right;

/* ===== CAN 总线统计 ===== */
typedef struct {
    volatile uint32_t tx_count;
    volatile uint32_t rx_count;
    volatile uint32_t tx_fail_count;
    volatile uint32_t rx_parse_count;
} CAN_Stats_t;
const CAN_Stats_t *CAN_GetStats(void);

/* ===== 摩擦轮便捷接口 ===== */
void FricWheel_SetSpeed(uint16_t rpm);
void FricWheel_SetIndependentSpeed(int16_t rpm_l, int16_t rpm_r);
void FricWheel_Stop(void);

#endif /* CAN_STEPPER_H */

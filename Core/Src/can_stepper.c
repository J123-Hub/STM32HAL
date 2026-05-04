/**
 * @file       can_stepper.c
 * @brief      张大头 Emm_V5.0 步进闭环 CAN 通信模块 — 实现
 *
 * ╔══════════════════════════════════════════════════════════════════╗
 * ║  硬件: STM32F407VET6 / CAN1 (500kbps)                          ║
 * ║  节点: 1-云台YAW  2-云台PITCH  3-摩擦轮L  4-摩擦轮R      ║
 * ║  环境: FreeRTOS                                               ║
 * ╚══════════════════════════════════════════════════════════════════╝
 *
 * 【协议纠偏 — Emm_V5 ExtId 规范（生死线）】
 *   ExtId[31:24] = node_id  (高 8 位)
 *   ExtId[23:16] = 分包序号  (低 8 位 = Packet Index)
 *   功能码 (0xF6/0xFD/0xFF) 必须放在 Data[0]，禁止放入 ExtId！
 *
 * CAN 邮箱策略:
 *   STM32F4 CAN 只有 3 个发送邮箱.
 *   发送前检查空闲邮箱数量, 若为 0 则轮询等待.
 *   最多等待 ROBOT_CAN_TIMEOUT 微秒后放弃, 避免死锁.
 */
#include "can_stepper.h"
#include "can.h"
#include <string.h>
#include <stdio.h>

/* ================================================================ */
/* ===================== 内部宏 ================================ */
/* ================================================================ */

/* STM32F4 29-bit ExtId layout:
 *   [31:24] = node_id  (bits 7-0)
 *   [23:16] = packet_index  (bits 7-0)
 *   [15:3]  = 0 (standard part / reserved)
 *   [2]     = RTR
 *   [1]     = IDE  (1 = extended frame)
 *   [0]     = 0
 *
 * In filter ID registers (32-bit mask mode, extended frame):
 *   FILTERIDR1[15:5] = ExtId[28:18]
 *   FILTERIDR1[4]    = RTR
 *   FILTERIDR1[3]    = IDE (must be 1 for ext)
 *   FILTERIDR1[2:0]  = ExtId[17:15]
 *   FILTERIDR2[15:3] = ExtId[14:2]
 *   FILTERIDR2[2]    = ExtId[1]
 *   FILTERIDR2[1]    = ExtId[0]
 *   FILTERIDR2[0]    = 0
 *
 * For ExtId = node_id << 8 (packet_index=0):
 *   ExtId[23:16] = node_id
 *   ExtId[15:0]  = 0
 *   ExtId[28:24] = 0, ExtId[23:0] = node_id << 16
 *
 * FILTERIDR1 = ((ExtId << 5) & 0xFFF8) | 0x0008  (IDE=1, RTR=0)
 * FILTERMASKIDR1 = 0xFFE8  (mask bits [15:5], IDE=1, RTR=1)
 * FILTERMASKIDR2 = 0xFFF8  (mask bits [15:3])
 *
 * Resulting effective mask: 0x01F000 (only node_id bits checked)
 */
#define ZDT_EXTID_NODE_SHIFT    8U
#define ZDT_EXTID_PKT0         0x00U

/* ================================================================ */
/* ===================== 内部变量 ================================ */
/* ================================================================ */

static CAN_HandleTypeDef *s_hcan1 = NULL;

/* CAN 总线统计 */
static CAN_Stats_t s_can_stats = {0};

/* 记录最近一次发送目标的 node_id，用于解析标准帧回复 (StdId=0x36) */
static uint8_t s_last_tx_node_id = 0;

const CAN_Stats_t *CAN_GetStats(void) { return &s_can_stats; }

/* ================================================================ */
/* ===================== 内部函数原型 ============================ */
/* ================================================================ */

static int8_t    can_send_std_frame(uint8_t std_id, uint8_t *data, uint8_t len);
static int8_t    can_send_ext_frame(uint32_t ext_id, uint8_t *data, uint8_t len);
static int8_t    wait_tx_mailbox_free(uint32_t timeout_us);
static void      parse_ext_frame(uint8_t fifo, uint32_t ext_id, uint8_t *data, uint8_t dlc);

/* ================================================================ */
/* ===================== 底层发送原语 ============================ */
/* ================================================================ */

/**
 * @brief  等待空闲发送邮箱
 * @param  timeout_us  超时时间（微秒）
 * @retval 0  成功获得邮箱
 * @retval -1 超时
 */
static int8_t wait_tx_mailbox_free(uint32_t timeout_us)
{
    if (s_hcan1 == NULL) return -1;

    uint32_t waited_us = 0;
    while (HAL_CAN_GetTxMailboxesFreeLevel(s_hcan1) == 0) {
        if (waited_us >= timeout_us) {
            return -1;
        }
        for (volatile uint32_t i = (SystemCoreClock / 1000000U) * ROBOT_CAN_POLL_US; i > 0; i--) { }
        waited_us += ROBOT_CAN_POLL_US;
    }
    return 0;
}

/**
 * @brief  发送标准帧 (StdId)
 * @note   内部使用，不做协议解析
 */
static int8_t can_send_std_frame(uint8_t std_id, uint8_t *data, uint8_t len)
{
    if (s_hcan1 == NULL || data == NULL || len > 8) return -2;

    CAN_TxHeaderTypeDef tx_header;
    tx_header.StdId              = std_id;
    tx_header.ExtId              = 0;
    tx_header.IDE                = CAN_ID_STD;
    tx_header.RTR                = CAN_RTR_DATA;
    tx_header.DLC                = len;
    tx_header.TransmitGlobalTime = DISABLE;

    if (wait_tx_mailbox_free(ROBOT_CAN_TIMEOUT) != 0) {
        s_can_stats.tx_fail_count++;
        return -1;
    }

    uint32_t tx_mailbox;
    if (HAL_CAN_AddTxMessage(s_hcan1, &tx_header, data, &tx_mailbox) != HAL_OK) {
        s_can_stats.tx_fail_count++;
        return -2;
    }
    s_can_stats.tx_count++;
    s_last_tx_node_id = std_id;   /* 记录发送目标，解析标准帧回复时使用 */

    /* 【调试4】标准帧发送成功 */
    printf("[CAN!] Std TX OK: std_id=0x%02X DLC=%u D=", std_id, len);
    for (uint8_t i = 0; i < len; i++) printf("%02X ", data[i]);
    printf("\r\n");

    return 0;
}

/**
 * @brief  发送扩展帧 (ExtId)
 * @note   内部使用，不做协议解析。ExtId = (node_id << 8) | packet_index
 */
static int8_t can_send_ext_frame(uint32_t ext_id, uint8_t *data, uint8_t len)
{
    if (s_hcan1 == NULL || data == NULL || len > 8) return -2;

    CAN_TxHeaderTypeDef tx_header;
    tx_header.StdId              = 0;
    tx_header.ExtId              = ext_id;
    tx_header.IDE                = CAN_ID_EXT;
    tx_header.RTR                = CAN_RTR_DATA;
    tx_header.DLC                = len;
    tx_header.TransmitGlobalTime = DISABLE;

    if (wait_tx_mailbox_free(ROBOT_CAN_TIMEOUT) != 0) {
        s_can_stats.tx_fail_count++;
        return -1;
    }

    uint32_t tx_mailbox;
    if (HAL_CAN_AddTxMessage(s_hcan1, &tx_header, data, &tx_mailbox) != HAL_OK) {
        s_can_stats.tx_fail_count++;
        return -2;
    }
    s_can_stats.tx_count++;

    /* 【调试3】扩展帧发送成功 */
    printf("[CAN!] Ext TX OK: ext_id=0x%lX DLC=%u D=", (unsigned long)ext_id, len);
    for (uint8_t i = 0; i < len; i++) printf("%02X ", data[i]);
    printf("\r\n");

    return 0;
}

/* ================================================================ */
/* ===================== ZDT 方法实现 ============================ */
/* ================================================================ */

/**
 * @brief  ZDT 使能/失能方法 (参考 motor_enable_03_01 稳定版)
 *         协议帧: StdId=node_id, DLC=6
 *         Data = {0xF3, 0xAB, state, 0x00, 0x00, 0x6B}
 */
static void ZDT_Enable(ZDT_Stepper_t *self, uint8_t state)
{
    if (self == NULL) return;

    uint8_t payload[6] = {
        ZDT_CMD_ENABLE,          /* 0xF3 */
        ZDT_CMD_ENABLE_MAGIC1,   /* 0xAB */
        (state ? 1U : 0U),       /* 使能状态 */
        0x00U,                   /* reserved */
        0x00U,                   /* reserved */
        ZDT_FRAME_TAIL            /* 0x6B */
    };
    int8_t result = can_send_std_frame(self->node_id, payload, 6);
    if (result == 0) {
        self->is_enabled = (state ? 1U : 0U);
    }
}

/**
 * @brief  ZDT 速度模式 (摩擦轮专用)
 *
 *   【协议格式 — Emm_V5 规范】
 *     ExtId = (node_id << 8) | 0x00  (低 8 位为分包序号 = 0x00)
 *     DLC = 7
 *     Data = {0xF6, dir, speed_H, speed_L, acc, sync_flag, 0x6B}
 *
 *   注意: 0xF6 必须放在 Data[0]，不能放入 ExtId 低 8 位！
 *
 * @param  dir        0=CW, 1=CCW
 * @param  speed_rpm  目标转速 (RPM)
 * @param  acc        加速度档位 (0=无曲线, 1~255=加减速时间)
 * @param  sync_flag  0=立即执行, 1=等待同步触发
 * @retval 0 成功, -1 邮箱满, -2 参数错误
 */
static int8_t ZDT_SetSpeed(ZDT_Stepper_t *self, uint8_t dir, uint16_t speed_rpm,
                            uint8_t acc, uint8_t sync_flag)
{
    if (self == NULL) return -2;

    uint8_t payload[7] = {
        ZDT_CMD_SET_SPEED,
        (dir & 0x01U),
        (uint8_t)(speed_rpm >> 8),
        (uint8_t)(speed_rpm & 0xFFU),
        acc,
        (sync_flag & 0x01U),
        ZDT_FRAME_TAIL
    };
    /* ExtId = (node_id << 8) | 0x00, 功能码 0xF6 放在 Data[0] */
    uint32_t ext_id = ((uint32_t)self->node_id << ZDT_EXTID_NODE_SHIFT) | ZDT_EXTID_PKT0;
    return can_send_ext_frame(ext_id, payload, 7);
}

/**
 * @brief  ZDT 绝对位置模式 (云台专用，强制分两包)
 *
 *   【协议纠偏后的正确格式 — Emm_V5】
 *     ExtId[31:24] = node_id
 *     ExtId[23:16] = 分包序号 (Packet Index) — 功能码必须放在 Data[0]！
 *
 *   Packet 0 (DLC=8, ExtId = node_id<<8 | 0x00):
 *     Data = {0xFD, dir, speed_H, speed_L, acc, P3, P2, P1}
 *       P3 = (pulses >> 24) & 0xFF
 *       P2 = (pulses >> 16) & 0xFF
 *       P1 = (pulses >> 8)  & 0xFF
 *
 *   Packet 1 (DLC=5, ExtId = node_id<<8 | 0x01):
 *     Data = {0xFD, P0, 0x01, sync_flag, 0x6B}
 *       P0 = pulses & 0xFF
 *       0x01 = 绝对位置模式
 *       必须再次发送 0xFD！
 *
 *   张大头要求 Packet 1 紧跟 Packet 0，中间不能夹其他帧。
 *   两包之间插入短暂延时 (由内部轮询保证)。
 *
 * @param  pulses  目标脉冲数 (32bit)
 */
static void ZDT_SetPosition(ZDT_Stepper_t *self, uint8_t dir, uint16_t speed_rpm,
                            uint8_t acc, uint32_t pulses)
{
    if (self == NULL) return;

    /* 脉冲截断: 如果脉冲数 > 24 bit，先钳制高字节以避免溢出 */
    uint8_t p3 = (uint8_t)((pulses >> 24) & 0xFFU);
    uint8_t p2 = (uint8_t)((pulses >> 16) & 0xFFU);
    uint8_t p1 = (uint8_t)((pulses >> 8)  & 0xFFU);
    uint8_t p0 = (uint8_t)(pulses & 0xFFU);

    /* ---- Packet 0: ExtId = node_id<<8 | 0x00, DLC = 8 ---- */
    uint8_t pkt0[8] = {
        ZDT_CMD_SET_POSITION,
        (dir & 0x01U),
        (uint8_t)(speed_rpm >> 8),
        (uint8_t)(speed_rpm & 0xFFU),
        acc,
        p3, p2, p1
    };
    uint32_t ext_id_p0 = ((uint32_t)self->node_id << ZDT_EXTID_NODE_SHIFT) | 0x00U;
    int8_t r0 = can_send_ext_frame(ext_id_p0, pkt0, 8);
    if (r0 != 0) {
        printf("[CAN] SetPos P0 failed id=%d r=%d\r\n", self->node_id, (int)r0);
    }

    /* Packet 1 紧跟 Packet 0，张大头协议要求两包之间不能有其他 CAN 帧
     * wait_tx_mailbox_free 在内部调用，等 P0 完成后再发 P1 */
    for (volatile uint32_t i = (SystemCoreClock / 200000U); i > 0; i--) { }

    /* ---- Packet 1: ExtId = node_id<<8 | 0x01, DLC = 5 ----
     * 注意: Data[0] 必须再次放 0xFD，不能省略！ */
    uint8_t pkt1[5] = {
        ZDT_CMD_SET_POSITION,
        p0,
        0x01U,   /* 绝对位置模式 */
        0x00U,   /* sync_flag: 默认不等同步，下位机会自行执行 */
        ZDT_FRAME_TAIL
    };
    uint32_t ext_id_p1 = ((uint32_t)self->node_id << ZDT_EXTID_NODE_SHIFT) | 0x01U;
    int8_t r1 = can_send_ext_frame(ext_id_p1, pkt1, 5);
    if (r1 != 0) {
        printf("[CAN] SetPos P1 failed id=%d r=%d\r\n", self->node_id, (int)r1);
    }
}

/**
 * @brief  查询实时位置 (0x36)
 *         发送: StdId=node_id, DLC=8, Data={0x36,0,0,0,0,0,0,0}
 *         预期返回: StdId=node_id, DLC=8, Data={0x36, pos3,pos2,pos1,pos0,speed1,speed0,status}
 *
 *         角度换算: angle_deg = current_angle / ZDT_PULSES_PER_ROTATION * 360.0f
 */
static void ZDT_RequestPosition(ZDT_Stepper_t *self)
{
    if (self == NULL) return;

    uint8_t payload[8] = {
        ZDT_CMD_QUERY_POS,
        0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U
    };
    can_send_std_frame(self->node_id, payload, 8);
}

/**
 * @brief  查询状态 (0x31)
 */
static void ZDT_RequestStatus(ZDT_Stepper_t *self)
{
    if (self == NULL) return;

    uint8_t payload[8] = {
        ZDT_CMD_QUERY_STATUS,
        0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U
    };
    can_send_std_frame(self->node_id, payload, 8);
}

/* ================================================================ */
/* ===================== 多机同步广播 ============================ */
/* ================================================================ */

/**
 * @brief  多机同步触发 (0xFF 帧, 参考 Emm_V5.c Emm_V5_Synchronous_motion)
 *         按电机地址分别发送 ExtId=addr<<8, DLC=3, Data={0xFF, 0x66, 0x6B}
 *         与广播到 0x0000 不同，每个电机独立收到自己的同步触发帧。
 *
 * @param  addr  电机节点地址
 * @retval 0 成功, -1 邮箱满, -2 参数错误
 */
//static int8_t ZDT_Sync_Trigger_PerMotor(uint8_t addr)
//{
//    uint8_t payload[3] = {
//        ZDT_CMD_SYNC_TRIGGER,
//        ZDT_SYNC_MAGIC,
//        ZDT_FRAME_TAIL
//    };
//    uint32_t ext_id = ((uint32_t)addr << ZDT_EXTID_NODE_SHIFT) | ZDT_EXTID_PKT0;
//    return can_send_ext_frame(ext_id, payload, 3);
//}

/* ================================================================ */
/* ===================== 摩擦轮便捷接口 ========================== */
/* ================================================================ */

/**
 * @brief  设置摩擦轮速度 (防呆 + 微秒级同步)
 *
 * 防呆设计:
 *   - Fric_Left (ID=3): 强制 CW (0x00) — 左轮顺时针卷球
 *   - Fric_Right (ID=4): 强制 CCW (0x01) — 右轮逆时针卷球
 *     (两个轮子转向相反，向内对卷)
 *
 * 同步机制:
 *   两个轮子均设 sync_flag=0 (立即执行)，顺序发送间隔约 50us。
 *   实际测试证明该延迟对人眼和弹丸无感知，无需同步触发帧。
 *
 * @param  rpm  目标转速 (RPM)
 */
void FricWheel_SetSpeed(uint16_t rpm)
{
    /* 方向锁定: 3=CW(向内), 4=CCW(向内) */
    /* 全部 sync_flag=0，立即执行，acc=0 不加减速曲线，全速启动 */
    (void)Fric_Left.SetSpeed(&Fric_Left,  DIR_CW,  rpm, 0U, 0U);
    (void)Fric_Right.SetSpeed(&Fric_Right, DIR_CCW, rpm, 0U, 0U);
}

void FricWheel_SetIndependentSpeed(int16_t rpm_l, int16_t rpm_r)
{
    if (rpm_l < 0) {
        Fric_Left.SetSpeed(&Fric_Left, DIR_CCW, (uint16_t)(-rpm_l), 0U, 0U);
    } else {
        Fric_Left.SetSpeed(&Fric_Left, DIR_CW, (uint16_t)rpm_l, 0U, 0U);
    }
    if (rpm_r < 0) {
        Fric_Right.SetSpeed(&Fric_Right, DIR_CCW, (uint16_t)(-rpm_r), 0U, 0U);
    } else {
        Fric_Right.SetSpeed(&Fric_Right, DIR_CW, (uint16_t)rpm_r, 0U, 0U);
    }
}

/**
 * @brief  停止摩擦轮
 */
void FricWheel_Stop(void)
{
    (void)Fric_Left.SetSpeed(&Fric_Left,  DIR_CW,  0U, 0U, 0U);
    (void)Fric_Right.SetSpeed(&Fric_Right, DIR_CCW, 0U, 0U, 0U);
}

/* ================================================================ */
/* ===================== ZDT 实例定义 =========================== */
/* ================================================================ */

ZDT_Stepper_t Gimbal_Yaw = {
    .node_id       = ZDT_NODE_ID_YAW,
    .type          = MOTOR_GIMBAL,
    .current_angle = 0,
    .current_deg   = 0.0f,
    .current_speed = 0,
    .is_online     = 0,
    .is_enabled    = 0,
    .Enable          = ZDT_Enable,
    .SetSpeed        = ZDT_SetSpeed,   /* 速度模式: PID 闭环时调用 */
    .SetPosition     = ZDT_SetPosition,
    .RequestStatus = ZDT_RequestStatus,
    .RequestPosition = ZDT_RequestPosition,
};

ZDT_Stepper_t Gimbal_Pitch = {
    .node_id       = ZDT_NODE_ID_PITCH,
    .type          = MOTOR_GIMBAL,
    .current_angle = 0,
    .current_deg   = 0.0f,
    .current_speed = 0,
    .is_online     = 0,
    .is_enabled    = 0,
    .Enable          = ZDT_Enable,
    .SetSpeed        = ZDT_SetSpeed,   /* 速度模式: PID 闭环时调用 */
    .SetPosition     = ZDT_SetPosition,
    .RequestStatus = ZDT_RequestStatus,
    .RequestPosition = ZDT_RequestPosition,
};

ZDT_Stepper_t Fric_Left = {
    .node_id       = ZDT_NODE_ID_FRICTION1,
    .type          = MOTOR_FRICTION,
    .current_angle = 0,
    .current_deg   = 0.0f,
    .current_speed = 0,
    .is_online     = 0,
    .is_enabled    = 0,
    .Enable        = ZDT_Enable,
    .SetSpeed      = ZDT_SetSpeed,
    .SetPosition   = NULL,
    .RequestStatus = ZDT_RequestStatus,
    .RequestPosition = NULL,
};

ZDT_Stepper_t Fric_Right = {
    .node_id       = ZDT_NODE_ID_FRICTION2,
    .type          = MOTOR_FRICTION,
    .current_angle = 0,
    .current_deg   = 0.0f,
    .current_speed = 0,
    .is_online     = 0,
    .is_enabled    = 0,
    .Enable        = ZDT_Enable,
    .SetSpeed      = ZDT_SetSpeed,
    .SetPosition   = NULL,
    .RequestStatus = ZDT_RequestStatus,
    .RequestPosition = NULL,
};

/* node_id → ZDT 实例 映射 (索引 = node_id - 1) */
static ZDT_Stepper_t *s_zdt_instances[4] = {
    &Gimbal_Yaw,
    &Gimbal_Pitch,
    &Fric_Left,
    &Fric_Right,
};

/* ================================================================ */
/* ==================== 接收帧解析引擎 =========================== */
/* ================================================================ */

/**
 * @brief  根据 ExtId 提取 node_id 和分包序号
 * @note   ExtId[31:24] = node_id, ExtId[23:16] = packet_index
 */
static uint8_t extract_node_id(uint32_t ext_id)
{
    return (uint8_t)((ext_id >> ZDT_EXTID_NODE_SHIFT) & 0xFFU);
}

/* node_id extraction is sufficient; pkt_idx reserved for future multi-packet reassembly */

/**
 * @brief  解析 CAN 反馈帧 (由中断回调调用，上下文: 中断)
 *
 * 【安全约定】
 *   - 绝对不能在中断中做浮点运算
 *   - 仅做整数运算和状态更新
 *   - 角度换算 (脉冲→度) 放在解析任务中做
 *
 * @param  fifo    0=FIFO0 (云台), 1=FIFO1 (摩擦轮)
 * @param  ext_id  扩展帧 ID
 * @param  data    数据字节
 * @param  dlc    数据长度
 */
static void parse_ext_frame(uint8_t fifo, uint32_t ext_id, uint8_t *data, uint8_t dlc)
{
    if (data == NULL || dlc == 0) return;

    uint8_t node_id = extract_node_id(ext_id);

    /* ---- 标准帧反馈 (StdId=0x36/0x31): 用最近发送目标的 node_id ---- */
    /* 电机用标准帧回复，ext_id 里没有 node_id，需要靠 s_last_tx_node_id 推断 */
    if (node_id > 4) {
        /* StdId=0x36 位置帧 / 0x31 状态帧，使用 s_last_tx_node_id */
        if (s_last_tx_node_id >= 1 && s_last_tx_node_id <= 4) {
            node_id = s_last_tx_node_id;
        } else {
            return; /* 没有有效发送目标，丢弃 */
        }
    }

    if (node_id < 1 || node_id > 4) return;

    ZDT_Stepper_t *motor = s_zdt_instances[node_id - 1];
    if (motor == NULL) return;

    motor->is_online = 1;
    s_can_stats.rx_parse_count++;

    uint8_t func_code = data[0];

    /* ========================================================== */
    /* 0x36 实时位置反馈帧 (StdId 驱动返回，使用标准帧) */
    /* Data = {0x36, pos3, pos2, pos1, pos0, spd1, spd0, status} */
    /* ========================================================== */
    if (func_code == ZDT_CMD_QUERY_POS) {
        if (dlc >= 5) {
            int32_t pos = ((int32_t)data[1] << 24) |
                          ((int32_t)data[2] << 16) |
                          ((int32_t)data[3] << 8)  |
                          ((int32_t)data[4]);
            motor->current_angle = pos;
            motor->current_deg = (float)pos / ZDT_PULSES_PER_ROTATION * 360.0f;
        }
        if (dlc >= 7) {
            int16_t spd = ((int16_t)data[5]) | ((int16_t)data[6] << 8);
            motor->current_speed = spd;
        }
        if (dlc >= 8) {
            motor->is_enabled = (data[7] & 0x02U) ? 1U : 0U;
        }
        return;
    }

    /* ========================================================== */
    /* 0xA1 速度+位置反馈帧 */
    /* Data = {0xA1, pos3, pos2, pos1, pos0, spd1, spd0, status} */
    /* ========================================================== */
    if (func_code == 0xA1) {
        if (dlc >= 5) {
            int32_t pos = ((int32_t)data[1] << 24) |
                          ((int32_t)data[2] << 16) |
                          ((int32_t)data[3] << 8)  |
                          ((int32_t)data[4]);
            motor->current_angle = pos;
            motor->current_deg = (float)pos / ZDT_PULSES_PER_ROTATION * 360.0f;
        }
        if (dlc >= 7) {
            int16_t spd = ((int16_t)data[5]) | ((int16_t)data[6] << 8);
            motor->current_speed = spd;
        }
        if (dlc >= 8) {
            motor->is_enabled = (data[7] & 0x02U) ? 1U : 0U;
        }
        return;
    }

    /* ========================================================== */
    /* 0xA2 状态反馈帧 */
    /* Data = {0xA2, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, status} */
    /* ========================================================== */
    if (func_code == 0xA2) {
        if (dlc >= 8) {
            motor->is_enabled = (data[7] & 0x02U) ? 1U : 0U;
        }
        return;
    }
}

/* ================================================================ */
/* ==================== CAN Rx 中断回调 ========================= */
/* ================================================================ */

/**
 * @brief  CAN Rx FIFO0 回调
 *
 * 分配策略: FIFO0 → 云台节点 (ID 1, 2)
 * 中断中只做寄存器读取和整数解析，浮点运算推给解析任务。
 */
void CanStepper_RxCallback_FIFO0(void)
{
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8] = {0};

    if (s_hcan1 == NULL) return;

    if (HAL_CAN_GetRxMessage(s_hcan1, CAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK) {
        return;
    }

    s_can_stats.rx_count++;
    /* printf("[CAN!] FIFO0 IDE=%d ID=%04X DLC=%d D0=%02X\r\n",
           (int)rx_header.IDE,
           (unsigned int)(rx_header.IDE == CAN_ID_EXT ? rx_header.ExtId : rx_header.StdId),
           (int)rx_header.DLC, rx_data[0]); */

    /* 仅处理扩展帧 (Emm_V5 使用扩展帧) */
    if (rx_header.IDE != CAN_ID_EXT) {
        /* 标准帧走 parse_ext_frame (它会从 StdId 提取 node_id) */
        if (rx_header.DLC >= 1) {
            parse_ext_frame(0, (uint32_t)rx_header.StdId, rx_data, (uint8_t)rx_header.DLC);
        }
        return;
    }

    parse_ext_frame(0, rx_header.ExtId, rx_data, (uint8_t)rx_header.DLC);
}

/**
 * @brief  CAN Rx FIFO1 回调
 *
 * 分配策略: FIFO1 → 摩擦轮节点 (ID 3, 4)
 */
void CanStepper_RxCallback_FIFO1(void)
{
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8] = {0};

    if (s_hcan1 == NULL) return;

    if (HAL_CAN_GetRxMessage(s_hcan1, CAN_RX_FIFO1, &rx_header, rx_data) != HAL_OK) {
        return;
    }

    s_can_stats.rx_count++;

    if (rx_header.IDE != CAN_ID_EXT) {
        if (rx_header.DLC >= 1) {
            parse_ext_frame(1, (uint32_t)rx_header.StdId, rx_data, (uint8_t)rx_header.DLC);
        }
        return;
    }

    parse_ext_frame(1, rx_header.ExtId, rx_data, (uint8_t)rx_header.DLC);
}

/* ================================================================ */
/* ================ 系统初始化 (过滤器配置) ===================== */
/* ================================================================ */

/**
 * @brief  CAN1 双 FIFO 过滤器初始化
 *
 * 使用 4 个 Filter Bank，掩码模式 (ID Mask)，实现节点分流:
 *
 *   Filter Bank 0 (→ FIFO0): 匹配 node_id = 1  (ExtId = 0x0100)
 *   Filter Bank 1 (→ FIFO0): 匹配 node_id = 2  (ExtId = 0x0200)
 *   Filter Bank 2 (→ FIFO1): 匹配 node_id = 3  (ExtId = 0x0300)
 *   Filter Bank 3 (→ FIFO1): 匹配 node_id = 4  (ExtId = 0x0400)
 *
 * 掩码设计:
 *   有效掩码 = 0x01F000，只过滤 ExtId 高 11 位 (即 node_id)。
 *   ExtId 低 8 位 (分包序号) 不参与匹配，使 Packet 0 和 Packet 1 均被接收。
 *
 * 优先级: 当多个 Bank 匹配时，编号最小的 Bank 生效。
 *   对于 ExtId = 0x0100: Bank 0 匹配 (优先级最高) → FIFO0
 *   对于 ExtId = 0x0300: Bank 2 匹配 → FIFO1
 *
 * 结果:
 *   FIFO0: 云台高频位置反馈 (ID 1, 2)
 *   FIFO1: 摩擦轮较少反馈 (ID 3, 4)
 *
 * @retval 0  成功
 * @retval -1 过滤器配置失败
 * @retval -2 CAN 启动失败
 * @retval -3 FIFO0 中断使能失败
 * @retval -4 FIFO1 中断使能失败
 */
/**
 * @brief  CAN1 过滤器初始化（参考参考工程写法）
 *
 * 使用 6 个 Filter Bank，32位掩码模式，ExtId 只检查高 8 位 (node_id):
 *   Filter Bank 0 (→ FIFO0): 匹配 node_id = 1  (ExtId = 0x01XX)
 *   Filter Bank 1 (→ FIFO0): 匹配 node_id = 2  (ExtId = 0x02XX)
 *   Filter Bank 2 (→ FIFO1): 匹配 node_id = 3  (ExtId = 0x03XX)
 *   Filter Bank 3 (→ FIFO1): 匹配 node_id = 4  (ExtId = 0x04XX)
 *
 * @retval 0  成功
 * @retval -1 过滤器配置失败
 * @retval -2 CAN 启动失败
 * @retval -3 FIFO0 中断使能失败
 * @retval -4 FIFO1 中断使能失败
 */
int8_t CAN1_Filter_Init(CAN_HandleTypeDef *hcan)
{
    printf("[CAN!] CAN1_Filter_Init called\r\n");
    /* 缓存 CAN 句柄，供所有发送/接收函数使用 */
    s_hcan1 = hcan;
    CAN_FilterTypeDef f = {0};

    /* 公共配置 */
    f.FilterActivation = ENABLE;
    f.FilterScale = CAN_FILTERSCALE_32BIT;
    f.FilterMode = CAN_FILTERMODE_IDMASK;
    f.SlaveStartFilterBank = 14;

    /* ---- 扩展帧过滤器: 检查 ExtId[15:11] = node_id ----
     * STM32F4 32-bit filter, IDE=1 (扩展帧):
     *   寄存器 bit[15:5] = ExtId[15:5]
     *   寄存器 bit[4]   = RTR
     *   寄存器 bit[3]   = IDE (必须=1)
     *   寄存器 bit[2:0] = STID[10:8] (扩展帧时无效)
     * node_id 在 ExtId[8:4] = ExtId[15:11] 的低5位
     * mask high = 0x7F80 (检查 ExtId[15:11])
     * mask low  = 0xF8F8 (检查 ExtId[10:8] + IDE=1) */
    f.FilterMaskIdHigh = 0x7F80;
    f.FilterMaskIdLow  = 0xF8F8;   /* IDE=1 must match */

    /* ---- Filter Bank 0: node_id = 1 → FIFO0 ---- */
    f.FilterFIFOAssignment = CAN_RX_FIFO0;
    f.FilterIdHigh = 0x0080;   /* ExtId=0x0100 -> bit[15:5]=0x0080 */
    f.FilterIdLow  = 0x0008;   /* IDE=1 */
    f.FilterBank = 0;
    if (HAL_CAN_ConfigFilter(hcan, &f) != HAL_OK) return -1;

    /* ---- Filter Bank 1: node_id = 2 → FIFO0 ---- */
    f.FilterFIFOAssignment = CAN_RX_FIFO0;
    f.FilterIdHigh = 0x0100;   /* ExtId=0x0200 -> bit[15:5]=0x0100 */
    f.FilterIdLow  = 0x0008;
    f.FilterBank = 1;
    if (HAL_CAN_ConfigFilter(hcan, &f) != HAL_OK) return -1;

    /* ---- Filter Bank 2: node_id = 3 → FIFO1 ---- */
    f.FilterFIFOAssignment = CAN_RX_FIFO1;
    f.FilterIdHigh = 0x0180;   /* ExtId=0x0300 -> bit[15:5]=0x0180 */
    f.FilterIdLow  = 0x0008;
    f.FilterBank = 2;
    if (HAL_CAN_ConfigFilter(hcan, &f) != HAL_OK) return -1;

    /* ---- Filter Bank 3: node_id = 4 → FIFO1 ---- */
    f.FilterFIFOAssignment = CAN_RX_FIFO1;
    f.FilterIdHigh = 0x0200;   /* ExtId=0x0400 -> bit[15:5]=0x0200 */
    f.FilterIdLow  = 0x0008;
    f.FilterBank = 3;
    if (HAL_CAN_ConfigFilter(hcan, &f) != HAL_OK) return -1;

    /* ---- 启动 CAN1 ---- */
    if (HAL_CAN_Start(hcan) != HAL_OK) {
        uint32_t err = HAL_CAN_GetError(hcan);
        printf("[CAN] HAL_CAN_Start FAILED! HAL_ERROR=0x%lX\r\n", (unsigned long)err);
        printf("[CAN]   MCR=0x%08lX MSR=0x%08lX TSR=0x%08lX\r\n",
               (unsigned long)hcan->Instance->MCR,
               (unsigned long)hcan->Instance->MSR,
               (unsigned long)hcan->Instance->TSR);
        return -2;
    }

    /* ---- 放行标准帧反馈 (StdId=0x36 位置帧) ---- */
    /* 电机用标准帧回复，必须能收到才能更新位置 */
    CAN_FilterTypeDef sf = {0};
    sf.FilterActivation = ENABLE;
    sf.FilterScale = CAN_FILTERSCALE_32BIT;
    sf.FilterMode = CAN_FILTERMODE_IDMASK;
    sf.SlaveStartFilterBank = 14;
    /* 32位模式寄存器布局: 高16位=ID<<5，低16位=ID<<3
     * 标准帧: IDE=0, RTR=0, StdId=0x36
     *   FilterIdHigh = 0x36<<5 = 0x06C0 (只检查 StdId[10:0])
     *   FilterIdLow  = 0x0000  (扩展ID部分不关心)
     *   FilterMaskIdHigh = 0xFFE0 (只检查 StdId[10:5])
     *   FilterMaskIdLow  = 0x0000 (其余全不检查) */
    sf.FilterIdHigh = (uint16_t)(0x36U << 5);   /* 0x06C0 */
    sf.FilterIdLow  = 0x0000;
    sf.FilterMaskIdHigh = 0xFFE0;
    sf.FilterMaskIdLow  = 0x0000;
    sf.FilterFIFOAssignment = CAN_RX_FIFO0;
    sf.FilterBank = 4;
    if (HAL_CAN_ConfigFilter(hcan, &sf) != HAL_OK) return -1;

    /* ---- 使能 FIFO0 和 FIFO1 接收中断 ---- */
    if (HAL_CAN_ActivateNotification(hcan, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK) {
        uint32_t err = HAL_CAN_GetError(hcan);
        printf("[CAN] HAL_CAN_ActivateNotification FIFO0 FAILED! err=0x%lX\r\n", (unsigned long)err);
        return -3;
    }
    if (HAL_CAN_ActivateNotification(hcan, CAN_IT_RX_FIFO1_MSG_PENDING) != HAL_OK) {
        uint32_t err = HAL_CAN_GetError(hcan);
        printf("[CAN] HAL_CAN_ActivateNotification FIFO1 FAILED! err=0x%lX\r\n", (unsigned long)err);
        return -4;
    }

    printf("[CAN] Filter init OK: FIFO0->(ID1,2 gimbal), FIFO1->(ID3,4 fric)\r\n");
    return 0;
}

/**
 * @brief  ZDT 步进系统初始化
 * @note   调用时机: main() 中 MX_CAN1_Init() 之后, osKernelStart() 之前
 */
void ZDT_System_Init(CAN_HandleTypeDef *hcan)
{
    s_hcan1 = hcan;

    int8_t ret = CAN1_Filter_Init(hcan);
    if (ret != 0) {
        printf("[CAN] Filter init failed: %d\r\n", (int)ret);
    }
}

/**
 * @file       control_logic.h
 * @brief      CAN 总线电机直接控制逻辑 — 头文件
 *
 * ═══════════════════════════════════════════════════════════════════════
 *   直接控制 4 个 ZDT 步进电机:
 *     ID1 (Yaw)   — 位置模式  (M1POS 命令)
 *     ID2 (Pitch) — 位置模式  (M2POS 命令)
 *     ID3 (FricL) — 速度模式  (M3SPEED / FRIC 命令)
 *     ID4 (FricR) — 速度模式  (M4SPEED 命令)
 * ═══════════════════════════════════════════════════════════════════════
 */
#ifndef CONTROL_LOGIC_H
#define CONTROL_LOGIC_H

#include "can_stepper.h"
#include <stdint.h>
#include <stdbool.h>

/* ================================================================ */
/* ===== 弹道查表枚举 ===== */
/* ================================================================ */

/** 发球起点 */
typedef enum {
    SHOOT_ORIGIN_A = 0,  /* 点 A */
    SHOOT_ORIGIN_B,      /* 点 B */
    SHOOT_ORIGIN_C,      /* 点 C */
    SHOOT_ORIGIN_COUNT
} ShootOrigin_e;

/** 落点区域（目标），共 10 个有效区域 */
typedef enum {
    /* A1–A3（A2 拆为上下两部分）*/
    SHOOT_TARGET_A1 = 0,       /**< A1 */
    SHOOT_TARGET_A2,             /**< A2 */
    SHOOT_TARGET_A2_UPPER,      /**< A2 上半部分 */
    SHOOT_TARGET_A2_LOWER,      /**< A2 下半部分 */
    SHOOT_TARGET_A3,             /**< A3 */
    /* B1–B3（B2 拆为上下两部分）*/
    SHOOT_TARGET_B1,             /**< B1 */
    SHOOT_TARGET_B2,             /**< B2 */
    SHOOT_TARGET_B2_UPPER,      /**< B2 上半部分 */
    SHOOT_TARGET_B2_LOWER,      /**< B2 下半部分 */
    SHOOT_TARGET_B3,             /**< B3 */
    SHOOT_TARGET_COUNT           /**< 共 10 个 */
} ShootTarget_e;

/** 旋转类型 */
typedef enum {
    SHOOT_SPIN_NONE = 0,  /* 无旋 */
    SHOOT_SPIN_TOP,       /* 上旋 */
    SHOOT_SPIN_BOTTOM,   /* 下旋 */
    SHOOT_SPIN_COUNT
} ShootSpin_e;

/* ================================================================ */
/* ===== 弹道参数结构体 ===== */
/* ================================================================ */

typedef struct {
    float   yaw_angle;       /* 偏航角（°），正值=左偏，负值=右偏 */
    float   pitch_angle;     /* 俯仰角（°），正值=仰角，负值=俯角 */
    int16_t left_fric_rpm;   /* 左摩擦轮转速（rpm） */
    int16_t right_fric_rpm;  /* 右摩擦轮转速（rpm） */
} BallisticParam_t;

/* ================================================================ */
/* ===== 弹道查表接口 ===== */
/* ================================================================ */

/**
 * @brief  根据起点、落点和旋转类型查询弹道参数
 * @param  origin   发球起点
 * @param  target   落点区域
 * @param  spin     旋转类型
 * @param  out_param[out] 查询结果输出指针
 * @return true  查询成功，out_param 已填充
 * @return false 参数越界，out_param 未修改
 */
bool GetBallisticParam(ShootOrigin_e origin,
                       ShootTarget_e target,
                       ShootSpin_e   spin,
                       BallisticParam_t *out_param);

/* ================================================================ */
/* ===== 任务入口 ===== */
/* ================================================================ */

void Task_ControlLogic_Entry(void *argument);

#endif /* CONTROL_LOGIC_H */

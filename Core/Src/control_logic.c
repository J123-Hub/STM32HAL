/**
 * @file       control_logic.c
 * @brief      CAN 总线电机直接控制逻辑 — 实现
 *
 * ═══════════════════════════════════════════════════════════════════════
 *   通过 USART1 调试串口接收命令，直接控制 4 个 ZDT 步进电机:
 *     ID1 (Yaw)   — 位置模式  (M1POS 命令)
 *     ID2 (Pitch) — 位置模式  (M2POS 命令)
 *     ID3 (FricL) — 速度模式  (M3SPEED / FRIC 命令)
 *     ID4 (FricR) — 速度模式  (M4SPEED 命令)
 *
 *   脉冲换算（16细分，ZDT_PULSES_PER_ROTATION = 3200）:
 *     90 deg = 800 pulse, 180 deg = 1600 pulse, 360 deg = 3200 pulse
 * ═══════════════════════════════════════════════════════════════════════
 */
#include "control_logic.h"
#include "can_stepper.h"
#include "cmsis_os.h"
#include "app_tasks.h"
#include "pwm_servo.h"
#include "gpio.h"
#include "screen_protocol.h"
#include "vision_protocol.h"
#include "esp8266_driver.h"
#include <stdio.h>
#include <string.h>
#include <ctype.h>
#include <math.h>

extern GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin);
extern osMutexId_t   g_system_state_mutex;
extern SystemStatus_t g_system_status;

/* ================================================================ */
/* ===== 弹道调参 CLI 辅助函数 ===== */
/* ================================================================ */

/**
 * @brief  角度（°）→ 脉冲数（ZDT_PULSES_PER_ROTATION 细分）
 */
static uint32_t deg_to_pulses(float deg)
{
    return (uint32_t)(fabsf(deg) * (float)ZDT_PULSES_PER_ROTATION / 360.0f);
}

/**
 * @brief  设置云台 Yaw（偏航角，单位 °）
 *         0° = 机构正中，正值 = 左偏，负值 = 右偏
 */
static void cli_set_yaw(float yaw_deg)
{
    Gimbal_Yaw.Enable(&Gimbal_Yaw, 1);
    uint8_t dir = (yaw_deg >= 0.0f) ? DIR_CW : DIR_CCW;
    uint32_t pulses = deg_to_pulses(yaw_deg);
    Gimbal_Yaw.SetPosition(&Gimbal_Yaw, dir, 2000, 8, pulses);
}

/**
 * @brief  设置云台 Pitch（俯仰角，单位 °）
 *         0° = 机构正中，正值 = 仰角，负值 = 俯角
 */
static void cli_set_pitch(float pitch_deg)
{
    Gimbal_Pitch.Enable(&Gimbal_Pitch, 1);
    uint8_t dir = (pitch_deg >= 0.0f) ? DIR_CW : DIR_CCW;
    uint32_t pulses = deg_to_pulses(pitch_deg);
    Gimbal_Pitch.SetPosition(&Gimbal_Pitch, dir, 2000, 8, pulses);
}

/**
 * @brief  独立设置左右摩擦轮转速（rpm）
 *         左轮 dir=0(CW) 向内卷，右轮 dir=1(CCW) 向内卷
 */
static void cli_set_fric(int16_t rpm_l, int16_t rpm_r)
{
    Fric_Left.Enable(&Fric_Left, 1);
    Fric_Right.Enable(&Fric_Right, 1);
    Fric_Left.SetSpeed(&Fric_Left, DIR_CW, (uint16_t)rpm_l, 0, 0U);
    Fric_Right.SetSpeed(&Fric_Right, DIR_CCW, (uint16_t)rpm_r, 0, 0U);
    printf("[CLI] FRIC left=%d rpm right=%d rpm\r\n", rpm_l, rpm_r);
}

/**
 * @brief  触发一次推球动作（舵机）
 *         90° → 0° 推球 → 归位 90°
 */
static void cli_shoot(void)
{
    extern Servo_t g_ServoPush;
    g_ServoPush.SetAngle(&g_ServoPush, 0.0f);
    osDelay(300);
    g_ServoPush.SetAngle(&g_ServoPush, 90.0f);
}

static void cli_emergency_stop(void)
{
    FricWheel_Stop();
    extern Servo_t g_ServoPush;
    g_ServoPush.SetAngle(&g_ServoPush, 90.0f);
}

/**
 * @brief  打印弹道调参命令帮助
 */
static void cli_print_help(void)
{
    printf(
        "\r\n===== Ballistic CLI =====\r\n"
        "SET YAW   <deg>       | set yaw angle (0=mid, +left, -right) \r\n"
        "SET PITCH <deg>       | set pitch angle (0=mid, +up, -down) \r\n"
        "SET FRIC  <l_rpm> <r_rpm> | set left/right friction wheel rpm\r\n"
        "SHOOT                  | trigger one push-ball cycle\r\n"
        "STOP                  | emergency stop: fric off + servo home\r\n"
        "PARAMS                | print current yaw/pitch/fric\r\n"
        "HELP                  | this help\r\n"
        "-------------------------------\r\n"
        "Example:\r\n"
        "  SET YAW -15.5\r\n"
        "  SET PITCH 20.0\r\n"
        "  SET FRIC 3000 3200\r\n"
        "  SHOOT\r\n"
        "TEST BALLISTIC A A1 TOP\r\n"
        "  TARGET: A1 A2 A2U A2D A3 B1 B2 B2U B2D B3\r\n"
        "==============================\r\n"
    );
}

/**
 * @brief  打印当前弹道参数状态
 */
static void cli_print_params(void)
{
    printf(
        "\r\n[PARAMS] current:\r\n"
        "  YAW:   %.2f deg  (pos=%+ld)\r\n"
        "  PITCH: %.2f deg  (pos=%+ld)\r\n"
        "  FRIC_L: %d rpm\r\n"
        "  FRIC_R: %d rpm\r\n",
        (double)Gimbal_Yaw.current_deg,
        (long)Gimbal_Yaw.current_angle,
        (double)Gimbal_Pitch.current_deg,
        (long)Gimbal_Pitch.current_angle,
        Fric_Left.current_speed,
        Fric_Right.current_speed
    );
}
/* 前向声明，供 TEST BALLISTIC 使用 */
static void apply_ballistic(const BallisticParam_t *bp);
static void apply_ballistic_fast(const BallisticParam_t *bp);
/* ================================================================ */
/* ===== 弹道调参 CLI 命令解析 ===== */
/* ================================================================ */
/**
 * @brief  弹道调参 CLI 解析器
 *
 *  支持的命令（大小写不敏感）：
 *    SET YAW   <deg>
 *    SET PITCH <deg>
 *    SET FRIC  <l_rpm> <r_rpm>
 *    SHOOT
 *    STOP
 *    PARAMS
 *    HELP
 *    SET GIMBAL <yaw_deg> <pitch_deg>
 * @param cmd  原始输入字符串（无需大写化，会自行 tolower 解析）
 * @return true  命令已被识别并处理
 * @return false 命令无法识别，需交给旧协议层
 */
static bool ballistic_cli_parse(const char *cmd)
{
    printf("[CLI] RAW: [%s]\r\n", cmd);
    if (cmd == NULL || cmd[0] == '\0') {
        return false;
    }

    /* 复制一份并统一转小写，避免修改原串 */
    char tmp[DEBUG_CMD_STR_LEN];
    int len = strlen(cmd);
    if (len >= DEBUG_CMD_STR_LEN) {
        len = DEBUG_CMD_STR_LEN - 1;
    }
    for (int i = 0; i < len; i++) {
        tmp[i] = (char)tolower((unsigned char)cmd[i]);
    }
    tmp[len] = '\0';

    /* 跳过前导空格 */
    char *p = tmp;
    while (*p != '\0' && isspace((unsigned char)*p)) p++;

    /* ---- HELP ---- */
    if (strncmp(p, "help", 4) == 0) {
        cli_print_help();
        return true;
    }

    /* ---- PARAMS ---- */
    if (strncmp(p, "params", 6) == 0) {
        cli_print_params();
        return true;
    }

    /* ---- SHOOT ---- */
    if (strncmp(p, "shoot", 5) == 0) {
        cli_shoot();
        return true;
    }

    /* ---- STOP ---- */
    if (strncmp(p, "stop", 4) == 0) {
        cli_emergency_stop();
        return true;
    }

    /* ---- SET ---- */
    if (strncmp(p, "set", 3) == 0) {
        p += 3;
        /* 跳过 SET 和参数之间的空格 */
        while (*p != '\0' && isspace((unsigned char)*p)) p++;

        /* ---- SET YAW ---- */
        if (strncmp(p, "yaw", 3) == 0) {
            p += 3;
            float deg;
            if (sscanf(p, " %f", &deg) == 1) {
                cli_set_yaw(deg);
            } else {
                printf("[CLI] Usage: SET YAW <deg>\r\n");
            }
            return true;
        }

        /* ---- SET PITCH ---- */
        if (strncmp(p, "pitch", 5) == 0) {
            p += 5;
            float deg;
            if (sscanf(p, " %f", &deg) == 1) {
                cli_set_pitch(deg);
            } else {
                printf("[CLI] Usage: SET PITCH <deg>\r\n");
            }
            return true;
        }

        /* ---- SET FRIC ---- */
        if (strncmp(p, "fric", 4) == 0) {
            p += 4;
            int l, r;
            if (sscanf(p, " %d %d", &l, &r) == 2) {
                cli_set_fric((int16_t)l, (int16_t)r);
            } else {
                printf("[CLI] Usage: SET FRIC <l_rpm> <r_rpm>\r\n");
            }
            return true;
        }
        if (strncmp(p, "gimbal", 6) == 0) {
            p += 6;
            float yaw_deg, pitch_deg;
            if (sscanf(p, " %f %f", &yaw_deg, &pitch_deg) == 2) {
                cli_set_yaw(yaw_deg);
                cli_set_pitch(pitch_deg);
            } else {
                printf("[CLI] Usage: SET GIMBAL <yaw_deg> <pitch_deg>\r\n");
            }
            return true;
        }
        

        printf("[CLI] Unknown SET: %s\r\n", p);
        return true;
    }
        /* ---- TEST BALLISTIC ---- */
    if (strncmp(p, "test ballistic", 13) == 0) {
        p += 13;
        while (*p != '\0' && isspace((unsigned char)*p)) p++;

        /* 解析起点: A / B / C（tolower 已处理大小写，额外兼容以防万一）*/
        ShootOrigin_e origin;
        if (strncmp(p, "a", 1) == 0 || strncmp(p, "A", 1) == 0) {
            origin = SHOOT_ORIGIN_A;
        } else if (strncmp(p, "b", 1) == 0 || strncmp(p, "B", 1) == 0) {
            origin = SHOOT_ORIGIN_B;
        } else if (strncmp(p, "c", 1) == 0 || strncmp(p, "C", 1) == 0) {
            origin = SHOOT_ORIGIN_C;
        } else {
            printf("[CLI] Usage: TEST BALLISTIC <A|B|C> <TARGET> <NONE|TOP|BOT>\r\n");
            return true;
        }

        /* 跳过字母 */
        while (*p != '\0' && !isspace((unsigned char)*p)) p++;
        while (*p != '\0' && isspace((unsigned char)*p)) p++;

        /* 解析目标: A1 A2 A2U A2D A3 B1 B2 B2U B2D B3 */
        ShootTarget_e target;
        if (strncmp(p, "a1", 2) == 0) {
            target = SHOOT_TARGET_A1;
        } else if (strncmp(p, "a2u", 3) == 0) {
            target = SHOOT_TARGET_A2_UPPER;
        } else if (strncmp(p, "a2d", 3) == 0) {
            target = SHOOT_TARGET_A2_LOWER;
        } else if (strncmp(p, "a2", 2) == 0) {
            target = SHOOT_TARGET_A2;
        } else if (strncmp(p, "a3", 2) == 0) {
            target = SHOOT_TARGET_A3;
        } else if (strncmp(p, "b1", 2) == 0) {
            target = SHOOT_TARGET_B1;
        } else if (strncmp(p, "b2u", 3) == 0) {
            target = SHOOT_TARGET_B2_UPPER;
        } else if (strncmp(p, "b2d", 3) == 0) {
            target = SHOOT_TARGET_B2_LOWER;
        } else if (strncmp(p, "b2", 2) == 0) {
            target = SHOOT_TARGET_B2;
        } else if (strncmp(p, "b3", 2) == 0) {
            target = SHOOT_TARGET_B3;
        } else {
            printf("[CLI] Usage: TEST BALLISTIC <A|B|C> <TARGET> <NONE|TOP|BOT>\r\n");
            return true;
        }

        /* 跳过目标字符串 */
        while (*p != '\0' && !isspace((unsigned char)*p)) p++;
        while (*p != '\0' && isspace((unsigned char)*p)) p++;

        /* 解析旋转: NONE / TOP / BOT */
        ShootSpin_e spin;
        if (strncmp(p, "top", 3) == 0) {
            spin = SHOOT_SPIN_TOP;
        } else if (strncmp(p, "bot", 3) == 0) {
            spin = SHOOT_SPIN_BOTTOM;
        } else if (strncmp(p, "none", 4) == 0) {
            spin = SHOOT_SPIN_NONE;
        } else {
            printf("[CLI] Usage: TEST BALLISTIC <A|B|C> <TARGET> <NONE|TOP|BOT>\r\n");
            return true;
        }

        /* 查表并应用弹道 */
        BallisticParam_t bp;
        if (GetBallisticParam(origin, target, spin, &bp)) {
            printf("[CLI] BALLISTIC lookup: origin=%c target=%s spin=%s\r\n"
                    "[CLI]   -> YAW=%.1f PITCH=%.1f FRIC_L=%d FRIC_R=%d\r\n",
                    'A' + origin,
                    target < 5 ? ("A1\0A2\0A2U\0A2D\0A3\0" + (target * 4)) : ("B1\0B2\0B2U\0B2D\0B3\0" + ((target - 5) * 4)),
                    spin == SHOOT_SPIN_TOP ? "TOP" : (spin == SHOOT_SPIN_BOTTOM ? "BOT" : "NONE"),
                    (double)bp.yaw_angle,
                    (double)bp.pitch_angle,
                    bp.left_fric_rpm,
                    bp.right_fric_rpm);
            apply_ballistic_fast(&bp);
        } else {
            printf("[CLI] ERROR: GetBallisticParam failed\r\n");
        }
        return true;
    }

    return false;
}

/* ================================================================ */
/* ===== 辅助函数 ===== */
/* ================================================================ */

static inline int32_t abs_i32(int32_t v) { return v >= 0 ? v : -v; }

/* ================================================================ */
/* ===== 调试命令解析 ===== */
/* ================================================================ */

static void debug_parse_command(const char *cmd)
{
    char tmp[64];
    strncpy(tmp, cmd, sizeof(tmp) - 1);
    tmp[sizeof(tmp) - 1] = '\0';

    for (char *p = tmp; *p; p++) {
        if (*p >= 'a' && *p <= 'z') *p = *p - 'a' + 'A';
    }

    int32_t param1; uint8_t dir;
    uint16_t rpm;

    /* ---- M1POS <pulses> <dir> : ID1 位置模式 ---- */
    if (strncmp(tmp, "M1POS", 5) == 0) {
        if (sscanf(tmp + 5, " %ld %hhu", &param1, &dir) == 2) {
            printf("[DBG] M1POS %ld dir=%u\r\n", (long)param1, dir);
            Gimbal_Yaw.Enable(&Gimbal_Yaw, 1);
            Gimbal_Yaw.SetPosition(&Gimbal_Yaw, dir & 1, 2000, 8,
                                    (uint32_t)abs_i32(param1));
        } else {
            printf("[DBG] M1POS <pulses> <dir(0=CW/1=CCW)>\r\n");
        }
    }
    /* ---- M2POS <pulses> <dir> : ID2 位置模式 ---- */
    else if (strncmp(tmp, "M2POS", 5) == 0) {
        if (sscanf(tmp + 5, " %ld %hhu", &param1, &dir) == 2) {
            printf("[DBG] M2POS %ld dir=%u\r\n", (long)param1, dir);
            Gimbal_Pitch.Enable(&Gimbal_Pitch, 1);
            Gimbal_Pitch.SetPosition(&Gimbal_Pitch, dir & 1, 2000, 8,
                                      (uint32_t)abs_i32(param1));
        } else {
            printf("[DBG] M2POS <pulses> <dir(0=CW/1=CCW)>\r\n");
        }
    }
    /* ---- M3SPEED <rpm> <dir> : ID3 速度模式 ---- */
    else if (strncmp(tmp, "M3SPEED", 7) == 0) {
        if (sscanf(tmp + 7, " %hu %hhu", &rpm, &dir) == 2) {
            printf("[DBG] M3SPEED rpm=%u dir=%u\r\n", rpm, dir);
            Fric_Left.Enable(&Fric_Left, 1);
            Fric_Left.SetSpeed(&Fric_Left, dir & 1, rpm, 0, 0U);
        } else {
            printf("[DBG] M3SPEED <rpm> <dir(0=CW/1=CCW)>\r\n");
        }
    }
    /* ---- M4SPEED <rpm> <dir> : ID4 速度模式 ---- */
    else if (strncmp(tmp, "M4SPEED", 7) == 0) {
        if (sscanf(tmp + 7, " %hu %hhu", &rpm, &dir) == 2) {
            printf("[DBG] M4SPEED rpm=%u dir=%u\r\n", rpm, dir);
            Fric_Right.Enable(&Fric_Right, 1);
            Fric_Right.SetSpeed(&Fric_Right, dir & 1, rpm, 0, 0U);
        } else {
            printf("[DBG] M4SPEED <rpm> <dir(0=CW/1=CCW)>\r\n");
        }
    }
    /* ---- FRIC <rpm> : ID3+ID4 同时速度模式 ---- */
    else if (strncmp(tmp, "FRIC", 4) == 0) {
        if (sscanf(tmp + 4, " %hu", &rpm) == 1) {
            printf("[DBG] FRIC rpm=%u\r\n", rpm);
            Fric_Left.Enable(&Fric_Left, 1);
            Fric_Right.Enable(&Fric_Right, 1);
            /* FricWheel_SetSpeed: Fric_Left dir=0(CW), Fric_Right dir=1(CCW) */
            FricWheel_SetSpeed(rpm);
        } else {
            printf("[DBG] FRIC <rpm>\r\n");
        }
    }
    /* ---- STOP : 停止 ID3+ID4 ---- */
    else if (strncmp(tmp, "STOP", 4) == 0) {
        printf("[DBG] STOP\r\n");
        FricWheel_Stop();
    }
    /* ---- ENABLE <id> : 使能指定电机 ---- */
    else if (strncmp(tmp, "ENABLE", 6) == 0) {
        uint8_t id;
        if (sscanf(tmp + 6, " %hhu", &id) == 1) {
            printf("[DBG] ENABLE %u\r\n", id);
            switch (id) {
                case 1: Gimbal_Yaw.Enable(&Gimbal_Yaw, 1);    break;
                case 2: Gimbal_Pitch.Enable(&Gimbal_Pitch, 1); break;
                case 3: Fric_Left.Enable(&Fric_Left, 1);      break;
                case 4: Fric_Right.Enable(&Fric_Right, 1);    break;
                default: printf("[DBG] ENABLE <1-4>\r\n");     break;
            }
        } else {
            printf("[DBG] ENABLE <1-4>\r\n");
        }
    }
    /* ---- DISABLE <id> : 失能指定电机 ---- */
    else if (strncmp(tmp, "DISABLE", 7) == 0) {
        uint8_t id;
        if (sscanf(tmp + 7, " %hhu", &id) == 1) {
            printf("[DBG] DISABLE %u\r\n", id);
            switch (id) {
                case 1: Gimbal_Yaw.Enable(&Gimbal_Yaw, 0);    break;
                case 2: Gimbal_Pitch.Enable(&Gimbal_Pitch, 0); break;
                case 3: Fric_Left.Enable(&Fric_Left, 0);      break;
                case 4: Fric_Right.Enable(&Fric_Right, 0);    break;
                default: printf("[DBG] DISABLE <1-4>\r\n");    break;
            }
        } else {
            printf("[DBG] DISABLE <1-4>\r\n");
        }
    }
    /* ---- STATUS : 打印所有电机状态 ---- */
    else if (strncmp(tmp, "STATUS", 6) == 0) {
        printf("\r\n===== Status =====\r\n");
        printf("ID1 (Yaw):   pos=%+ld deg=%.2f spd=%d en=%d online=%d\r\n",
               (long)Gimbal_Yaw.current_angle,
               (double)Gimbal_Yaw.current_deg,
               Gimbal_Yaw.current_speed,
               Gimbal_Yaw.is_enabled,
               Gimbal_Yaw.is_online);
        printf("ID2 (Pitch): pos=%+ld deg=%.2f spd=%d en=%d online=%d\r\n",
               (long)Gimbal_Pitch.current_angle,
               (double)Gimbal_Pitch.current_deg,
               Gimbal_Pitch.current_speed,
               Gimbal_Pitch.is_enabled,
               Gimbal_Pitch.is_online);
        printf("ID3 (FricL): spd=%d rpm=%d en=%d online=%d\r\n",
               Fric_Left.current_speed,
               Fric_Left.current_speed,
               Fric_Left.is_enabled,
               Fric_Left.is_online);
        printf("ID4 (FricR): spd=%d rpm=%d en=%d online=%d\r\n",
               Fric_Right.current_speed,
               Fric_Right.current_speed,
               Fric_Right.is_enabled,
               Fric_Right.is_online);
        printf("CAN: tx=%lu rx=%lu\r\n",
               (unsigned long)(CAN_GetStats()->tx_count),
               (unsigned long)(CAN_GetStats()->rx_count));
        printf("===================\r\n");
    }
    /* ---- HELP : 打印帮助 ---- */
    else if (strncmp(tmp, "HELP", 4) == 0) {
        printf("\r\n===== Commands =====\r\n");
        printf("M1POS <pulses> <dir>  | ID1 position mode (0=CW,1=CCW)\r\n");
        printf("M2POS <pulses> <dir>  | ID2 position mode\r\n");
        printf("M3SPEED <rpm> <dir>   | ID3 speed mode (independent)\r\n");
        printf("M4SPEED <rpm> <dir>   | ID4 speed mode (independent)\r\n");
        printf("FRIC <rpm>            | ID3+ID4 speed mode (both)\r\n");
        printf("STOP                  | stop ID3+ID4\r\n");
        printf("ENABLE <1-4>          | enable motor\r\n");
        printf("DISABLE <1-4>         | disable motor\r\n");
        printf("STATUS                | print all motor status\r\n");
        printf("HELP                 | this help\r\n");
        printf("-------------------\r\n");
        printf("Pulse: 90deg=800, 180deg=1600, 360deg=3200 (16细分)\r\n");
        printf("===================\r\n");
    }
			 /* ---- BALLSEND <area> <time_ms> <count> : 发送落球状态到手机 APP ---- */
    else if (strncmp(tmp, "BALLSEND", 8) == 0) {
        printf("[DBG] BALLSEND cmd recognized!\r\n");
        uint8_t area; uint16_t time_ms; uint16_t count;
        if (sscanf(tmp + 8, " %hhu %hu %hu", &area, &time_ms, &count) == 3) {
            printf("[DBG] BALLSEND area=%u time=%ums count=%u\r\n", area, time_ms, count);
            Send_Ball_Status_To_APP(area, time_ms, count);
        } else {
            printf("[DBG] BALLSEND <area(0-9)> <time_ms> <count>\r\n");
        }
    }
    else if (tmp[0] != '\0') {
        printf("[DBG] Unknown: %s\r\n", cmd);
    }
}

/* ================================================================ */
/* ===== 弹道查表（乒乓发球） ===== */
/* ================================================================ */
/**
 * @brief  弹道查表表  g_BallisticLUT[起点][落点][旋转]
 *         维度: [3][10][3] = 90 项
 *         初始值均为安全默认值，后续根据实际标定数据填充。
 *
 * 目标索引对应关系:
 *   0=A1  1=A2  2=A2上  3=A2下  4=A3
 *   5=B1  6=B2  7=B2上  8=B2下  9=B3
 */

static const BallisticParam_t g_BallisticLUT[SHOOT_ORIGIN_COUNT]
                                            [SHOOT_TARGET_COUNT]
                                            [SHOOT_SPIN_COUNT] = {
    /* ---- 起点 A ---- */
    [SHOOT_ORIGIN_A] = {
        [SHOOT_TARGET_A1]        = { {  -50.0f,  0.0f,  1740,    -1740    }, {  -50.0f,  0.0f,  1740,    -1740    }, {  -50.0f,  0.0f,  1740,    -1740    } },
        [SHOOT_TARGET_A2]        = { {  -150.0f,  0.0f,  1740,    -1740   }, {  -150.0f,  0.0f,  1740,    -1740   }, {  -150.0f,  0.0f,  1740,    -1740   } },
        [SHOOT_TARGET_A2_UPPER]  = { {  -150.0f,  0.0f,  1740,    -1740   }, {  -150.0f,  0.0f,  1740,    -1740   }, {  -150.0f,  0.0f,  1740,    -1740   } },
        [SHOOT_TARGET_A2_LOWER]  = { {  -195.0f,  0.0f,  1800,    -1800   }, {  -195.0f,  0.0f,  1800,    -1800   }, {  -195.0f,  0.0f,  1800,    -1800   } },
        [SHOOT_TARGET_A3]        = { {  -250.0f,  45.0f,  1650,    -1650  }, {  -250.0f,  45.0f,  1650,    -1650  }, {  -250.0f,  45.0f,  1650,    -1650  } },
        [SHOOT_TARGET_B1]        = { {  -120.0f, 45.0f,  1300,    -1300   }, {  -120.0f, 45.0f,  1300,    -1300   }, {  -120.0f, 45.0f,  1300,    -1300   } },
        [SHOOT_TARGET_B2]        = { {  -200.0f, 45.0f,  1350,    -1350   }, {  -200.0f, 45.0f,  1350,    -1350   }, {  -200.0f, 45.0f,  1350,    -1350   } },
        [SHOOT_TARGET_B2_UPPER]  = { {  -195.0f, 45.0f,  1350,    -1350   }, {  -195.0f, 45.0f,  1350,    -1350   }, {  -195.0f, 45.0f,  1350,    -1350   } },
        [SHOOT_TARGET_B2_LOWER]  = { {  -240.0f, 45.0f,  1400,    -1400   }, {  -240.0f, 45.0f,  1400,    -1400   }, {  -240.0f, 45.0f,  1400,    -1400   } },
        [SHOOT_TARGET_B3]        = { {  -290.0f,  45.0f,   1400,    -1400 }, {  -290.0f,  45.0f,   1400,    -1400 }, {  -290.0f,  45.0f,   1400,    -1400 } },
    },                                                                                                               
    /* ---- 起点 B ---- */                                                                                           
    [SHOOT_ORIGIN_B] = {                                                                                             
        [SHOOT_TARGET_A1]        = { {  90.0f,  45.0f,  1550,    -1550    }, {  90.0f,  45.0f,  1550,    -1550    }, {  90.0f,  45.0f,  1550,    -1550    } },
        [SHOOT_TARGET_A2]        = { {  0.0f,  45.0f,  1550,    -1550     }, {  0.0f,  45.0f,  1550,    -1550     }, {  0.0f,  45.0f,  1550,    -1550     } },
        [SHOOT_TARGET_A2_UPPER]  = { {  -30.0f,  45.0f,  1600,    -1600   }, {  -30.0f,  45.0f,  1600,    -1600   }, {  -30.0f,  45.0f,  1600,    -1600   } },
        [SHOOT_TARGET_A2_LOWER]  = { {  30.0f,  45.0f,  1600,    -1600    }, {  30.0f,  45.0f,  1600,    -1600    }, {  30.0f,  45.0f,  1600,    -1600    } },
        [SHOOT_TARGET_A3]        = { {  -110.0f,  45.0f,  1550,    -1550  }, {  -110.0f,  45.0f,  1550,    -1550  }, {  -110.0f,  45.0f,  1550,    -1550  } },
        [SHOOT_TARGET_B1]        = { {  85.0f,  45.0f,  1400,    -1350    }, {  85.0f,  45.0f,  1400,    -1350    }, {  85.0f,  45.0f,  1400,    -1350    } },
        [SHOOT_TARGET_B2]        = { {  -15.0f,  45.0f,    1300,    -1300 }, {  -15.0f,  45.0f,    1300,    -1300 }, {  -15.0f,  45.0f,    1300,    -1300 } },
        [SHOOT_TARGET_B2_UPPER]  = { {  -30.0f,  45.0f,   1550,    -1550  }, {  -30.0f,  45.0f,   1550,    -1550  }, {  -30.0f,  45.0f,   1550,    -1550  } },
        [SHOOT_TARGET_B2_LOWER]  = { {  30.0f,  45.0f,  1550,    -1550    }, {  30.0f,  45.0f,  1550,    -1550    }, {  30.0f,  45.0f,  1550,    -1550    } },
        [SHOOT_TARGET_B3]        = { {  -115.0f,  45.0f,   1350,    -1350 }, {  -115.0f,  45.0f,   1350,    -1350 }, {  -115.0f,  45.0f,   1350,    -1350 } },
    },                                                                                                               
    /* ---- 起点 C ---- */                                                                                           
    [SHOOT_ORIGIN_C] = {                                                                                             
        [SHOOT_TARGET_A1]        = { {  195.0f,  45.0f,  1600,    -1600   }, {  195.0f,  45.0f,  1600,    -1600   }, {  195.0f,  45.0f,  1600,    -1600   } },
        [SHOOT_TARGET_A2]        = { {  105.0f,  45.0f,  1550,    -1550   }, {  105.0f,  45.0f,  1550,    -1550   }, {  105.0f,  45.0f,  1550,    -1550   } },
        [SHOOT_TARGET_A2_UPPER]  = { {  105.0f,  45.0f,  1550,    -1550   }, {  105.0f,  45.0f,  1550,    -1550   }, {  105.0f,  45.0f,  1550,    -1550   } },
        [SHOOT_TARGET_A2_LOWER]  = { {  80.0f,  45.0f,  1550,    -1550    }, {  80.0f,  45.0f,  1550,    -1550    }, {  80.0f,  45.0f,  1550,    -1550    } },
        [SHOOT_TARGET_A3]        = { {  0.0f,  45.0f,  1500,    -1500     }, {  0.0f,  45.0f,  1500,    -1500     }, {  0.0f,  45.0f,  1500,    -1500     } },
        [SHOOT_TARGET_B1]        = { {  210.0f,  45.0f,  1400,    -1400   }, {  210.0f,  45.0f,  1400,    -1400   }, {  210.0f,  45.0f,  1400,    -1400   } },
        [SHOOT_TARGET_B2]        = { {  125.0f,  45.0f,    1350,    -1350 }, {  125.0f,  45.0f,    1350,    -1350 }, {  125.0f,  45.0f,    1350,    -1350 } },
        [SHOOT_TARGET_B2_UPPER]  = { {  130.0f,  45.0f,    1350,    -1350 }, {  130.0f,  45.0f,    1350,    -1350 }, {  130.0f,  45.0f,    1350,    -1350 } },
        [SHOOT_TARGET_B2_LOWER]  = { {  100.0f,  45.0f,   1350,    -1350  }, {  100.0f,  45.0f,   1350,    -1350  }, {  100.0f,  45.0f,   1350,    -1350  } },
        [SHOOT_TARGET_B3]        = { {  0.0f,  45.0f,   1300,    -1300    }, {  0.0f,  45.0f,   1300,    -1300    }, {  0.0f,  45.0f,   1300,    -1300    } },
    },
};

/* ================================================================ */
/* ===== 弹道查表接口实现 ===== */
/* ================================================================ */

bool GetBallisticParam(ShootOrigin_e       origin,
                       ShootTarget_e       target,
                       ShootSpin_e         spin,
                       BallisticParam_t   *out_param)
{
    if (out_param == NULL) {
        return false;
    }

    if (origin >= SHOOT_ORIGIN_COUNT ||
        target  >= SHOOT_TARGET_COUNT ||
        spin    >= SHOOT_SPIN_COUNT) {
        return false;
    }

    *out_param = g_BallisticLUT[origin][target][spin];
    return true;
}

/* ================================================================ */
/* ===== 全自动比赛状态机 ===== */
/* ================================================================ */

/**
 * @brief  状态机状态（5个）
 *   IDLE            — 空闲，等待串口屏配置
 *   AIMING_SHOOTING — 云台+摩擦轮同时启动（非阻塞并行）
 *   FIRE_SEND_VISION— 等待摩擦轮到位，推球，发0xFF给视觉
 *   WAIT_RESULT     — 等待视觉返回落点数据
 *   NEXT_TARGET     — 判断下一发/下一目标/结束
 *   ERROR           — 异常，复位
 */
typedef enum {
    COMP_STATE_IDLE             = 0,
    COMP_STATE_AIMING_SHOOTING   = 1,
    COMP_STATE_FIRE_SEND_VISION  = 2,
    COMP_STATE_WAIT_RESULT       = 3,
    COMP_STATE_NEXT_TARGET       = 4,
    COMP_STATE_ERROR             = 5,
} CompState_t;

/* 云台到位阈值（度）*/
#define GIMBAL_ARRIVE_THRESHOLD_DEG   1.5f
/* 摩擦轮到位阈值（RPM）*/
#define FRIC_ARRIVE_THRESHOLD_RPM     150
/* 云台到位检测超时（ms），超时后强制发球 */
#define GIMBAL_ARRIVE_TIMEOUT_MS       1500U
/* 视觉等待超时（ms）*/
#define VISION_WAIT_TIMEOUT_MS         1500U

/* PA0 清零按键消抖参数 */
#define PA0_DEBOUNCE_MS       30U
#define PA0_GPIO_PORT          GPIOA
#define PA0_GPIO_PIN           GPIO_PIN_0

static uint32_t s_pa0_last_tick    = 0;
static bool     s_pa0_was_pressed  = false;
static bool     s_pa0_armed        = false;

static bool pa0_key_pressed(void)
{
    GPIO_PinState state = HAL_GPIO_ReadPin(PA0_GPIO_PORT, PA0_GPIO_PIN);
    uint32_t now = HAL_GetTick();

    if (state == GPIO_PIN_SET) {
        if (!s_pa0_armed) {
            if (!s_pa0_was_pressed) {
                s_pa0_was_pressed = true;
                s_pa0_last_tick   = now;
            } else if ((now - s_pa0_last_tick) >= PA0_DEBOUNCE_MS) {
                s_pa0_armed = true;
                s_pa0_was_pressed = false;
                return true;
            }
        }
    } else {
        s_pa0_was_pressed = false;
        s_pa0_armed = false;
    }
    return false;
}

/**
 * @brief  全自动比赛流程上下文（任务级静态变量）
 */
typedef struct {
    CompState_t        state;
    ScreenConfig_t     screen_cfg;
    BallisticParam_t   ballistic;
    ShootTarget_e      current_target;
    uint8_t            target_index;    /* 当前目标索引（T1/T2/T3） */
    uint8_t            total_fired;     /* 本次流程累计发球数 */
    bool               cfg_valid;        /* screen_cfg 是否有效 */
    uint32_t           enter_tick;      /* 进入当前状态的时刻 */
    uint16_t           vision_flight_time_ms;  /* 从视觉队列接收的飞行时间 (ms) */
} CompContext_t;

static CompContext_t s_comp;

/* ================================================================ */
/* ===== 任务入口 ===== */
/* ================================================================ */

/* ================================================================ */
/* ===== 全自动比赛状态机辅助函数 ===== */
/* ================================================================ */

/**
 * @brief  非阻塞检测云台是否到位（替代旧的阻塞等待）
 * @return true 到位
 */
static bool is_gimbal_arrive(float target_yaw_deg, float target_pitch_deg)
{
    float yaw_err   = fabsf(Gimbal_Yaw.current_deg   - target_yaw_deg);
    float pitch_err = fabsf(Gimbal_Pitch.current_deg - target_pitch_deg);
    return (yaw_err < GIMBAL_ARRIVE_THRESHOLD_DEG &&
            pitch_err < GIMBAL_ARRIVE_THRESHOLD_DEG);
}

/**
 * @brief  非阻塞检测摩擦轮是否接近目标转速
 * @param  target_l  目标左轮RPM
 * @param  target_r  目标右轮RPM
 * @return true 接近到位（误差在阈值内）
 */
static bool is_fric_at_speed(int16_t target_l, int16_t target_r)
{
    int16_t cur_l = Fric_Left.current_speed;
    int16_t cur_r = Fric_Right.current_speed;
    return (abs_i32((int32_t)cur_l - (int32_t)target_l) < FRIC_ARRIVE_THRESHOLD_RPM &&
            abs_i32((int32_t)cur_r - (int32_t)target_r) < FRIC_ARRIVE_THRESHOLD_RPM);
}

/**
 * @brief  快速弹道驱动：云台+摩擦轮同时启动，不等待
 *         替代旧的 apply_ballistic_twostep（阻塞等待云台）
 */
static void apply_ballistic_fast(const BallisticParam_t *bp)
{
    cli_set_yaw(bp->yaw_angle);
    cli_set_pitch(bp->pitch_angle);
    /* 摩擦轮独立调速（左/右可不同，支持旋转球）*/
    FricWheel_SetIndependentSpeed(bp->left_fric_rpm, bp->right_fric_rpm);
}

/**
 * @brief  根据弹道参数驱动云台 + 摩擦轮（同步一步）
 */
static void apply_ballistic(const BallisticParam_t *bp)
{
    cli_set_yaw(bp->yaw_angle);
    cli_set_pitch(bp->pitch_angle);
    FricWheel_SetIndependentSpeed(bp->left_fric_rpm, bp->right_fric_rpm);
}

/**
 * @brief  进入新状态（记录时间戳）
 */
static void comp_set_state(CompState_t new_state)
{
    s_comp.state = new_state;
    s_comp.enter_tick = HAL_GetTick();
}

/**
 * @brief  初始化比赛上下文
 */
static void comp_context_init(void)
{
    memset(&s_comp, 0, sizeof(s_comp));
    s_comp.state     = COMP_STATE_IDLE;
    s_comp.cfg_valid = false;
}

/**
 * @brief  复位比赛上下文（舵机归位 + 状态清零）
 * @note   摩擦轮保持当前速度不断开，由操作员的 STOP 命令统一停止
 */
static void comp_reset(void)
{
    extern Servo_t g_ServoPush;
    g_ServoPush.SetAngle(&g_ServoPush, 90.0f);
    comp_context_init();
}

/**
 * @brief  向 APP 上报命中报告（通过 ESP8266 / USART3 / TCP）
 * @param  area_id      落点区域 ID
 * @param  ball_count   累计发球数
 * @param  flight_time  飞行时间 (ms)
 */
static void App_ReportHitToAPP(uint8_t area_id, uint16_t ball_count, uint16_t flight_time)
{
    uint8_t buf[16];
    buf[0]  = 0x55;
    buf[1]  = 0xAA;
    buf[2]  = 0x03;                          /* 上报命令字 */
    buf[3]  = area_id;                        /* 落点区域 */
    buf[4]  = (uint8_t)(ball_count >> 8);    /* ball_count 高字节 */
    buf[5]  = (uint8_t)(ball_count & 0xFF);
    buf[6]  = (uint8_t)(flight_time >> 8);   /* flight_time 高字节 */
    buf[7]  = (uint8_t)(flight_time & 0xFF);
    uint8_t chk = 0;
    for (int i = 0; i < 8; i++) chk += buf[i];
    buf[8]  = chk;
    ESP8266_Send_To_APP(buf, 9);
    printf("[APP] Report: area=%u balls=%u flight=%u ms\r\n",
           area_id, ball_count, flight_time);
}

/* ================================================================ */
/* ===== 任务入口 ===== */
/* ================================================================ */

void Task_ControlLogic_Entry(void *argument)
{
    (void)argument;

    printf("[CTRL] Task_ControlLogic started\r\n");
    cli_print_help();
    comp_context_init();

    for (;;) {
        /* ---- PA0 物理清零按键（10ms 高频检测，消抖 30ms）---- */
        if (pa0_key_pressed()) {
            osMutexAcquire(g_system_state_mutex, osWaitForever);
            g_system_status.ball_count = 0;
            osMutexRelease(g_system_state_mutex);
        }

        /* ---- 处理调试命令（始终接收，CLI 不影响状态机）---- */
        DebugCmdItem_t item;
        if (osMessageQueueGet(g_debug_cmd_queue, &item, NULL,
                              pdMS_TO_TICKS(5)) == osOK) {
            if (!ballistic_cli_parse(item.line)) {
                debug_parse_command(item.line);
            }
        }

        /* ---- 全自动比赛状态机（10ms 轮询粒度）---- */
        switch (s_comp.state) {

            /* ─────────────────────────────────────────────── */
            case COMP_STATE_IDLE: {
                /* 串口屏发来新配置 → 立即启动比赛流程 */
                if (Screen_HasNewConfig()) {
                    Screen_ClearNewConfigFlag();
                    if (ScreenConfig_GetCopy(&s_comp.screen_cfg)) {
                        s_comp.cfg_valid = true;
                        s_comp.target_index   = 0;
                        s_comp.total_fired   = 0;
                        printf("[DEBUG] IDLE: New config received! mode=%u, targets=%u,%u,%u\r\n",
                               s_comp.screen_cfg.work_mode,
                               s_comp.screen_cfg.targets[0],
                               s_comp.screen_cfg.targets[1],
                               s_comp.screen_cfg.targets[2]);
                        comp_set_state(COMP_STATE_AIMING_SHOOTING);
                    } else {
                        comp_set_state(COMP_STATE_ERROR);
                    }
                }
                break;
            }

            /* ─────────────────────────────────────────────── */
            case COMP_STATE_AIMING_SHOOTING: {
                printf("[DEBUG] AIMING_SHOOTING: target_index=%u, target_count=%u\r\n",
                       s_comp.target_index, s_comp.screen_cfg.target_count);
                if (!s_comp.cfg_valid) {
                    comp_set_state(COMP_STATE_ERROR);
                    break;
                }

                /* 检查是否已完成所有发球 */
                if (s_comp.total_fired >= s_comp.screen_cfg.target_count) {
                    printf("[DEBUG] AIMING: All shots completed! total_fired=%u >= target_count=%u\r\n",
                           s_comp.total_fired, s_comp.screen_cfg.target_count);
                    comp_reset();
                    break;
                }

                /* 取当前目标索引对应的目标区域 */
                if (s_comp.target_index >= s_comp.screen_cfg.target_count) {
                    printf("[DEBUG] AIMING: index >= count, goto NEXT_TARGET\r\n");
                    comp_set_state(COMP_STATE_NEXT_TARGET);
                    break;
                }

                s_comp.current_target = s_comp.screen_cfg.targets[s_comp.target_index];
                printf("[DEBUG] AIMING: target_index=%u, current_target=%u (T1=%u,T2=%u,T3=%u)\r\n",
                       s_comp.target_index, s_comp.current_target,
                       s_comp.screen_cfg.targets[0],
                       s_comp.screen_cfg.targets[1],
                       s_comp.screen_cfg.targets[2]);

                /* 查表获取弹道参数 */
                if (!GetBallisticParam(
                        s_comp.screen_cfg.shoot_origin,
                        s_comp.current_target,
                        s_comp.screen_cfg.shoot_spin,
                        &s_comp.ballistic)) {
                    s_comp.target_index++;
                    break;
                }

                /* 云台+摩擦轮同时启动，不等待（核心优化） */
                apply_ballistic_fast(&s_comp.ballistic);
                /* 记录进入 AIMING_SHOOTING 的时刻，用于超时检测 */
                s_comp.enter_tick = HAL_GetTick();

                comp_set_state(COMP_STATE_FIRE_SEND_VISION);
                break;
            }

            /* ─────────────────────────────────────────────── */
            case COMP_STATE_FIRE_SEND_VISION: {
                /* 检查摩擦轮是否接近目标速度，或云台到位超时 */
                bool fric_ready  = is_fric_at_speed(
                    s_comp.ballistic.left_fric_rpm,
                    s_comp.ballistic.right_fric_rpm);
                bool gimbal_ok   = is_gimbal_arrive(
                    s_comp.ballistic.yaw_angle,
                    s_comp.ballistic.pitch_angle);
                uint32_t elapsed = HAL_GetTick() - s_comp.enter_tick;

                /* 云台到位 且 摩擦轮到位 → 推球；超时（最大3s）强制推球 */
                if ((fric_ready && gimbal_ok) || elapsed >= GIMBAL_ARRIVE_TIMEOUT_MS) {
                    printf("[DEBUG] FIRE: Shoot! target=%u, total_fired will be %u\r\n",
                           s_comp.current_target, s_comp.total_fired + 1);
                    Vision_SendLaunchFlag();
                    cli_shoot();
                    s_comp.total_fired++;
                    printf("[DEBUG] FIRE: After shoot, total_fired=%u\r\n", s_comp.total_fired);
                    comp_set_state(COMP_STATE_WAIT_RESULT);
                }
                /* 未到位则本轮轮询，不阻塞 */
                break;
            }

            /* ─────────────────────────────────────────────── */
            case COMP_STATE_WAIT_RESULT: {
                printf("[DEBUG] WAIT_RESULT: waiting for vision data...\r\n");
                VisionData_t v_data = {0};

                osStatus_t qret = osMessageQueueGet(
                    g_vision_queue,
                    &v_data,
                    NULL,
                    pdMS_TO_TICKS(VISION_WAIT_TIMEOUT_MS));

                if (qret == osOK && v_data.valid) {
                    App_IncrementBallCount();
                    s_comp.vision_flight_time_ms = v_data.flight_time_ms;
                    printf("[DEBUG] WAIT_RESULT: Got vision data! area=%u, time=%u ms\r\n",
                           v_data.area_id, v_data.flight_time_ms);
                    printf("flight_time_ms = %d,current_target = %d,total_fired = %d\r\n",v_data.flight_time_ms,(uint8_t)s_comp.current_target,(uint16_t)s_comp.total_fired);
//                    App_ReportHitToAPP(
//                        (uint8_t)s_comp.current_target,
//                        (uint16_t)s_comp.total_fired,
//                        s_comp.vision_flight_time_ms);
//									printf("end id :%d",s_comp.current_target);
//					Send_Ball_Status_To_APP((uint8_t)s_comp.current_target,s_comp.vision_flight_time_ms,(uint16_t)s_comp.total_fired);
//                    comp_set_state(COMP_STATE_NEXT_TARGET);
                } else {
                    /* 超时：视觉未响应，但不清空配置，继续下一发 */
                    printf("[DEBUG] WAIT_RESULT: Vision timeout! Continue to next shot.\r\n");
                    printf("[DEBUG] WAIT_RESULT: total_fired=%u, target_index=%u\r\n",
                           s_comp.total_fired, s_comp.target_index);
                }
                printf("[DEBUG] WAIT_RESULT: Transitioning to NEXT_TARGET\r\n");
                comp_set_state(COMP_STATE_NEXT_TARGET);
                break;
            }

            /* ─────────────────────────────────────────────── */
            case COMP_STATE_NEXT_TARGET: {
                printf("[DEBUG] NEXT_TARGET: before index=%u, total_fired=%u\r\n",
                       s_comp.target_index, s_comp.total_fired);
                /* 连发模式（BURST_3）：每次发球前递增 target_index，重新查表调参 */
                if (s_comp.screen_cfg.work_mode == SCREEN_MODE_BURST_3) {
                    /* 每次发球前递增目标索引，取 T1/T2/T3 中的下一个 */
                    s_comp.target_index++;

                    /* 连发模式：完成 target_count 发球后停止（不循环） */
                    if (s_comp.target_index >= s_comp.screen_cfg.target_count) {
                        printf("[DEBUG] BURST: Completed %u shots! Stop.\r\n", s_comp.total_fired);
                        printf("[CTRL] Burst complete: %u balls\r\n", (unsigned)s_comp.total_fired);
                        comp_reset();
                        break;
                    }

                    s_comp.current_target = s_comp.screen_cfg.targets[s_comp.target_index];
                    printf("[DEBUG] BURST: new target_index=%u, target=%u (T1=%u,T2=%u,T3=%u)\r\n",
                           s_comp.target_index, s_comp.current_target,
                           s_comp.screen_cfg.targets[0],
                           s_comp.screen_cfg.targets[1],
                           s_comp.screen_cfg.targets[2]);

                    /* 重新查表获取弹道参数（云台角度 + 摩擦轮速度） */
                    if (!GetBallisticParam(
                            s_comp.screen_cfg.shoot_origin,
                            s_comp.current_target,
                            s_comp.screen_cfg.shoot_spin,
                            &s_comp.ballistic)) {
                        /* 查表失败，跳到下一目标 */
                        s_comp.target_index++;
                        if (s_comp.target_index >= s_comp.screen_cfg.target_count) {
                            comp_reset();
                        } else {
                            comp_set_state(COMP_STATE_AIMING_SHOOTING);
                        }
                        break;
                    }

                    /* 启动云台 + 摩擦轮（新参数，每次可不同） */
                    apply_ballistic_fast(&s_comp.ballistic);
                    s_comp.enter_tick = HAL_GetTick();
                    printf("[DEBUG] BURST: Apply ballistic done, goto FIRE_SEND_VISION\r\n");
                    comp_set_state(COMP_STATE_FIRE_SEND_VISION);
                    break;
                }

                /* 单发模式 → 下一目标 */
                s_comp.target_index++;

                if (s_comp.target_index >= s_comp.screen_cfg.target_count) {
                    printf("[DEBUG] SINGLE: Match complete! total_fired=%u\r\n", s_comp.total_fired);
                    printf("[CTRL] Match complete: %u balls\r\n",
                           (unsigned)s_comp.total_fired);
                    comp_reset();
                } else {
                    comp_set_state(COMP_STATE_AIMING_SHOOTING);
                }
                break;
            }

            /* ─────────────────────────────────────────────── */
            case COMP_STATE_ERROR:
            default: {
                comp_reset();
                break;
            }
        }

        /* 状态机轮询周期：10ms，避免空转占用过多 CPU */
        osDelay(10);
    }
}

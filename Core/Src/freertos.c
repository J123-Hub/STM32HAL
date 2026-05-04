/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "app_tasks.h"
#include "can_stepper.h"
#include "screen_protocol.h"
#include "esp8266_driver.h"
#include "vision_protocol.h"
#include <string.h>
#include "screen_protocol.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
extern osThreadId_t g_task_servo_handle;
extern osThreadId_t g_task_motor_handle;
extern osThreadId_t g_task_monitor_handle;
extern osThreadId_t g_task_control_handle;
extern osThreadId_t g_task_screen_handle;
extern osThreadId_t g_task_esp_handle;

extern osMessageQueueId_t g_cmd_queue;
extern osMessageQueueId_t g_debug_cmd_queue;

extern osMutexId_t g_system_state_mutex;
extern SystemStatus_t g_system_status;
extern UART_HandleTypeDef huart3;
/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for Task_Vision */
osThreadId_t Task_VisionHandle;
const osThreadAttr_t Task_Vision_attributes = {
  .name = "Task_Vision",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for visionQueue */
osMessageQueueId_t visionQueueHandle;
const osMessageQueueAttr_t visionQueue_attributes = {
  .name = "visionQueue"
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void StartTask02(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* 创建系统状态互斥量 */
  osMutexAttr_t state_mutex_attr = {
    .name = "SystemStateMutex",
    .attr_bits = osMutexPrioInherit,
  };
  g_system_state_mutex = osMutexNew(&state_mutex_attr);

  /* ===== 创建命令队列 ===== */
  osMessageQueueAttr_t cmd_queue_attr = {
    .name = "CmdQueue",
  };
  g_cmd_queue = osMessageQueueNew(CMD_QUEUE_LENGTH, sizeof(Command_t), &cmd_queue_attr);

  /* ===== 创建 Debug 命令队列（USART1 ISR → Task_ControlLogic）===== */
  osMessageQueueAttr_t debug_queue_attr = {
    .name = "DebugCmdQueue",
  };
  g_debug_cmd_queue = osMessageQueueNew(DEBUG_CMD_QUEUE_SIZE, sizeof(DebugCmdItem_t), &debug_queue_attr);

  /* ===== 初始化系统状态 ===== */
  memset(&g_system_status, 0, sizeof(SystemStatus_t));

  /* ===== 初始化屏幕协议模块 ===== */
  Screen_InitModule();

  /* ===== 创建所有任务 ===== */

  /* Task_ControlLogic: CAN 电机直接控制 (命令解析) */
  const osThreadAttr_t task_control_attrs = {
    .name = "Task_ControlLogic",
    .attr_bits = osThreadDetached,
    .stack_size = TASK_STACK_SIZE_CONTROL,
    .priority = (osPriority_t)TASK_PRIORITY_CONTROL,
    .tz_module = 0,
  };
  g_task_control_handle = osThreadNew(Task_ControlLogic_Entry, NULL, &task_control_attrs);

  /* Task_Servo: 舵机控制 */
  const osThreadAttr_t task_servo_attrs = {
    .name = "Task_Servo",
    .attr_bits = osThreadDetached,
    .stack_size = TASK_STACK_SIZE_SERVO,
    .priority = TASK_PRIORITY_SERVO,
    .tz_module = 0,
  };
  g_task_servo_handle = osThreadNew(Task_Servo, NULL, &task_servo_attrs);

  /* Task_Motor: CAN 总线电机控制 */
  const osThreadAttr_t task_motor_attrs = {
    .name = "Task_Motor",
    .attr_bits = osThreadDetached,
    .stack_size = TASK_STACK_SIZE_MOTOR,
    .priority = (osPriority_t)TASK_PRIORITY_MOTOR,
    .tz_module = 0,
  };
  g_task_motor_handle = osThreadNew(Task_Motor, NULL, &task_motor_attrs);

  /* Task_Monitor: 系统监控 */
  const osThreadAttr_t task_monitor_attrs = {
    .name = "Task_Monitor",
    .attr_bits = osThreadDetached,
    .stack_size = TASK_STACK_SIZE_MONITOR,
    .priority = TASK_PRIORITY_MONITOR,
    .tz_module = 0,
  };
  g_task_monitor_handle = osThreadNew(Task_Monitor, NULL, &task_monitor_attrs);

  /* Task_Screen: 串口屏通信 */
  const osThreadAttr_t task_screen_attrs = {
    .name = "Task_Screen",
    .attr_bits = osThreadDetached,
    .stack_size = TASK_STACK_SIZE_SCREEN,
    .priority = TASK_PRIORITY_SCREEN,
    .tz_module = 0,
  };
  g_task_screen_handle = osThreadNew(Task_Screen, NULL, &task_screen_attrs);

  /* Task_ESP: ESP8266 WiFi 通信 */
  const osThreadAttr_t task_esp_attrs = {
    .name = "Task_ESP",
    .stack_size = TASK_STACK_SIZE_ESP,
    .priority = TASK_PRIORITY_ESP,
  };
  g_task_esp_handle = osThreadNew(StartTask_ESP8266, NULL, &task_esp_attrs);

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* Create the queue(s) */
  /* creation of visionQueue */
  visionQueueHandle = osMessageQueueNew (16, sizeof(uint16_t), &visionQueue_attributes);

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of Task_Vision */
  Task_VisionHandle = osThreadNew(StartTask02, NULL, &Task_Vision_attributes);
  g_task_vision_handle = Task_VisionHandle;   // 绑定给 vision_protocol.c 使用

  /* USER CODE BEGIN RTOS_THREADS */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_StartTask02 */
/**
* @brief Function implementing the Task_Vision thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask02 */
void StartTask02(void *argument)
{
  /* USER CODE BEGIN StartTask02 */
  (void)argument;
  printf("[VIS] Task started\r\n");
  /* Infinite loop */
  for(;;)
  {
    g_VisionV2.ParseData(&g_VisionV2);
    osDelay(5);
  }
  /* USER CODE END StartTask02 */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* ================================================================ */
/* ===== ESP8266 WiFi 通信任务 ===== */
/* ================================================================ */

typedef enum {
    PARSE_STANDBY = 0,      /* 等待第一帧 */
    PARSE_ACCUMULATING,     /* 累积中（收到第1帧后进入） */
    PARSE_FIRED             /* 已触发输出，锁定等待超时重置 */
} ParseState_e;

/**
 * @brief  ESP8266 WiFi 通信任务
 *
 * 工作流程:
 *   1. 阻塞初始化 ESP8266 (AP 模式 TCP Server)
 *   2. 主循环: 阻塞等待手机 APP 发来的 9 字节控制帧
 *   3. 协议校验通过后，打印并可对接现有电机控制逻辑
 */
static void print_ball_result(uint8_t mode, uint8_t origin, uint8_t spin,
                              uint8_t t1, uint8_t t2, uint8_t t3)
{
    printf("\r\n=======================================\r\n");
    printf("[ESP] 收到有效发球指令!\r\n");
    printf("[ESP] -> 发球模式: %s\r\n", mode == 0 ? "单发" : "连发");
    printf("[ESP] -> 发球位置: %u\r\n", origin);
    printf("[ESP] -> 旋转方式: %u\r\n", spin);
    if (mode == 0) {
        printf("[ESP] -> 目标落区: %u\r\n", t1);
    } else {
        printf("[ESP] -> 目标落区1: %u\r\n", t1);
        printf("[ESP] -> 目标落区2: %u\r\n", t2);
        printf("[ESP] -> 目标落区3: %u\r\n", t3);
    }
    printf("=======================================\r\n");
}

 void StartTask_ESP8266(void *argument)
 {
     (void)argument;
     printf("[ESP] Task started\r\n");
     /* 阻塞初始化，直到成功 */
     while (ESP8266_Init_TCP_Server() == 0) {
         printf("[ESP] Init failed, retry in 1s...\r\n");
         osDelay(1000);
     }
    /* 连发检测状态（每次连接重置） */
    uint8_t  rx_cmd[9];
    uint8_t  state = 0;
    uint8_t  idx = 0;
    uint8_t  sum = 0;

    /* 累积状态机 */
    static ParseState_e parse_state = PARSE_STANDBY;
    static uint32_t     first_cmd_time = 0;
    static uint8_t      tz[3] = {0, 0, 0};
    static uint8_t      cmd_count = 0;
    static uint8_t      pending_origin = 0;
    static uint8_t      pending_spin = 0;
    static uint8_t      pending_t1 = 0, pending_t2 = 0, pending_t3 = 0;
 
    for (;;) {
        // 每次循环强制清除溢出错误，防止硬件死锁
        __HAL_UART_CLEAR_OREFLAG(&huart3);

        unsigned char c;
        while (esp_ring_buffer_read(&c) == 0) { 
            
            switch(state) {
                case 0: // 步骤 0：雷达搜索帧头 0xAA
                    if(c == 0xAA) {
                        rx_cmd[0] = c; sum = c; state = 1;
                    }
                    break;
                    
                case 1: // 步骤 1：确认帧头 0xBB
                    if(c == 0xBB) {
                        rx_cmd[1] = c; sum += c; state = 2;
                    } else if(c == 0xAA) {
                        // 容错：收到 AA AA BB，保留在状态 1
                    } else {
                        state = 0; 
                    }
                    break;
                    
                case 2: // 步骤 2：确认指令类型 0x02 (手机下发开火指令)
                    if(c == 0x02) {
                        rx_cmd[2] = c; sum += c; idx = 3; state = 3;
                    } else {
                        state = 0; 
                    }
                    break;
                    
                case 3: // 步骤 3：接收数据体段 (Byte 3: 发球点, Byte 4: 旋转, Byte 5: 落点)
                    rx_cmd[idx] = c; sum += c; idx++;
                    if(idx >= 6) {
                        state = 4;
                    }
                    break;
                    
                case 4: // 步骤 4：比对校验和 (Byte 6)
                    rx_cmd[6] = c;
                    if(sum == c) {
                        state = 5;
                    } else {
//                        printf("\r\n[ESP-ERR] 校验和错误! 丢弃此包。\r\n");
                        state = 0;
                    }
                    break;
                    
                case 5: // 步骤 5：帧尾 0x0D
                    if(c == 0x0D) {
                        rx_cmd[7] = c; state = 6;
                    } else {
                        state = 0;
                    }
                    break;
                    
                case 6: // 步骤 6：帧尾 0x0A，完美结束！
                    if(c == 0x0A) {

                        rx_cmd[8] = c;

                        uint32_t current_time = HAL_GetTick();

                        switch (parse_state) {

                            case PARSE_STANDBY:
                                /* 首帧：初始化所有数据 */
                                first_cmd_time = current_time;
                                cmd_count = 1;
                                pending_origin = rx_cmd[3];
                                pending_spin   = rx_cmd[4];
                                pending_t1     = rx_cmd[5];
                                tz[0] = rx_cmd[5]; tz[1] = 0; tz[2] = 0;
                                parse_state = PARSE_ACCUMULATING;
                                break;

                            case PARSE_ACCUMULATING:
                                if (current_time - first_cmd_time > 500) {
                                    /* 超时 → 当作单发立即输出 */
                                    ScreenConfig_t cfg = {
                                        .work_mode    = 0,
                                        .shoot_spin   = (ShootSpin_e)pending_spin,
                                        .shoot_origin = (ShootOrigin_e)pending_origin,
                                        .target_count = 1,
                                        .targets[0]   = (ShootTarget_e)pending_t1,
                                        .targets[1]   = (ShootTarget_e)0,
                                        .targets[2]   = (ShootTarget_e)0,
                                    };
                                    commit_config(&cfg);
                                    print_ball_result(0, pending_origin, pending_spin,
                                                      pending_t1, 0, 0);
                                    parse_state = PARSE_STANDBY;
                                } else {
                                    /* 仍在时间窗口内，累积到 tz */
                                    tz[cmd_count] = rx_cmd[5];  /* cmd_count=1 -> tz[1] */
                                    cmd_count++;

                                    if (cmd_count >= 3) {
                                        /* 满足连发条件 */
                                        pending_t1 = tz[0];
                                        pending_t2 = tz[1];
                                        pending_t3 = tz[2];

                                        ScreenConfig_t cfg = {
                                            .work_mode    = 1,
                                            .shoot_spin   = (ShootSpin_e)pending_spin,
                                            .shoot_origin = (ShootOrigin_e)pending_origin,
                                            .target_count = 3,
                                            .targets[0]   = (ShootTarget_e)pending_t1,
                                            .targets[1]   = (ShootTarget_e)pending_t2,
                                            .targets[2]   = (ShootTarget_e)pending_t3,
                                        };
                                        commit_config(&cfg);
                                        print_ball_result(1, pending_origin, pending_spin,
                                                          pending_t1, pending_t2, pending_t3);

                                        /* 清零缓冲区，进入 FIRED 锁定状态 */
                                        tz[0] = tz[1] = tz[2] = 0;
                                        cmd_count = 0;
                                        parse_state = PARSE_FIRED;
                                    }
                                    /* cmd_count < 3: 仍在累积，保持 ACCUMULATING */
                                }
                                break;

                            case PARSE_FIRED:
                                /* 锁定状态：忽略所有帧，直到超时后自动解锁 */
                                if (current_time - first_cmd_time > 500) {
                                    parse_state = PARSE_STANDBY;
                                }
                                break;
                        }
                    }
                    state = 0;
                    break;
            }
        }
        osDelay(2); 
    }
}

/* USER CODE END Application */


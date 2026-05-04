# 乒乓球发球机器人 — 系统架构设计文档

> **角色分工**: Gemini 担任架构师与技术顾问，Cursor 担任执行工程师，用户担任项目经理与技术决策者。
> **项目代号**: TableTennisRobot (TTR)
> **硬件平台**: STM32F407VET6 + FreeRTOS + STM32CubeMX

---

## 1. 系统总体架构

### 1.1 硬件设备清单

| 设备编号 | 类型 | 通信方式 | 用途 | 控制信号 |
|---------|------|---------|------|---------|
| M1 (Axis 0) | 三维步进电机云台 — 方位轴 | CAN1 | 发射方向 (水平 yaw) | CAN ID 0x101 |
| M2 (Axis 1) | 三维步进电机云台 — 俯仰轴 | CAN1 | 俯仰角度 (pitch) | CAN ID 0x102 |
| M3 (Axis 2) | 三维步进电机云台 — 抛物线轴 | CAN1 | 抛物线高度 | CAN ID 0x103 |
| M4 (Axis 3) | 调速步进电机 — 发射速度轴 | CAN1 | 球速控制 (PWM/Speed) | CAN ID 0x104 |
| M5 (Axis 4) | 调速步进电机 — 第二发射速度 | CAN1 | 备用速度控制 | CAN ID 0x105 |
| S1 (Servo Ch0) | 推球舵机 | PWM/TIM3 | 控制推球机构 | TIM3_CH1 |
| S2 (Servo Ch1) | 截球舵机 | PWM/TIM3 | 控制截球挡板 | TIM3_CH2 |
| S3 (Servo Ch2) | 发射模式舵机 | PWM/TIM3 | 单发/连发切换 | TIM3_CH3 |
| S4 (Servo Ch3) | 预留舵机 | PWM/TIM3 | 备用 | TIM3_CH4 |
| CAM | 摄像头 | UART5 (DMA+Idle) | 接收视觉数据 | UART5 |
| DEBUG | 调试串口 | USART1 | 日志输出 | USART1 |

### 1.2 物理连接

```
STM32F407VET6
├── CAN1 (PB8=RX, PB9=TX)
│   ├── CAN 总线 → 三维云台 (ID: 0x101, 0x102, 0x103)
│   └── CAN 总线 → 调速电机 (ID: 0x104, 0x105)
├── TIM3 (CH1~CH4) → 4路 PWM 舵机输出
├── UART5 (PC12=TX, PD2=RX) → 摄像头数据接收 (DMA+Idle 中断)
├── USART1 (PA9=TX, PA10=RX) → 调试串口 (可选)
└── GPIO → 限位开关 (可选)
```

### 1.3 CAN 总线网络拓扑

```
                    ┌───── CAN_H ───── CAN_L ─────┐
                    │                            │
              ┌─────┴─────┐               ┌─────┴─────┐
              │  三维云台  │               │ 调速电机  │
         ┌────┤ Axis 0~2  │               │Axis 3~4  │
         │    │ 0x101-103 │               │ 0x104-105│
         │    └────────────┘               └──────────┘
    STM32F407
    CAN1 Bus
```

### 1.4 CAN 通信协议

**帧格式**: 标准 CAN 2.0A (11-bit ID)

| CAN ID | 设备 | 方向 | 数据长度 | 说明 |
|--------|------|------|---------|------|
| 0x101 | M1 方位 | 双向 | 8B | 方位轴位置/速度/状态 |
| 0x102 | M2 俯仰 | 双向 | 8B | 俯仰轴位置/速度/状态 |
| 0x103 | M3 抛物线 | 双向 | 8B | 抛物线轴位置/速度/状态 |
| 0x104 | M4 发射速度 | 双向 | 8B | 速度模式控制 |
| 0x105 | M5 备用速度 | 双向 | 8B | 备用速度控制 |
| 0x1FF | 系统广播 | 双向 | 8B | 紧急停止/系统同步 |

**CAN 数据帧结构**:

```
Byte 0: 命令码 (CMD)
Byte 1: 数据1
Byte 2: 数据2
Byte 3: 数据3
Byte 4: 数据4
Byte 5: 数据5
Byte 6: 数据6
Byte 7: 校验/状态
```

**命令码定义**:

| CMD | 名称 | 方向 | 数据含义 |
|-----|------|------|---------|
| 0x01 | MOVE_REL | STM→Motor | [脉冲数 4B] 相对移动 |
| 0x02 | MOVE_ABS | STM→Motor | [目标位置 4B] 绝对移动 |
| 0x03 | SET_SPEED | STM→Motor | [速度值 4B] 设置速度 pps |
| 0x04 | STOP | STM→Motor | 立即停止 |
| 0x05 | EMERGENCY | STM→Motor | 急停 |
| 0x06 | HOME | STM→Motor | 回零 |
| 0x10 | SET_ACCEL | STM→Motor | [加速度 4B] |
| 0x20 | ENABLE | STM→Motor | 使能电机 |
| 0x21 | DISABLE | STM→Motor | 失能电机 |
| 0x30 | GET_POS | STM→Motor | 查询位置 |
| 0x31 | GET_SPEED | STM→Motor | 查询速度 |
| 0x32 | GET_STATUS | STM→Motor | 查询状态 |
| 0xB0 | POS_FEEDBACK | Motor→STM | [当前位置 4B] |
| 0xB1 | STATUS_FEEDBACK | Motor→STM | [状态字] |
| 0xB2 | SPEED_FEEDBACK | Motor→STM | [当前速度 4B] |

---

## 2. 软件架构

### 2.1 模块层次

```
┌─────────────────────────────────────────────────────────┐
│                   应用层 (app_tasks)                     │
│   Task_Camera │ Task_Parser │ Task_Servo │ Task_Motor │
├─────────────────────────────────────────────────────────┤
│                  业务逻辑层 (modules)                    │
│  can_stepper │ stepper_speed │ pwm_servo │ uart_cam  │
├─────────────────────────────────────────────────────────┤
│                 抽象基类层 (base_peripheral)             │
│          Peripheral (OOP-style abstract base)            │
├─────────────────────────────────────────────────────────┤
│                    硬件抽象层 (HAL)                      │
│              CAN1 │ TIM3 │ UART5 │ DMA1                │
├─────────────────────────────────────────────────────────┤
│                     FreeRTOS                            │
│    Tasks │ Queues │ Mutexes │ Semaphores │ Timers      │
└─────────────────────────────────────────────────────────┘
```

### 2.2 面向对象设计 (C 语言)

采用**结构体嵌入继承**模式:

```c
// 基类 — 模拟 C++ 的抽象基类
typedef struct Peripheral {
    PeripheralType_t    type;
    PeripheralState_t   state;
    const char         *name;
    void               *hw_handle;
    const PeripheralOps *ops;    // 虚函数表
    osMutexId_t         mutex;
    uint32_t            error_count;
    PeripheralStatus_t  last_error;
} Peripheral_t;

// 派生类 — 通过嵌入基类实现继承
typedef struct CanStepper {
    Peripheral_t        base;    // ← 基类成员必须是第一个
    CAN_HandleTypeDef  *hcan;
    StepperAxis_t       axes[5];
    uint8_t             axis_count;
    // ... 派生类特有成员
} CanStepper_t;
```

**多态实现**: 通过函数指针表 `PeripheralOps` 实现多态调用

### 2.3 FreeRTOS 任务架构

```
                        ┌─────────────────────┐
                        │   Task_Monitor      │
                        │ (优先级: Low)        │
                        │ 每秒上报系统状态      │
                        └──────────┬──────────┘
                                   │ SystemStatus
┌──────────────────┐    ┌──────────┴──────────┐    ┌──────────────────┐
│   Task_Camera    │───→│   Task_Parser       │───→│  Task_Servo      │
│ (优先级: High)   │    │  (优先级: High)     │    │ (优先级: Med)    │
│ UART5+DMA+Idle  │    │ 命令解析与分发       │    │ PWM 舵机控制     │
│ 摄像头数据接收   │    │                     │    │                  │
└──────────────────┘    └──────────┬──────────┘    └──────────────────┘
                         cmd_queue  │                        │
                                    └────────────────────────┘
                                               ▲
                                    ┌──────────┴──────────┐
                                    │   Task_Motor       │
                                    │  (优先级: High)    │
                                    │  CAN 总线控制      │
                                    │  云台+调速电机     │
                                    └─────────────────────┘
```

**任务配置**:

| 任务 | 优先级 | 栈大小 | 周期/触发 |
|------|--------|--------|----------|
| Task_Camera | High+1 (7) | 512×4=2KB | 事件驱动 (DMA 中断) |
| Task_Parser | High (6) | 512×4=2KB | 事件驱动 (Queue) |
| Task_Motor | High-1 (5) | 512×4=2KB | 事件驱动 (Queue) |
| Task_Servo | AboveNormal (4) | 256×4=1KB | 50ms 周期 |
| Task_Monitor | BelowNormal (3) | 256×4=1KB | 1s 周期 |

**IPC 通信**:

| 队列 | 类型 | 深度 | 数据类型 | 用途 |
|------|------|------|---------|------|
| g_cam_queue | MessageQueue | 8 | uint8_t[512] | 摄像头原始帧数据 |
| g_cmd_queue | MessageQueue | 32 | Command_t | 统一命令分发 |
| g_motor_feedback_queue | MessageQueue | 16 | MotorFeedback_t | CAN 反馈上报 |

---

## 3. 硬件外设分配

### 3.1 TIM 定时器分配

| 定时器 | 用途 | 通道 | 引脚 | 功能 |
|--------|------|------|------|------|
| TIM6 | 系统滴答 (CubeMX) | — | — | 基础定时, 1ms |
| TIM3 | 舵机 PWM 输出 | CH1~CH4 | PC6,PC7,PC8,PC9 | 50Hz PWM |
| TIM4 | 备用 (可用作编码器) | — | — | — |

**TIM3 PWM 配置** (舵机控制):
- 时钟频率: APB1 = 42 MHz
- PSC = 419 (42MHz/420 = 100kHz 计数)
- ARR = 1999 (100kHz/2000 = 50Hz)
- CCRx 映射: 角度 0°→500μs→~25, 180°→2500μs→~125

### 3.2 UART 分配

| UART | 用途 | 波特率 | 模式 | 功能 |
|------|------|--------|------|------|
| UART5 | 摄像头数据 | 115200~921600 | RX DMA + Idle | 接收视觉数据 |
| USART1 | 调试串口 | 115200 | TX DMA | 状态输出 (可选) |

**UART5 DMA 配置**:
- DMA1 Stream 0, Channel 4
- 环形缓冲区: 1024 字节
- 空闲中断 (IDLE) 检测长帧
- 半满/满中断更新 rx_head

### 3.3 CAN 配置

| 参数 | 值 |
|------|---|
| 波特率 | 1 Mbps |
| CAN 时钟 | APB1 = 42 MHz |
| Prescaler | 6 |
| BS1 | 6 Tq |
| BS2 | 1 Tq |
| 采样点 | (1+6)/(1+6+1) = 87.5% |

---

## 4. 舵机控制规格

### 4.1 推球舵机 (S1, Ch0)

| 参数 | 值 |
|------|---|
| 控制角度范围 | 0° ~ 180° |
| 推球位置 | ~90° (中位) |
| 归位位置 | ~0° 或 180° |
| 脉宽范围 | 500μs ~ 2500μs |

**控制逻辑**:
- 接收球 → 推球舵机从 0° 快速推到 90° → 延迟 200ms → 回位
- 单发: 每次推球触发一次动作
- 连发: 连续循环推球动作

### 4.2 截球舵机 (S2, Ch1)

| 参数 | 值 |
|------|---|
| 控制角度范围 | 30° ~ 150° |
| 打开位置 | ~30° (打开通道) |
| 关闭位置 | ~150° (阻断球路) |
| 脉宽范围 | 500μs ~ 2500μs |

### 4.3 发射模式舵机 (S3, Ch2)

| 参数 | 值 |
|------|---|
| 控制角度范围 | 0° ~ 180° |
| 单发位置 | ~45° (单发模式) |
| 连发位置 | ~135° (连发模式) |
| 切换速度 | 平滑过渡 500ms |

---

## 5. 三维云台控制规格

### 5.1 方位轴 (Axis 0, CAN ID 0x101)

| 参数 | 值 |
|------|---|
| 角度范围 | -90° ~ +90° |
| 控制精度 | 0.1° |
| 最大速度 | 10000 pps |
| 回零方式 | 限位开关 + 索引脉冲 |

### 5.2 俯仰轴 (Axis 1, CAN ID 0x102)

| 参数 | 值 |
|------|---|
| 角度范围 | -45° ~ +45° |
| 控制精度 | 0.1° |
| 最大速度 | 8000 pps |
| 回零方式 | 限位开关 |

### 5.3 抛物线轴 (Axis 2, CAN ID 0x103)

| 参数 | 值 |
|------|---|
| 行程范围 | 0 ~ 100mm |
| 控制精度 | 0.01mm |
| 最大速度 | 5000 pps |
| 用途 | 调节球的抛物线轨迹 |

---

## 6. 调速步进电机规格

### 6.1 发射速度控制 (Axis 3, CAN ID 0x104)

| 参数 | 值 |
|------|---|
| 速度范围 | 100 ~ 50000 pps |
| 加速度 | 1000 pps² |
| 控制模式 | 速度模式 (匀速运行) |
| 用途 | 乒乓球发射初速度 |

### 6.2 备用速度控制 (Axis 4, CAN ID 0x105)

| 参数 | 值 |
|------|---|
| 同上 | — |
| 用途 | 第二球路速度或备用 |

---

## 7. 摄像头数据接收

### 7.1 帧格式 (假设协议)

```
帧头: 0xFF 0xFE (2B)
数据类型: 1B
数据长度: 2B (小端)
数据载荷: N B
校验和: 1B
帧尾: 0xFF 0xFF (2B)
```

### 7.2 数据类型

| Type | 名称 | 说明 |
|------|------|------|
| 0x01 | 目标位置 | 球的位置坐标 |
| 0x02 | 运动预测 | 球的运动轨迹预测 |
| 0x03 | 状态查询 | 上位机查询请求 |
| 0x04 | 参数设置 | 速度/角度预设 |

### 7.3 环形缓冲区 + DMA + 空闲中断

```
[ DMA 接收缓冲区 1024B 环形 ]
         │
         ├── 半满中断 ──→ rx_head = 512
         ├── 满中断 ────→ rx_head = 0 (循环)
         └── 空闲中断 ──→ 收到一帧完整数据
                                │
                                ▼
                         [ Task_Camera 读取 ]
                                │
                                ▼
                         [ 帧边界检测 ]
                                │
                                ▼
                         [ g_cam_queue ]
                                │
                                ▼
                          Task_Parser
```

---

## 8. 统一命令协议

### 8.1 Command_t 结构

```c
typedef struct {
    CommandType_t  type;      // 命令类型
    CmdSource_t    source;    // 命令来源

    union {
        struct {
            ServoChannel_t channel;
            int             angle;
            bool            smooth;
        } servo;

        struct {
            uint8_t         axis;
            int32_t         position;
            int32_t         pulses;
            uint32_t        speed;
            bool            is_absolute;
        } stepper;

        struct {
            bool            all_stop;
        } emergency;
    } params;
} Command_t;
```

### 8.2 命令类型枚举

```c
typedef enum {
    CMD_TYPE_NOP = 0,

    // 舵机命令
    CMD_TYPE_SERVO_MOVE,       // 舵机角度控制
    CMD_TYPE_SERVO_MOVE_SMOOTH,// 平滑移动
    CMD_TYPE_SERVO_STOP,       // 停止

    // 云台步进电机命令 (3轴)
    CMD_TYPE_GIMBAL_MOVE_REL,  // 相对移动
    CMD_TYPE_GIMBAL_MOVE_ABS,  // 绝对移动
    CMD_TYPE_GIMBAL_HOME,      // 回零
    CMD_TYPE_GIMBAL_STOP,      // 停止

    // 调速电机命令 (2轴)
    CMD_TYPE_SPEED_MOTOR_SET,  // 设置速度
    CMD_TYPE_SPEED_MOTOR_START,// 启动
    CMD_TYPE_SPEED_MOTOR_STOP, // 停止

    // 系统命令
    CMD_TYPE_EMERGENCY_STOP,   // 紧急停止
    CMD_TYPE_STATUS_QUERY,     // 查询状态

    CMD_TYPE_MAX
} CommandType_t;
```

---

## 9. 系统状态上报

### 9.1 SystemStatus_t

```c
typedef struct {
    // 舵机状态 (4通道)
    int  servo_angle[4];

    // 云台步进电机 (3轴)
    int32_t gimbal_pos[3];
    int32_t gimbal_speed[3];
    bool    gimbal_enabled[3];
    bool    gimbal_moving[3];

    // 调速电机 (2轴)
    int32_t speed_motor_rpm[2];
    bool    speed_motor_running[2];

    // 通信统计
    uint32_t uart_rx_count;
    uint32_t uart_overflow;
    uint32_t can_tx_count;
    uint32_t can_rx_count;

    // 系统
    uint32_t uptime_ms;
} SystemStatus_t;
```

---

## 10. CubeMX 配置清单

### 10.1 需要添加的外设

| 外设 | 配置 | 说明 |
|------|------|------|
| CAN1 | 已配置, PB8/PB9 | 波特率 1Mbps |
| TIM3 | 需添加 | PWM 模式, CH1~CH4, 50Hz |
| UART5 | 需添加 | PC12/PD2, DMA RX, 115200+ |
| USART1 | 可选 | PA9/PA10, 调试串口 |
| DMA1 | 需添加 | Stream0 CH4 (UART5 RX) |
| DMA2 | 可选 | Stream7 CH4 (USART1 TX) |

### 10.2 FreeRTOS 配置

| 配置项 | 值 | 说明 |
|--------|---|------|
| configUSE_PREEMPTION | 1 | 抢占式调度 |
| configUSE_TIME_SLICING | 1 | 时间片轮转 |
| configUSE_TICKLESS_IDLE | 0 | 不使用低功耗 |
| configMINIMAL_STACK_SIZE | 128 | 最小栈 |
| configTOTAL_HEAP_SIZE | 4096 | 总堆 4KB |
| configCHECK_FOR_STACK_OVERFLOW | 2 | 栈溢出检测 |
| configUSE_MUTEXES | 1 | 互斥量 |
| configUSE_RECURSIVE_MUTEXES | 1 | 递归互斥 |
| configQUEUE_REGISTRY_SIZE | 10 | 队列注册 |
| configENABLE_FPU | 1 | 启用 FPU |

---

## 11. 文件结构

```
Core/
├── Inc/
│   ├── main.h
│   ├── app_tasks.h          # 任务与 IPC 层
│   ├── can_stepper.h        # CAN 步进电机 (云台)
│   ├── stepper_speed.h       # CAN 调速电机 (新增)
│   ├── pwm_servo.h          # PWM 舵机
│   ├── uart_cam.h           # 摄像头 UART (增强)
│   └── base_peripheral.h    # 基类抽象
├── Src/
│   ├── main.c               # 入口, 中断回调
│   ├── app_tasks.c         # 任务实现
│   ├── can_stepper.c       # CAN 步进电机
│   ├── stepper_speed.c      # 调速电机 (新增)
│   ├── pwm_servo.c         # PWM 舵机
│   ├── uart_cam.c          # 摄像头 UART
│   ├── base_peripheral.c   # 基类实现
│   ├── freertos.c          # FreeRTOS 初始化
│   ├── gpio.c              # GPIO 配置
│   └── (其他 CubeMX 生成文件)
└── motor_enable.ioc        # CubeMX 项目文件
```

---

## 12. 开发计划

### Phase 1: 框架验证
1. CubeMX 配置 TIM3 (PWM), UART5 (DMA), 确认外设管脚
2. 验证 PWM 舵机单通道输出
3. 验证 UART5 DMA 环形缓冲区 + 空闲中断接收
4. 验证 CAN1 发送/接收基本功能

### Phase 2: 核心模块
1. 完善 `can_stepper.c` — 实现真实 CAN 发送接收
2. 实现 `stepper_speed.c` — 速度控制模式
3. 完善 `uart_cam.c` — 帧解析协议
4. 实现 `app_tasks.c` — 所有任务

### Phase 3: 系统集成
1. 云台三轴联动控制
2. 调速电机速度控制
3. 舵机与电机的时序协调
4. 摄像头数据 → 命令解析 → 执行

### Phase 4: 优化调试
1. 添加调试串口日志
2. 系统状态监控
3. 错误处理与恢复
4. 性能调优

---

## 13. 关键技术要点

### 13.1 CubeMX + 手写代码共存
- CubeMX 生成的代码放在 `/* USER CODE BEGIN/END */` 区域外
- 手写代码放在 `/* USER CODE BEGIN/END */` 区域内
- 任务定义在 `app_tasks.c` 而非 `freertos.c` (避免被覆盖)

### 13.2 CAN 过滤器配置
```c
// 接收所有 CAN ID (后续可按设备过滤)
sFilterConfig.FilterIdHigh   = 0x0000;
sFilterConfig.FilterIdLow    = 0x0000;
sFilterConfig.FilterMaskIdHigh = 0x0000;
sFilterConfig.FilterMaskIdLow  = 0x0000;
sFilterConfig.FilterFIFOAssignment = CAN_RX_FIFO0;
sFilterConfig.FilterBank = 0;
sFilterConfig.FilterMode = CAN_FILTERMODE_IDMASK;
sFilterConfig.FilterScale = CAN_FILTERSCALE_32BIT;
sFilterConfig.FilterActivation = ENABLE;
```

### 13.3 舵机 PWM 计算
- APB1 Timer Clock = 42 MHz (HCLK/4)
- PSC = 419, ARR = 1999 → 频率 = 42MHz/420/2000 = 50Hz
- CCR = pulse_us × 50 / 1000 = pulse_us / 20
- 0° (500μs) → CCR = 25
- 90° (1500μs) → CCR = 75
- 180° (2500μs) → CCR = 125

### 13.4 空闲中断配置
```c
// USART5 配置中启用 IDLE 中断
__HAL_UART_ENABLE_IT(&huart5, UART_IT_IDLE);

// 空闲中断处理
void USART5_IRQHandler(void) {
    if (__HAL_UART_GET_FLAG(&huart5, UART_FLAG_IDLE)) {
        __HAL_UART_CLEAR_IDLEFLAG(&huart5);
        // 计算接收长度, 处理帧数据
    }
    HAL_UART_IRQHandler(&huart5);
}
```

---

*文档版本: v1.0*
*创建日期: 2026-04-24*
*审核状态: 待用户确认*

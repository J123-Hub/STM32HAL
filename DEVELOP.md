# 乒乓球发球机器人 — 开发说明文档

> 本文档作为 SPEC.md 的补充，提供具体的开发指导、代码说明和操作流程。

---

## 目录

1. [项目结构](#1-项目结构)
2. [CubeMX 配置指南](#2-cubemx-配置指南)
3. [模块详解](#3-模块详解)
4. [硬件接线](#4-硬件接线)
5. [编译与烧录](#5-编译与烧录)
6. [调试方法](#6-调试方法)
7. [常见问题](#7-常见问题)

---

## 1. 项目结构

```
motor_enable/
├── SPEC.md                   # 系统架构设计文档
├── DEVELOP.md               # 本文档，开发指南
├── motor_enable.ioc         # CubeMX 项目文件
│
├── Core/
│   ├── Inc/
│   │   ├── main.h
│   │   ├── app_tasks.h     # 任务与 IPC 定义
│   │   ├── can_stepper.h    # CAN 步进电机 (云台 3 轴)
│   │   ├── stepper_speed.h  # CAN 调速电机 (速度控制 2 轴)
│   │   ├── pwm_servo.h     # PWM 舵机 (4 通道)
│   │   ├── uart_cam.h      # UART 摄像头接收 (DMA+Idle)
│   │   └── base_peripheral.h # 基类抽象
│   └── Src/
│       ├── main.c           # 入口 + 中断回调
│       ├── app_tasks.c     # 任务实现
│       ├── can_stepper.c    # CAN 步进电机
│       ├── stepper_speed.c  # CAN 调速电机
│       ├── pwm_servo.c     # PWM 舵机
│       ├── uart_cam.c      # UART 摄像头
│       ├── base_peripheral.c # 基类实现
│       ├── freertos.c      # FreeRTOS 初始化
│       ├── gpio.c          # GPIO 配置
│       └── stm32f4xx_it.c  # 中断处理
│
├── Drivers/
│   ├── CMSIS/              # ARM CMSIS 标准库
│   └── STM32F4xx_HAL_Driver/ # ST HAL 库
│
└── MDK-ARM/
    ├── motor_enable.uvprojx  # Keil 项目文件
    └── (编译输出)
```

---

## 2. CubeMX 配置指南

### 2.1 当前已配置的外设

| 外设 | 管脚 | 配置 |
|------|------|------|
| CAN1 | PB8 (RX), PB9 (TX) | 1 Mbps, 中断使能 |
| SYS | PA13, PA14 | Serial Wire |
| RCC | PH0, PH1 | HSE 25MHz 外部晶振 |
| FreeRTOS | — | CMSIS_V2 |

### 2.2 需要添加的外设

#### 步骤 1: 添加 TIM3 (PWM 舵机输出)

1. 打开 `.ioc` 文件
2. Pinout & Configuration → Timers → TIM3
3. Mode: Internal Clock
4. Channel 1~4: PWM Generation CH1~CH4
5. Parameter Settings:
   - Prescaler: 83
   - Counter Period (ARR): 39999
   - PWM Generation Mode: PWM Mode 1
6. GPIO Settings:
   - PC6 → TIM3_CH1 (推球舵机)
   - PC7 → TIM3_CH2 (截球舵机)
   - PC8 → TIM3_CH3 (发射模式舵机)
   - PC9 → TIM3_CH4 (预留舵机)

#### 步骤 2: 添加 UART5 (摄像头数据接收)

1. Pinout & Configuration → Connectivity → UART5
2. Mode: Asynchronous
3. Parameter Settings:
   - Baud Rate: 115200 (可根据摄像头调整)
   - Word Length: 8 Bits
   - Parity: None
   - Stop Bits: 1
4. GPIO Settings:
   - PC12 → UART5_TX
   - PD2 → UART5_RX
5. NVIC Settings: 启用 USART5 global interrupt

#### 步骤 3: 添加 DMA (UART5 RX)

1. Pinout & Configuration → DMA Settings
2. Add: UART5_RX → DMA1, Stream 0, Channel 4
3. Mode: Circular
4. Direction: Peripheral To Memory
5. Priority: High

#### 步骤 4: 启用 USART1 (调试串口，可选)

1. Pinout & Configuration → Connectivity → USART1
2. Mode: Asynchronous
3. Baud Rate: 115200
4. GPIO: PA9 (TX), PA10 (RX)

#### 步骤 5: 配置 NVIC 中断优先级

在 NVIC 标签页中:

| 中断 | 优先级 | 启用 |
|------|--------|------|
| CAN1_RX0_IRQn | 5 | Yes |
| CAN1_TX_IRQn | 5 | Yes |
| USART5_IRQn | 6 | Yes |

### 2.3 生成代码

1. Project Manager → Project → Toolchain/IDE: MDK-ARM V5.32
2. 点击右上角 **GENERATE CODE**
3. **重要**: 生成代码后，**不要**点击 "Open Project"，否则会覆盖 USER CODE 区域外的代码
4. 用 Keil 打开 `.uvprojx` 文件

### 2.4 CubeMX 重新生成后的操作

每次重新生成代码后，需要手动执行以下步骤:

1. 在 `main.c` 中确认 `HAL_CAN_RxFifo0MsgPendingCallback` 和 `HAL_UART_RxHalfCpltCallback` 等回调函数是否被正确保留
2. 确保 `app_tasks.h/c`、`can_stepper.h/c`、`stepper_speed.h/c`、`pwm_servo.h/c`、`uart_cam.h/c`、`base_peripheral.h/c` 不被覆盖 (这些文件不在 CubeMX 管理范围内)
3. 如果 CubeMX 添加了 `defaultTask`，删除它 (会导致任务句柄重复定义)

---

## 3. 模块详解

### 3.1 基类设计 (base_peripheral)

采用 C 语言的**结构体嵌入**实现面向对象:

```c
// 基类
typedef struct Peripheral {
    PeripheralType_t    type;
    PeripheralState_t   state;
    const char        *name;
    void              *hw_handle;
    const PeripheralOps *ops;
    osMutexId_t        mutex;
    uint32_t           error_count;
    PeripheralStatus_t  last_error;
} Peripheral_t;

// 派生类 (第一个成员必须是基类)
typedef struct CanStepper {
    Peripheral_t    base;  // ← 继承
    CAN_HandleTypeDef *hcan;
    StepperAxis_t   axes[5];
    // ...
} CanStepper_t;
```

**优点**:
- 所有外设共享统一的初始化/状态管理/错误处理框架
- 通过函数指针表实现多态
- 自动线程安全 (每个外设有独立的互斥量)

### 3.2 CAN 步进电机 (can_stepper)

**5 轴映射**:

| 轴号 | 枚举名 | CAN ID | 用途 |
|------|--------|--------|------|
| 0 | GIMBAL_AXIS_YAW | 0x101 | 方位轴 (水平发射方向) |
| 1 | GIMBAL_AXIS_PITCH | 0x102 | 俯仰轴 (发射仰角) |
| 2 | GIMBAL_AXIS_CURVE | 0x103 | 抛物线轴 (高度) |
| 3 | SPEED_AXIS_M1 | 0x104 | 调速电机 1 |
| 4 | SPEED_AXIS_M2 | 0x105 | 调速电机 2 |

**CAN 过滤器配置** (在 CAN 初始化中添加):

```c
// 接收所有 ID，后续可按需过滤
sFilterConfig.FilterIdHigh   = 0x0000;
sFilterConfig.FilterIdLow    = 0x0000;
sFilterConfig.FilterMaskIdHigh = 0x0000;
sFilterConfig.FilterMaskIdLow  = 0x0000;
```

### 3.3 调速电机 (stepper_speed)

**独立于 can_stepper 的原因**:
- 调速电机使用 **RPM** 单位，而非步进电机的 **脉冲数**
- 调速电机通常是 **速度模式** (匀速运行)，而非位置模式
- 可以独立控制启停，便于实现复杂的发射时序

### 3.4 PWM 舵机 (pwm_servo)

**通道映射**:

| 通道 | 功能 | TIM3_CH | 初始角度 | 角度范围 |
|------|------|---------|---------|---------|
| Ch0 | 推球舵机 | CH1 | 0° | 0°~180° |
| Ch1 | 截球舵机 | CH2 | 150° | 0°~180° |
| Ch2 | 发射模式 | CH3 | 45° | 0°~180° |
| Ch3 | 预留 | CH4 | 90° | 0°~180° |

**PWM 计算**:
- APB1 Timer Clock = 42 MHz
- PSC = 83 → 计数频率 = 42MHz/84 = 500kHz
- ARR = 1999 → PWM 频率 = 500kHz/2000 = 250Hz
- CCR 范围: 500μs/2μs=25 ~ 2500μs/2μs=125
- 角度公式: `CCR = 25 + angle * 100 / 180`

### 3.5 UART 摄像头接收 (uart_cam)

**数据流**:

```
摄像头 → UART5_RX → DMA (环形缓冲区) → 空闲中断检测帧结束
                                                    ↓
                                              Task_Camera 读取
                                                    ↓
                                              帧边界检测
                                                    ↓
                                              g_cam_queue
                                                    ↓
                                               Task_Parser
```

**帧协议** (可根据实际摄像头调整):

```
0xFF 0xFE  [Type]  [Len_L]  [Len_H]  [Data...]  [Checksum]  0xFF 0xFF
  2B      1B       1B       1B       N B          1B         2B
```

### 3.6 任务调度

```
优先级高
  ↑
  │
Task_Camera ──────→ g_cam_queue ──────→ Task_Parser ──────→ g_cmd_queue
(UART接收)                                    │                   │
                                              │                   ↓
                                              │           ┌───────┴───────┐
                                              │           │               │
                                              │      Task_Servo      Task_Motor
                                              │     (PWM舵机)       (CAN电机)
                                              │                       │
                                              └───────────────────────┘
                                                            ↓
                                                     Task_Monitor
                                                    (每秒状态上报)
```

---

## 4. 硬件接线

### 4.1 CAN 总线

```
STM32F407VET6          CAN 收发器          三维云台         调速电机
    PB9 (TX) ────────→ CAN_TX ──────────→ CAN_H ──────────→ CAN_H
    PB8 (RX) ←──────── CAN_RX ←────────── CAN_L ←────────── CAN_L
                              └───────────── CAN_L ──────────→ CAN_L
```

推荐使用 **SN65HVD230** 或 **MCP2551** CAN 收发器模块。

### 4.2 PWM 舵机

```
STM32F407VET6
PC6 ──→ TIM3_CH1 ──→ 推球舵机 (橙线/信号线)
PC7 ──→ TIM3_CH2 ──→ 截球舵机
PC8 ──→ TIM3_CH3 ──→ 发射模式舵机
PC9 ──→ TIM3_CH4 ──→ 预留舵机
GND ────────────────→ 所有舵机 GND
5V ─────────────────→ 所有舵机 VCC (注意电流!)
```

**注意**: 多个舵机同时运行时，确保 5V 电源能够提供足够电流 (建议 3A 以上)。

### 4.3 UART5 摄像头

```
STM32F407VET6          摄像头模块
PD2 (UART5_RX) ←────── TX
PC12 (UART5_TX) ─────→ RX (如果需要回传)
GND ←────────────────→ GND
3.3V/5V ←────────────→ VCC (根据摄像头模块)
```

---

## 5. 编译与烧录

### 5.1 编译

```bash
# 使用 Keil MDK 打开
# motor_enable.uvprojx

# 或使用命令行 (需要安装 ARM GCC)
# arm-none-eabi-gcc ...
```

### 5.2 常见编译错误

| 错误 | 原因 | 解决方案 |
|------|------|---------|
| `undefined reference to Task_Camera` | 任务函数未定义 | 检查 `app_tasks.c` 是否加入项目 |
| `redefinition of g_task_stepper_handle` | CubeMX 生成了 defaultTask | 在 CubeMX 中删除所有任务配置 |
| `undefined reference to HAL_CAN_AddTxMessage` | HAL 库未链接 | 确保 `stm32f4xx_hal_can.c` 在项目中 |
| `CAN1_RX0_IRQHandler' redefined` | 中断函数重复定义 | 检查 `main.c` 和 `stm32f4xx_it.c` |

### 5.3 烧录

1. 使用 ST-Link 或 J-Link 连接开发板
2. 在 Keil 中选择对应的调试器
3. 点击 Download 按钮烧录
4. 或使用 ST-LINK Utility / STM32CubeProgrammer

---

## 6. 调试方法

### 6.1 串口调试

系统状态每秒通过 UART5 上报:

```
[TTR STATUS] t=5 s |
Servo: P=90 G=150 M=45 S=90 |
Gimbal: Y=0 P=0 C=0 |
Speed: M1=0 M2=0 |
Fire=0 |
UART: rx=0 fr=0 ov=0 |
CAN: tx=0 rx=0
```

### 6.2 CAN 总线调试

使用 USB-CAN 分析仪观察:
- 发送: 验证 CAN 帧格式是否正确
- 接收: 验证电机反馈是否正确解析

### 6.3 断点调试

推荐在以下位置设置断点:
- `Task_Parser`: 验证命令解析
- `Task_Motor`: 验证命令分发
- `CanStepper_MoveAbsolute`: 验证 CAN 发送

---

## 7. 常见问题

### Q1: 舵机不工作
1. 检查 TIM3 时钟是否使能
2. 检查 PWM 引脚是否正确配置
3. 检查舵机电源是否正常 (5V)
4. 检查舵机信号线与 GND 之间的波形

### Q2: CAN 通信失败
1. 检查 CAN 收发器是否正确连接
2. 检查 CAN 总线终端电阻 (120Ω)
3. 验证波特率是否匹配 (1 Mbps)
4. 检查 CAN 过滤器配置

### Q3: UART 接收不到数据
1. 检查 TX/RX 是否接反
2. 检查波特率是否匹配
3. 检查 DMA 是否正确启动
4. 检查空闲中断是否使能

### Q4: FreeRTOS 任务不运行
1. 检查堆大小是否足够 (configTOTAL_HEAP_SIZE)
2. 检查任务优先级是否合理
3. 检查队列创建是否成功
4. 使用 `osKernelGetState()` 确认内核已启动

### Q5: CubeMX 重新生成代码后编译失败
1. 检查 USER CODE 区域是否被覆盖
2. 删除 CubeMX 自动生成的冲突代码
3. 确认所有自定义外设的 `.h/.c` 文件已加入 Keil 项目

---

## 附录: 命令快速参考

### 舵机控制
```c
// 直接设置角度
PwmServo_SetAngle(&g_servo_dev, SERVO_CHANNEL_PUSH, 90);

// 平滑移动
PwmServo_SetAngleSmooth(&g_servo_dev, SERVO_CHANNEL_GATE, 30);
```

### 云台控制
```c
// 绝对移动
CanStepper_MoveAbsolute(&g_can_stepper, GIMBAL_AXIS_YAW, 5000);
// 相对移动
CanStepper_MoveRelative(&g_can_stepper, GIMBAL_AXIS_PITCH, 1000);
// 设置速度
CanStepper_SetSpeed(&g_can_stepper, GIMBAL_AXIS_CURVE, 8000);
// 回零
CanStepper_Home(&g_can_stepper, GIMBAL_AXIS_YAW);
```

### 调速电机
```c
// 设置转速
SpeedMotor_SetRPM(&g_speed_motor, SPEED_AXIS_M1, 3000);
// 启动
SpeedMotor_StartMotor(&g_speed_motor, SPEED_AXIS_M1);
// 停止
SpeedMotor_StopMotor(&g_speed_motor, SPEED_AXIS_M1);
```

### 组合发射
```c
// 单发射击
App_LaunchSingle(5000, 2000, 1000, 3000);

// 连发射击
App_LaunchBurst(5000, 2000, 1000, 3000, 2500, 10);

// 紧急停止
App_EmergencyStop();
```

---

*文档版本: v1.0*
*最后更新: 2026-04-24*

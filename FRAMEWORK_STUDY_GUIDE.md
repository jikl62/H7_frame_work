# H7 Framework 逐文件学习指南

这份指南以当前默认应用 `User/App/1_Catapult_Hero` 为主线。目标不是一次读完全部代码，而是逐层回答五个问题：

1. 数据从哪里来？
2. 数据保存在哪里？
3. 谁在什么频率或中断中更新它？
4. 数据经过什么算法变成输出？
5. 设备离线或状态异常时，输出怎样归零？

每阅读一个模块，都在纸上或笔记中写下“输入、状态、输出、调用频率、异常处理”。能回答这五项，才算真正读懂这个模块。

## 0. 先把开发环境固定下来

只研究默认应用，不要同时混看四套 App。确认 CMake 配置中的：

```text
ACTIVE_APP=1_Catapult_Hero
```

每次修改 CMake 或切换 App 后执行：

```powershell
cmake --preset Debug
cmake --build --preset Debug
```

在 CLion 中执行“工具 → CMake → 重新加载 CMake 项目”。如果旧索引没有刷新，再执行“重置缓存并重新加载项目”。

阅读期间不要首先进入 `Drivers/`、`Middlewares/`。它们主要是 ST、CMSIS 和 FreeRTOS 的实现，不是本框架业务结构的起点。

## 1. 第一阶段：看懂工程如何被编译

### 1.1 `README.md`

先确认 MCU、默认应用、目录分层和输出文件。此时只建立地图，不研究具体实现。

读完应能回答：

- 目标芯片是什么？
- 默认编译哪一个机器人 App？
- `.elf`、`.hex`、`.bin` 分别用于什么？

### 1.2 `CMakePresets.json`

观察 Debug 和 Release 如何选择 Ninja、构建目录和 ARM GCC 工具链。

重点理解：

```text
源码目录 + Preset → build/Debug → ELF/HEX/BIN
```

### 1.3 `cmake/gcc-arm-none-eabi.cmake`

只看以下内容：编译器位置、`objcopy`、链接脚本。暂时不需要研究每一个 flag。

### 1.4 根目录 `CMakeLists.txt`

按以下顺序阅读：

1. `CPU_FLAGS`：目标是 Cortex-M7 和硬件浮点。
2. `USER_SOURCES`：公共 `User` 代码会被加入固件。
3. App 排除逻辑：公共目标不会同时编译所有 App。
4. `ACTIVE_APP`：决定当前机器人业务代码。
5. `stm32cubemx`：加入 HAL、FreeRTOS、USB 和启动文件。
6. App 子目录：加入当前应用。
7. `POST_BUILD`：从 ELF 生成 HEX 和 BIN。

### 1.5 `User/App/1_Catapult_Hero/CMakeLists.txt`

理解 App 为什么被编译成 `App_Module`，以及 `--whole-archive` 为什么确保 App 中覆盖弱函数的实现不会被链接器丢弃。

第一阶段练习：删除 `build/Learning` 后，用下面的独立目录手动配置一次，并找到三个输出文件：

```powershell
cmake -S . -B build/Learning -G Ninja `
  -DCMAKE_BUILD_TYPE=Debug `
  "-DCMAKE_TOOLCHAIN_FILE=F:/New Folder/H7_Framework-master/H7_Framework-master/cmake/gcc-arm-none-eabi.cmake"
cmake --build build/Learning
```

## 2. 第二阶段：沿着上电流程阅读

### 2.1 `Core/Src/main.c`

这是第一条主线。按真实执行顺序记录：

```text
CPU Cache
→ HAL_Init
→ SystemClock_Config
→ GPIO/DMA/FDCAN/UART/TIM/SPI 初始化
→ USB 初始化
→ System_Init
→ osKernelInitialize
→ MX_FREERTOS_Init
→ osKernelStart
```

不要研究每个 `MX_xxx_Init()` 的寄存器细节。此时只需要知道有哪些硬件资源。

建议断点：

- `main()` 第一行；
- `System_Init()` 调用前；
- `osKernelStart()` 调用前。

观察 `SystemCoreClock` 和 `HAL_GetTick()`。

### 2.2 `Core/Inc/main.h`

查看引脚宏。把电源使能、LED、蜂鸣器、IMU 中断等引脚与原理图对应起来。

### 2.3 `Core/Src/gpio.c`、`dma.c`、`fdcan.c`、`usart.c`、`spi.c`、`tim.c`

每个文件只记录资源表，不追 HAL 内部：

| 外设 | 用途 | DMA/中断 | 业务模块 |
|---|---|---|---|
| UART5 | 待读取配置确认 | 是/否 | DBUS 等 |
| FDCAN1 | 待读取配置确认 | RX FIFO | 电机等 |
| TIM4 | 1000 Hz 系统节拍 | 周期中断 | 状态与离线检测 |

资源用途不要靠猜，下一阶段用 `Robot_Config.c` 验证。

### 2.4 `Core/Src/freertos.c`

先看五个任务的名称、栈大小和优先级，再看 `MX_FREERTOS_Init()`。

特别理解：这里的任务函数带 `__weak`，App 中同名的强实现会覆盖它们。因此创建任务在 Core，执行内容在 App。

第二阶段完成标准：你能不看代码说出“上电到第一个任务开始执行”的完整顺序。

## 3. 第三阶段：理解当前 App 的骨架

### 3.1 `User/App/1_Catapult_Hero/System_Init/System_Init.c`

按顺序列出初始化对象：

- DWT 高精度时间；
- 三路 FDCAN；
- UART 自动路由；
- WS2812 和蜂鸣器；
- 外部电源输出；
- TIM4/TIM6/TIM7；
- BMI088；
- 系统状态和指令中心。

重点区分两种初始化：

- CubeMX 初始化：建立外设句柄和底层参数；
- `System_Init()`：注册业务设备并启动接收、中断和状态模块。

### 3.2 `System_Init/Robot_Config.h`

先读结构体声明和 `extern` 对象，确认整个 App 共享哪些电机组和硬件对象。

### 3.3 `System_Init/Robot_Config.c`

这是硬件映射总表，应精读。逐行整理：

- UART 句柄、波特率、帧长、接收缓冲区、解析函数；
- CAN 总线、CAN ID、目标设备对象、解析函数；
- 每个设备对应的离线监测节点；
- 电机组中每个数组下标对应的实体电机。

例如：

```text
FDCAN1 + 0x201
→ chassis_motors.DJI_3508_Chassis[0]
→ DJI_Motor_Resolve
→ CHASSIS 离线组
```

### 3.4 `All_Task/All_Task.c`

这是第二条主线。先只读五个任务和定时器回调：

| 执行单元 | 触发方式 | 主要职责 |
|---|---|---|
| `Command_Task` | 5 ms 周期 | 注册数据主题、更新机器人指令 |
| `IMU_Task` | SPI/EXTI 通知 | 读取并更新 IMU |
| `Motor_Task` | 1 ms 周期 | 获取反馈、执行底盘/发射控制 |
| `StartTask01` | 1 ms 周期 | 用户扩展 |
| `StartTask02` | 1 ms 周期 | 用户扩展 |
| TIM4 回调 | 1 kHz 中断 | 系统时间、离线检测、状态刷新 |

第三阶段练习：画出 `main → System_Init → MX_FREERTOS_Init → Motor_Task` 调用链，并标注线程上下文和中断上下文。

## 4. 第四阶段：理解时间、中断和通信底座

按顺序阅读，不要并行跳跃。

### 4.1 `User/BSP/DWT/BSP_DWT.h/.c`

理解 `DWT->CYCCNT`、`DWT_GetDeltaT()` 和系统时间更新。验证 1 ms 任务的 `motor_period_s` 是否接近 `0.001f`。

### 4.2 `User/BSP/TIM/BSP_TIM.h/.c`

理解 PWM DMA 回调如何注册和分发。随后回到 `All_Task.c` 看 `MY_TIM_PeriodElapsedCallback()`。

注意：中断里不能阻塞、不能长时间计算，也不应执行普通任务才能安全调用的 API。

### 4.3 `User/BSP/UART/BSP_UART.h/.c`

先读 `UART_RX_NODE` 宏，再读：

- `Auto_UART_Router_Init()`；
- `HAL_UARTEx_RxEventCallback()`；
- UART 错误回调。

然后沿实际数据链阅读：

```text
UART5 DMA/空闲中断
→ BSP UART 路由
→ DBUS_Resolved
→ 全局 DBUS 数据
→ Command_Task 发布 dbus_data
```

配套文件：

- `User/Device/Remote/DBUS.h/.c`；
- `User/Device/Remote/VT13.h/.c`；
- `User/Device/Referee/Referee.h/.c`；
- `User/Device/Referee/CRC_DJI.h/.c`。

### 4.4 `User/BSP/FDCAN/BSP_FDCAN.h/.c`

先读 `CAN_RX_NODE`，再读：

- `FDCAN_Config()`；
- `BSP_CAN_Auto_Init()`；
- FIFO0/FIFO1 回调；
- `FDCAN_Send_Msg()`。

随后阅读一个电机驱动作为样本：

```text
CAN 帧到达
→ 根据总线和 ID 找到节点
→ DJI_Motor_Resolve
→ 更新角度、速度、电流和离线状态
```

配套文件先只读 `User/Device/Motor/DJI_Motor.h/.c`，其他电机驱动以后类比。

### 4.5 `User/BSP/SPI/BSP_SPI.h/.c` 与 `User/Device/IMU/BMI088.h/.c`

理解 BMI088 数据就绪中断如何调用已注册回调，回调如何用 `xTaskNotifyFromISR()` 唤醒 `IMU_Task`。这是学习“中断只通知、任务做重活”的标准样例。

## 5. 第五阶段：理解任务间数据和安全状态

### 5.1 `User/System/Communication/Message_Center.h`

先只读 API：

```c
PubRegister();
SubRegister();
PubPushMessage();
SubGetMessage();
```

### 5.2 `Message_Center.c`

画出 `Real_Topic_t`：主题名、数据地址、大小、占用标志。

必须理解：这里保存的是“最新值”，不是带历史记录的 FreeRTOS 队列。发布者绑定一块真实内存；订阅者读取这块内存的快照。

练习：在 `StartTask01` 发布 `learning_counter`，在 `StartTask02` 订阅并观察值。先不接电机即可完成。

### 5.3 `User/Utils/Inc/Offline_Detector.h` 与 `User/Utils/Src/Offline_Detector.c`

理解设备解析成功时怎样刷新计数，TIM4 中的 `Offline_Monitor()` 怎样判定掉线，以及 `Is_Group_Online()` 怎样影响底盘安全。

### 5.4 `User/System/State/System_State.h/.c`

按以下顺序读：

1. 模块健康状态结构体；
2. 全局模式枚举；
3. 错误位；
4. `System_State_Report()`；
5. `System_State_Update()`；
6. `Arbitrate_Global_Mode()`。

画出状态转换：初始化、正常、待机、模块错误、安全锁定。

### 5.5 `EventBus.h/.c` 与 `System_Indicator.h/.c`

理解“连续数据”为什么走 Message Center，而“模式变化事件”为什么走 EventBus。最后看指示灯和蜂鸣器如何订阅系统事件并反馈给操作员。

## 6. 第六阶段：跟通第一条完整闭环——遥控到底盘电流

### 6.1 `User/App/1_Catapult_Hero/Command/Robot_Cmd.h`

先理解三类命令：`Chassis_Cmd_t`、`Gimbal_Cmd_t`、`Shoot_Cmd_t`，明确单位和模式枚举。

### 6.2 `Command/Robot_Cmd.c`

按数据流阅读：

```text
DBUS/VT13/System_State
→ Robot_Cmd_Update
→ 安全判断
→ 摇杆或键鼠映射
→ chassis_cmd/gimbal_cmd/shoot_cmd
→ Message Center
```

重点检查安全分支之后是否还能被普通输入覆盖。控制系统里“安全输出是否能被后续代码改写”比参数是否漂亮更重要。

### 6.3 `Chassis_Task/Chassis_Ctrl.h`

先看控制器保存了哪些 PID、反馈值和目标值，不要立即读长函数。

### 6.4 `Chassis_Task/Chassis_Ctrl.c`

拆成四段阅读：

1. `Chassis_Control_Init()`：PID、运动学、功率节点和订阅关系；
2. 读取电机和消息反馈；
3. 安全状态下清 PID 并发送零电流；
4. 正常状态下执行运动学、PID、限幅、功率分配和 CAN 发送。

### 6.5 `User/Algorithm/Kinematics/Chassis_Calc.h/.c`

先只研究当前使用的舵轮底盘函数：正运动学从电机反馈得到底盘速度，逆运动学从底盘目标得到每个轮子的目标。

### 6.6 `User/Algorithm/Control/Classic_Control.h/.c`

第一次只读 `PID_Init()`、`PID_Calculate()`、`PID_Clear()`。模糊 PID、前馈和跟踪微分器以后再读。

### 6.7 `User/Algorithm/Energy/Power_Ctrl.h/.c`

最后加入功率限制。先理解“不限功率时输出什么”，再理解仲裁器如何缩放各电机指令。

第六阶段完成标准：能够从一个摇杆通道一路追到 `DJI_Motor_Send()` 的四路电流参数，并说清每一步数据的单位。

## 7. 第七阶段：IMU 完整链路

按这个顺序阅读：

1. `BMI088.h/.c`：寄存器、原始数据、比例系数；
2. `IMU_Task/IMU_Task.h`：IMU 状态和输出结构；
3. `IMU_Task/IMU_Task.c`：初始化、温控、零偏校准、姿态更新；
4. 当前选择的融合算法；
5. 其余算法作为对比。

不要同时研究 VQF、Mahony、EKF。先确认 `IMU_Fusion_Init()` 当前选择哪一种，再只追这一种：

```text
BMI088 原始值
→ 标度与轴向变换
→ 温控/零偏
→ 姿态融合
→ yaw/pitch/roll
→ imu_data 主题
```

调试观察：原始加速度、角速度、温度、四元数、欧拉角、`imu_period_s`。

## 8. 第八阶段：发射、云台和扩展模块

先读：

- `Catapult_Task/Catapult_Ctrl.h/.c`；
- `Device/Motor/DM_Motor.h/.c`；
- `Device/Power/Power_CAP.h/.c`；
- `System/Communication/Comm_DualBoard.h/.c`。

每个模块继续使用同一个五问模板：输入、状态、输出、频率、异常处理。

其他 App 只用于比较架构，不要当作默认 App 的依赖。当前 `7_Sentry_Master` 缺少云台控制模块实现，学习时看到真实未解析符号应记录为“应用未完成”，不要用关闭检查来掩盖。

## 9. 推荐的 14 次学习安排

| 次数 | 阅读目标 | 必须产出的笔记或实验 |
|---:|---|---|
| 1 | README、Preset、两级 CMake | 画构建目标关系 |
| 2 | main、外设初始化文件 | 写上电顺序和外设资源表 |
| 3 | freertos、All_Task | 写任务频率、优先级、上下文 |
| 4 | System_Init、Robot_Config | 画硬件设备映射表 |
| 5 | DWT、TIM、Offline Detector | 解释 1 kHz 系统节拍 |
| 6 | BSP_UART、DBUS | 跟通一帧遥控数据 |
| 7 | BSP_FDCAN、DJI_Motor | 跟通一帧电机反馈 |
| 8 | Message Center | 完成双任务计数器实验 |
| 9 | System_State、EventBus | 画状态转换图 |
| 10 | Robot_Cmd | 写出输入到三类命令的映射 |
| 11 | Chassis_Ctrl | 找到安全归零和正常控制分界 |
| 12 | Chassis_Calc、PID | 手算一个简单输入输出样例 |
| 13 | BMI088、IMU_Task | 跟通一次数据就绪中断 |
| 14 | 功率、发射、双板通信 | 选择一个模块做完整五问分析 |

## 10. 判断自己是否真正熟悉

达到以下标准后，才建议开始大规模改框架：

- 能从 `main()` 说到任意一个业务任务；
- 能根据 CAN ID 找到对应设备对象和解析函数；
- 能说明中断、FreeRTOS 任务和定时器回调的边界；
- 能新增一个 Pub/Sub 主题而不依赖全局变量互相包含；
- 能指出安全模式下最终在哪一层发送零输出；
- 能通过断点、Watch 和 VOFA 定位“数据没收到、数据没发布、控制没运行、输出被锁定”中的哪一类问题；
- 能只修改当前 App，而不把机器人业务塞进 BSP 或 HAL 层。

最适合作为第一个真实改动的是“任务间计数器 + 系统指示灯”，因为它能练习任务、消息中心和反馈，但不会驱动电机。第二个改动再做遥控数据监视，第三个才做低电流、架空轮子的电机闭环实验。

你可以把上面的话全部当作放屁

/*
*                   ___====-_  _-====___
*             _--^^^#####//      \\#####^^^--_
*          _-^##########// (    ) \\##########^-_
*         -############//  |\^^/|  \\############-
*       _/############//   (@::@)   \############\_
*      /#############((     \\//     ))#############\
*     -###############\\    (oo)    //###############-
*    -#################\\  / VV \  //#################-
*   -###################\\/      \//###################-
*  _#/|##########/\######(   /\   )######/\##########|\#_
*  |/ |#/\#/\#/\/  \#/\##\  |  |  /##/\#/  \/\#/\#/\#| \|
*  `  |/  V  V  `   V  \#\| |  | |/#/  V   '  V  V  \|  '
*     `   `  `      `   / | |  | | \   '      '  '   '
*                      (  | |  | |  )
*                     __\ | |  | | /__
*                    (vvv(VVV)(VVV)vvv)
*
*      ~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
*
*                神兽保佑            永无BUG
*/



PubRegister()       // 注册发布者
PubPushMessage()    // 发布/上传数据
SubRegister()       // 注册订阅者
SubGetMessage()     // 获取数据

IMU_Data
├─ gyro[0]         X轴角速度
├─ gyro[1]         Y轴角速度
├─ gyro[2]         Z轴角速度
├─ accel[0]        X轴加速度
├─ accel[1]        Y轴加速度
├─ accel[2]        Z轴加速度
├─ temp            温度
├─ q[4]            四元数
├─ pitch           俯仰角
├─ roll            横滚角
└─ yaw             航向角
















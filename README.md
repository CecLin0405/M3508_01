# M3508_01

基于 STM32G474VETx 的四轮全向底盘与云台 Yaw 轴控制工程，使用 STM32 HAL、Keil MDK 和 CMSIS-DSP 开发。

## 本次提交说明

> 重构工程目录与 Keil 工程配置：将原先分散在 `Core/Inc`、`MDK-ARM` 下的用户代码统一迁移到 `User/Hardware`、`User/Task` 和 `User`，同步更新工程分组、源文件路径、包含路径、RTE 组件和调试配置，并补充本 README。本次整理以文件归位和构建配置调整为主，未重写底盘、云台的控制算法。

### 工程结构：驱动、任务与兼容层归位

- `User/Hardware`：集中放置外设驱动与基础算法，包括 `M3508.c/.h`、`Motor_DAMIAO_Driver.c/.h`、`bmi088.c/.h`、`fs_i6x.c/.h`、`mahony.c/.h` 和 `pid.c/.h`。
- `User/Task`：集中放置控制任务，包括底盘解算 `chassis.c/.h` 和云台角度处理 `gimbal.c/.h`。
- `User/arm_atan2_f32.c` 与 `Core/Inc/arm_atan2_f32.h`：旧版 CMSIS-DSP 1.6.0 没有 `arm_atan2_f32()`，这里保留兼容实现并加入工程编译；若日后升级到 CMSIS-DSP 1.10.0 及以上，可移除。
- `Core/` 和 `Drivers/`：保留 CubeMX 生成的初始化代码、中断入口以及 STM32G4 HAL/CMSIS 驱动；应用层中断回调和调度仍在 `Core/Src/main.c`，外设驱动与控制任务模块已移出。

### Keil 工程与 CMSIS-DSP

- `MDK-ARM/M3508_01.uvprojx` 中新增 `Task`、`Hardware` 分组并更新全部源文件路径，头文件搜索路径增加 `../User/Task`、`../User/Hardware`。
- 使用仓库自带的 **CMSIS-DSP 1.6.0**（`Drivers/CMSIS/DSP`）：恢复预编译库 `Drivers/CMSIS/DSP/Lib/ARM/arm_cortexM4lf_math.lib` 与 `../Drivers/CMSIS/DSP/Include` 包含路径；RTE 只保留 CMSIS 的 CORE 组件，不再依赖本机未安装的 `ARM.CMSIS-DSP 1.17.0` Pack。
- `mahony.c` 包含 `arm_math.h` 与本地 `arm_atan2_f32.h`，由兼容实现提供 `arm_atan2_f32()`；`Core/Inc/main.h` 直接包含 `arm_math.h`。
- 更新 `M3508_01.ioc`、`.mxproject`、STM32G4xx DFP 调试配置、µVision 界面/选项文件和 `.vscode` 配置，清理旧的 `EventRecorderStub.scvd`、旧用户界面配置和旧 `.vscode/settings.json`，并同步 `M3508_01.hex`。

## 硬件资源


| 模块          | 接口                       | 引脚 / 参数                                                  | 用途                     |
| ------------- | -------------------------- | ------------------------------------------------------------ | ------------------------ |
| 主控          | —                         | STM32G474VETx，Cortex-M4，170 MHz，512 KB Flash / 128 KB RAM | 系统控制                 |
| M3508 × 4    | FDCAN3，Classic CAN 1 Mbps | PB3 RX、PB4 TX；控制帧`0x200`，电机 ID 1～4                  | 四轮底盘驱动             |
| 达妙关节电机  | FDCAN2，Classic CAN 1 Mbps | PB5 RX、PB6 TX；Master ID`0x06`，反馈 ID `0x106`             | 云台 Yaw 驱动            |
| BMI088        | SPI4 + EXTI                | SCK PE2、MISO PE5、MOSI PE6；CS PE3/PE4；INT PC13/PC14       | 六轴 IMU 姿态反馈        |
| BMI088 加热   | GPIO                       | PF9                                                          | 温度闭环加热，目标 40 ℃ |
| FS-i6X 接收机 | UART4 + DMA1 Channel1      | PC10 TX、PC11 RX；115200，8N1；DMA + IDLE 断帧               | iBUS 遥控输入            |
| 系统节拍      | TIM6、TIM7                 | 内部时钟，1 ms 周期中断                                      | 底盘与云台控制节拍       |

### 主要参数

- 底盘：轮径 `0.166 m`，轮半径 `0.083 m`，减速比 `15.7647`，底盘旋转半径 `0.196 m`；速度限幅 `|Vx| ≤ 1.2 m/s`、`|Vy| ≤ 1.2 m/s`、`|Wz| ≤ 6 rad/s`。
- M3508：编码器一圈 8192 计数，目标电流原始值范围 `±16384`，对应 `±20 A`；速度环 PID 参数在 `Core/Src/main.c` 的 `Init_All_PID()` 中初始化。
- 云台：Yaw 最大角速度参考 `3 rad/s`，关节速度环目标限幅 `±8 rad/s`，达妙 MIT 力矩原始值限幅 `±16384`。

## 控制流程

### TIM6：底盘 1 ms 控制

1. `HAL_TIM_PeriodElapsedCallback()` 中读取遥控器 `ch5` 拨杆并通过 `Chassis_UpdateMode()` 消抖切换模式：下档为失能，中档为使能/跟随，上档为小陀螺；失能档立刻生效，其余档位需连续稳定 10 ms。
2. 左摇杆 `ch3`、`ch4` 经死区解码为目标 `Vx`、`Vy`，右摇杆水平 `ch1` 经死区解码为目标 Yaw 角速度积分量。
3. `Chassis_ConvertVelocity()` 根据云台关节相对底盘的偏角 `joint_now - joint_front` 将摇杆速度从云台坐标系旋转到底盘坐标系。
4. 使能模式下用 `KP_FOLLOW * Angle_Wrap(err_yaw) - KD_FOLLOW * gyro_z` 生成跟随角速度；小陀螺模式下使用固定 `CHASSIS_SPIN_WZ = 6 rad/s`。
5. `Chassis_SetVelocity()` 对 `Vx/Vy/Wz` 限幅后完成四轮逆运动学，将各轮目标转速交给速度环；PID 输出经 `M3508_Voltage_SendAll()` 打包为 8 字节经典 CAN 帧发送。
6. 失能或模式切换时清除四个速度环的目标、反馈历史、积分和输出，避免恢复使能时产生冲击；失能状态仍周期发送零电流帧，避免电调保持上一帧电流。M3508 反馈在 `FDCAN3` RX FIFO0 中断中按 `Identifier - 0x200` 匹配电机并解包。

### TIM7：云台与姿态 1 ms 控制

1. `Mahony_exe()` 先利用 BMI088 陀螺仪完成开机零漂统计；校准期间置 `gimbal_flag`，云台输出清零。校准完成后对陀螺仪和加速度计做滤波，调用 `Mahony_arm_math_cal()` 进行四元数姿态更新，再由 `Mahony_to_euler()` 用 `arm_atan2_f32()` 解算 Roll、Pitch、Yaw。
2. Mahony Yaw 以角度输出并会在 `±180°` 折返，云台任务将其换算为弧度并连续化得到 `base_yaw`，再与关节相对角合成云台世界 Yaw `world_yaw`。
3. 右摇杆水平通道 `ch1` 控制 Yaw 目标角速度，决策层积分得到世界坐标系下的 `Robo.Yaw_Target`（仅决策层写入）；首次姿态就绪或底盘模式切换时，决策层锁存当前云台世界 Yaw，防止目标跳变。云台任务只读取目标并计算 `err_yaw = Yaw_Target - base_yaw`。
4. 云台采用位置环 `PID_Calc_Out()` 串速度环 `PID_Calc_In()`：位置环输出限幅为关节速度目标，速度环输出限幅后作为前馈力矩；达妙电机内部位置/速度环的 `kp`、`kd` 置零，仅接收 MIT 力矩指令。
5. `Motor_Timer_1ms()` 维护失能、等待使能、使能确认、正常、错误恢复状态机；50 ms 无反馈判掉线，使能超时或反馈异常时自动清错、失能并重新握手。底盘失能时同步撤销达妙使能并清空 PID 积分。

### 遥控、通信与保护

- FS-i6X iBUS 帧长 32 字节，帧头 `0x20 0x40`，校验为 `0xFFFF - sum(byte0..29)`；`FS_i6x_ParseFrame()` 在接收长度内查找帧头并校验，失败帧丢弃。
- 遥控通道默认值和中位均为 1500；超过 `IBUS_TIMEOUT_MS = 100 ms` 未收到有效帧时，摇杆解码返回 0、模式开关返回下档，底盘自动进入失能。
- 串口错误回调清除 ORE 标志并重挂 DMA + IDLE 接收，接收完成或空闲断帧后重新启动接收。
- BMI088 加速度计量程设为 `±6 g`，陀螺仪量程设为 `±2000 °/s`；加速度计和陀螺仪就绪中断分别触发 SPI 读取，SPI 忙时保留上一帧有效数据。主循环根据 `temp_cnt` 节拍读取温度并控制 PF9 加热。

## 工程目录

```text
M3508_01/
├─ Core/
│  ├─ Inc/                  CubeMX 生成的外设与中断头文件、main.h、arm_atan2_f32.h
│  └─ Src/                  main.c 及外设初始化；应用中断回调位于 main.c
├─ Drivers/                 STM32G4 HAL、CMSIS 设备支持文件
├─ MDK-ARM/
│  ├─ M3508_01.uvprojx      Keil 工程与 RTE 组件配置
│  ├─ M3508_01/             构建产物，含 M3508_01.hex
│  └─ startup_stm32g474xx.s 启动文件
├─ User/
│  ├─ Hardware/             M3508、达妙、BMI088、FS-i6X、Mahony、PID
│  ├─ Task/                 chassis、gimbal
│  └─ arm_atan2_f32.c       旧版 DSP 的 atan2 兼容实现（参与编译）
├─ M3508_01.ioc             STM32CubeMX 工程
└─ README.md
```

## 编译与烧录

1. 安装 Keil MDK 5 与 Arm Compiler 6.24，并在 Pack Installer 中安装 `Keil.STM32G4xx_DFP`（当前工程记录为 2.0.0）和 `ARM.CMSIS`（当前环境为 6.2.0）。DSP 库随仓库自带，无需安装 `ARM.CMSIS-DSP` Pack。
2. 用 µVision 打开 `MDK-ARM/M3508_01.uvprojx`，目标选择 `M3508_01`，执行 **Rebuild**。工程直接链接 `Drivers/CMSIS/DSP/Lib/ARM/arm_cortexM4lf_math.lib`，并编译 `User/arm_atan2_f32.c` 补足旧库缺失的 `arm_atan2_f32()`。
3. 构建输出为 `MDK-ARM/M3508_01/M3508_01.hex`。使用 SWD 调试器下载并复位；也可以使用工程生成的 `.axf` 调试固件。
4. 修改电机 ID、CAN 波特率、引脚或采样周期后，需要同步检查 `Core/Src/fdcan.c`、`Core/Src/tim.c`、`User/Hardware/Motor_DAMIAO_Driver.h` 与 `User/Task/*.h` 中的配置。

### 使用注意

- 工程使用仓库自带的 CMSIS-DSP 1.6.0 预编译库，`User/arm_atan2_f32.c` 与 `Core/Inc/arm_atan2_f32.h` 是必需的兼容实现，不要移出工程；若将来升级到 CMSIS-DSP 1.10.0 及以上，再移除它们并直接使用 `arm_math.h` 中的 `arm_atan2_f32()`。
- 首次上车或修改 PID、机械零位 `JOINT_FRONT`、IMU 安装方向 `IMU_YAW_SIGN` 后，应架空底盘、低速验证方向与反馈，再逐步提高目标速度和电流限幅。
- PID 参数、零位、通道映射和电流限幅都是实车相关配置；仓库中的参数不是对所有机械结构通用的保证值。
- 工程使用 Keil AC6（ArmClang）时，FreeRTOS 端口必须是 `Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F`，且 `configENABLE_FPU` 必须为 1。旧 `RVDS/ARM_CM4F` 端口使用 armasm 语法，AC6 无法编译；也不要换成 `ARM_CM3` 端口：本工程按 Cortex-M4F 硬浮点编译，缺少 FPU 上下文保存会在调度器启动/任务切换时异常（HardFault 或浮点状态被破坏），典型现象就是烧录后电机无动作、调试时看不到遥控杆量更新。

## yang3322 分支提交记录

按时间顺序排列。


| 时间             | 提交消息         |
| ---------------- | ---------------- |
| 2026-12-21 20:27 | init             |
| 2026-12-21 21:11 | 修改工程文件架构 |
| 2026-12-21 21:31 | 加入readme |
| 2026-12-21 21:48 | 删除arm_atan2_f32.c.h |

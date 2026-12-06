# STM32H743_BalanceRobot

STM32H743ZIT6 自平衡小车（被控端），并作为 LoRa 遥控链路的接收端。

## 硬件

| 部件 | 型号 |
|---|---|
| 主控 | STM32H743ZIT6 @ 480 MHz |
| 姿态传感器 | ICM20602（SPI） |
| 电机驱动 | MG513 双路（PWM） |
| 编码器 | MG513_Encoder（定时器正交解码） |
| 无线 | LLCC68 / A32C-S400A22S2a，433 MHz（SPI3） |

## 控制结构

平衡环跑在 **TIM6 的 1 ms 中断**里，分频出三个环：

```
位置环 50Hz ─→ 速度目标
速度环 50Hz ─→ 倾角修正
角度环 200Hz ─→ 左右轮 PWM
```

## 目录

```
USER/
  Balance.c/h        三环 PID 平衡控制 + 遥控输入
  MG513.c/h          电机驱动
  MG513_Encoder.c/h  编码器
  icm20602.c/h       姿态解算
  pid.c/h            PID
  app_data.h/.c      零依赖契约层
  app_llcc68.h/.c    LLCC68 驱动（按官方 sx126x_driver 移植）
  app_comms.h/.c     通讯状态机（131 ms 周期）
Core/                CubeMX 生成的启动/时钟/中断
Drivers/             HAL + CMSIS
MDK-ARM/             Keil 工程（只提交 .uvprojx）
```

## 遥控接口

摇杆 1 的 Y 轴控制前进后退，X 轴控制转向。限幅和安全机制在 `USER/Balance.h`：

```c
#define BAL_REMOTE_VMAX          0.50f   /* 前进后退速度上限 m/s */
#define BAL_REMOTE_TURN_MAX      700.0f  /* 转向差速上限 */
#define BAL_REMOTE_DEADZONE      8       /* 摇杆死区 */
#define BAL_REMOTE_TIMEOUT_MS    1000U   /* 断链多久后归零 */
#define BAL_REMOTE_INVERT_V      0       /* 方向反了改 1 */
#define BAL_REMOTE_INVERT_TURN   0
```

**断链保护**：超过 1 秒没收到新指令，速度目标和转向量自动归零，车停下保持平衡。

## 编译

用 Keil MDK（AC6）打开 `MDK-ARM/STM32H743_BalanceRobot.uvprojx`，F7 编译。

串口输出（115200）：

```
p=当前倾角 v=速度 tgt=倾角目标 vt=速度环目标 rv=遥控速度 rt=遥控转向 j1=x,y tx= rx=
```

## 相关仓库

- 遥控端：https://github.com/WDSJDJD/STM32H743_LCD_Remote
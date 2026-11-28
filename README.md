# 🦿 STM32 三自由度舵机机械爪（蓝牙无线控制）

**STM32 3-DOF Bluetooth Servo Gripper**

![MCU](https://img.shields.io/badge/MCU-STM32F103C8T6-blue)
![Servo](https://img.shields.io/badge/Servo-3--DOF-green)
![Link](https://img.shields.io/badge/Wireless-HC--05%20Bluetooth-orange)
![License](https://img.shields.io/badge/License-MIT-yellow)

在二自由度云台基础上增加第三路舵机（夹爪开合）的 STM32 蓝牙遥控机械爪。发送端用 MPU6050 姿态、三路电位器或按键控制，接收端驱动三路舵机平滑跟随，并支持红外/蜂鸣器外设。

```mermaid
flowchart LR
    A[发送端 STM32<br/>MPU6050 / 3×电位器 / 按键] -->|HC-05 115200| B[接收端 STM32]
    B --> C[舵机 A PA0]
    B --> D[舵机 B PA1]
    B --> E[夹爪 C PA7]
    B --> F[OLED 角度显示]
```

## 功能

- **三路舵机**：A/B 两轴云台 + C 轴夹爪，默认 90° 中位
- **三种控制模式**：MPU6050 姿态、三路电位器、外设（红外/蜂鸣器）
- **平滑跟随**：按角度差 3°/20° 分档，步长 1.5°–10°，0.5° 死区
- **OLED 显示**：A/B/C 三路实时角度、模式、红外与蜂鸣器状态
- **双端源码**：发送端、接收端独立 Keil 工程

## 硬件清单

| 器件 | 型号 | 数量 |
|---|---|---|
| 主控 | STM32F103C8T6 | 2 |
| 蓝牙 | HC-05（一主一从） | 2 |
| 舵机 | SG90 / MG90S | 3 |
| 姿态传感器 | MPU6050 | 1 |
| 电位器 | 10 kΩ | 3 |
| OLED | 0.96" SSD1306 | 2 |
| 按键 | 轻触开关 | 3 |
| 红外/蜂鸣器 | 红外发射管 + 有源蜂鸣器 | 各 1 |

## 接线表

### 发送端

| 模块 | 信号 | STM32 引脚 |
|---|---|---|
| MPU6050 | SCL / SDA | PB10 / PB11（I²C2） |
| OLED | SCL / SDA | PB8 / PB9 |
| 蓝牙 | TX / RX | PA10 / PA9 |
| 电位器 1/2/3 | 模拟输入 | PA0 / PA1 / PA6 |
| 按键 | KEY1–KEY3 | PA3 / PA4 / PA5 |

### 接收端

| 模块 | 信号 | STM32 引脚 |
|---|---|---|
| 蓝牙 | TX / RX | PA10 / PA9 |
| OLED | SCL / SDA | PB8 / PB9 |
| 舵机 A（水平） | PWM | PA0（TIM2_CH1） |
| 舵机 B（俯仰） | PWM | PA1（TIM2_CH2） |
| 夹爪 C | PWM | PA7（TIM3_CH2） |
| 状态灯 | LED1–LED5 | PA2–PA6 |
| 按键 | KEY1/KEY2 | PB6 / PB7 |

## 通信协议

| 帧 | 帧头 | 长度 | 内容 | 帧尾 |
|---|---|---|---|---|
| 模式切换 | `0xBB` | 4 | `0x00` 姿态 / `0x01` 外设 / `0x02` 电位器 | `0xEE` |
| 外设指令 | `0xCC` | 4 | `0x01` 红外开 / `0x02` 红外关 / `0x03` 蜂鸣器开 / `0x04` 蜂鸣器关 | `0x33` |
| 角度数据 | `0xAA` | 8 | A/B/C 三路角度（各 2 字节，单位 0.1°） | `0x55` |

## 编译与烧录

1. Keil MDK 5 打开 `firmware/gripper-tx/Project.uvprojx` 和 `firmware/gripper-rx/Project.uvprojx`。
2. 分别烧录到两块 STM32F103C8T6。
3. 两片 HC-05 配置为一主一从，波特率 **115200**。
4. 上电后按发送端按键切换模式，接收端 OLED 显示 A/B/C 角度。

## 目录结构

```
stm32-servo-gripper/
├── firmware/
│   ├── gripper-tx/    # 发送端：MPU6050 + 三电位器 + 按键
│   └── gripper-rx/    # 接收端：三舵机 + OLED + 外设
└── README.md
```

## 常见问题

- **夹爪不动作**：检查 PA7 是否接到第三路舵机信号，TIM3 时钟是否使能。
- **角度跳变**：电位器增加 `POT_LOWPASS_ALPHA` 滤波，或检查供电纹波。
- **蓝牙丢帧**：确认 115200 波特率、两片 HC-05 已配对、距离不要过远。
- **舵机抖动**：给舵机独立 5 V 供电并与主控共地。

## English Summary

A three-DOF STM32F103 servo platform with a gripper axis, wirelessly controlled over paired HC-05 Bluetooth modules. Supports MPU6050 motion control, three potentiometers, and IR/buzzer device control. Sender and receiver are separate Keil projects.

## 致谢

工程基于 **江协科技** 的 STM32 教学模板与前一版二自由度云台代码扩展，第三路舵机逻辑为新增。原工程中的作者标识保留未改动。

## License

MIT License，版权归 段睿（DR20061116）所有；第三方模板与库保留其原始许可。

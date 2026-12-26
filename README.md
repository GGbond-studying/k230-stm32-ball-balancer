# 车载平衡滚球运动控制系统

CanMV K230 跟踪绿色凹槽里的钢球，通过串口把球位和球速发给 STM32F407VET6。STM32 驱动步进电机调整凹槽倾角，同时控制小车沿黑线行驶。

[实车视频（MP4，14.1 秒）](https://raw.githubusercontent.com/GGbond-studying/k230-stm32-ball-balancer/main/docs/video/ball-balance.mp4) · [K230 程序](K230/main.py) · [Keil 工程](STM32/MDK-ARM/Car_Xifeng_F4.uvprojx) · [联调指南](docs/integration.md) · [配套仿真](https://github.com/GGbond-studying/ball-beam-control-sim)

## 实车演示

先用手来回推动车身，再把钢球拨向左端。动图截取了最后约 4 秒，可以看到摆杆左侧抬起，钢球滚回中间。

[![拨动钢球后的回中过程](docs/images/ball-recovery.gif)](docs/video/ball-balance.mp4)

| 整车侧视 | 相机与凹槽 | OLED 待机显示 |
| :---: | :---: | :---: |
| ![步进电机和连杆](docs/images/vehicle.png) | ![相机安装位置](docs/images/top.png) | ![视觉和灰度状态、球位和球速](docs/images/display.png) |

## 视觉与控制

K230 在 320 × 240 的 RGB565 图像中搜索钢球，用固定区域内的绿色背景校验检测结果。[五点标定](K230/ball_calibration.json)将像素坐标换算成毫米，Alpha-Beta 滤波器估计球位和球速。

STM32 校验 `$KB` 数据帧并检查数据时效。球位外环根据钢球的位置和速度计算摆杆目标角度。位置内环每 1 ms 读取摇臂编码器反馈，调整步进脉冲频率。小车加减速时，控制器利用双轮编码器估计纵向加速度，提前补偿摆杆倾角。

![系统框图](docs/images/system.png)

| 模块 | 源码 |
| --- | --- |
| 串口通信 | [数据帧解析](STM32/Components/Vision/mw_k230_protocol.c) · [视觉数据接收与超时处理](STM32/Components/Vision/svc_vision.c) |
| 球位外环 | [平衡控制与运动前馈](STM32/APP/balance_app.c) · [球位控制器](STM32/Components/Balance/ball_reference_controller.c) |
| 摆杆内环 | [位置控制](STM32/APP/swing_app.c) · [步进脉冲输出](STM32/Components/Swing/halport_swing.c) |
| 底盘 | [任务调度](STM32/APP/scheduler.c) · [八路灰度循迹](STM32/APP/line_follow_app.c) · [跑圈控制](STM32/APP/lap_control_app.c) |

## 串口联调

K230 的 UART3 TX 接 STM32 的 UART5 RX（PD2），串口参数为 115200 bps、8N1。主控工程使用 Arm Compiler 6.23 和 Keil STM32F4xx_DFP 3.1.1。引脚、帧格式和相机标定见[联调指南](docs/integration.md)。

在装有 Python 3 和 C 编译器的 Ubuntu 上，可以直接用 K230 的打包函数和 STM32 的解析器做收发测试，无需接板。

```bash
git clone https://github.com/GGbond-studying/k230-stm32-ball-balancer.git
cd k230-stm32-ball-balancer
python3 tests/check_uart.py
```

[串口测试记录](https://github.com/GGbond-studying/k230-stm32-ball-balancer/actions) · [第三方说明](THIRD_PARTY_NOTICES.md)

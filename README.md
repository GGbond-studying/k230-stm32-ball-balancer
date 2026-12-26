# 车载平衡滚球运动控制系统

**CanMV K230 · STM32F407VET6 · C / MicroPython**

小车沿黑线行驶时，车顶凹槽里的钢球也在滚动。小车起步、刹车或转弯时，系统要调整摆杆倾角，让球停在指定位置。这个团队项目将视觉跟踪和运动控制分在两块板上，串口只传球的位置、速度和状态。

[视觉程序](K230/main.py) · [Keil 工程](STM32/MDK-ARM/Car_Xifeng_F4.uvprojx) · [标定和通信说明](docs/integration.md) · [配套仿真](https://github.com/GGbond-studying/ball-beam-control-sim)

![整车侧视实拍，钢球位于绿色凹槽内，步进电机通过连杆改变凹槽倾角](docs/images/vehicle.png)

| 顶部相机与凹槽 | OLED 待机显示 |
| :---: | :---: |
| ![整车俯视图与相机安装位置](docs/images/top.png) | ![OLED 显示视觉、灰度状态、计时和球位](docs/images/display.png) |

## 从看到球到调整摆杆

1. **找球与测速**　K230 在 320 × 240 的 RGB565 图像中定位绿色轨道和钢球。五点标定把图像横坐标换算成毫米，Alpha-Beta 滤波器估计球位与球速。
2. **接收与校验**　K230 通过 UART3 发送 `$KB` 数据帧。STM32 的 UART5 接收字节，主循环检查格式、校验值和数据时效，再把有效观测交给控制器。
3. **调整倾角**　根据球位偏差和速度计算摆杆目标角度。控制器结合轮速估计出的纵向加速度做前馈补偿，位置内环读取摇臂编码器并更新步进电机脉冲。
4. **底盘循迹**　八路灰度传感器提供黑线位置，双轮编码器反馈速度与里程。底盘控制和球位控制共享同一套多周期调度器。

[![车载平衡滚球系统框图](docs/images/system.png)](docs/images/system.png)

## 代码入口

| 功能 | 建议先读 |
| --- | --- |
| 钢球检测、滤波、发送 | [main.py](K230/main.py) · [五点标定数据](K230/ball_calibration.json) |
| 串口解析与时效判断 | [协议解析器](STM32/Components/Vision/mw_k230_protocol.c) · [视觉服务](STM32/Components/Vision/svc_vision.c) |
| 球位外环与车辆运动前馈 | [平衡任务](STM32/APP/balance_app.c) · [参考控制器](STM32/Components/Balance/ball_reference_controller.c) |
| 摇臂位置内环与脉冲输出 | [摆杆任务](STM32/APP/swing_app.c) · [步进驱动接口](STM32/Components/Swing/halport_swing.c) |
| 多周期执行和底盘运动 | [任务调度](STM32/APP/scheduler.c) · [循迹](STM32/APP/line_follow_app.c) · [跑圈控制](STM32/APP/lap_control_app.c) |

## 如何验证

**先在电脑验证通信。** 在装有 Python 3 和 C 编译器的 Ubuntu 中执行以下命令。测试用 K230 源码中的打包函数生成帧，由 STM32 工程里的 C 解析器解码。无需相机或开发板。

```bash
git clone https://github.com/GGbond-studying/k230-stm32-ball-balancer.git
cd k230-stm32-ball-balancer
python3 tests/check_uart.py
```

**再看板端工程。** K230 使用 CanMV，主控工程记录的编译器是 Arm Compiler 6.23，器件包是 Keil STM32F4xx_DFP 3.1.1。配置、安装位置和板端接口见[联调指南](docs/integration.md)。

团队原有记录涵盖静态球位标定、原地往返与回中、手推加速度补偿和底盘循迹。照片与结构图来自实物项目。仓库的[自动检查](https://github.com/GGbond-studying/k230-stm32-ball-balancer/actions)只验证两端串口协议，未连接相机、驱动器或整车。配套仿真中的 IMU 前馈实验和实物轮速前馈采用不同输入。

## 来源说明

这是团队项目的整理版，保留了随工程提供的厂商驱动和第三方代码署名。算法参考和各组件的许可文件见[来源与许可说明](THIRD_PARTY_NOTICES.md)。

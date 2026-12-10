# X42S 底盘速度控制

车体坐标为前进 +X、左移 +Y、逆时针 +yaw。`config_app.h` 的三轴增益在逆解前生效，四轮增益在逆解后生效。驱动器按前左、前右、后右、后左排列，地址为 1、2、4、3。超速时四轮按同一比例降速。

ChassisTask 每 20 ms 计算控制量。变化后的四轮速度至少间隔 60 ms 提交一次，给 USART3 反馈留出时间。MotorBusTask 逐轮缓存 `F6` 速度或零速轮的同步停机，收齐应答后发送 `0xFF` 同步广播；从广播发完起，至少间隔 3 ms 才恢复查询。停止走四轮立即停机，不受该查询间隔影响。`0x35` 实时轮速用于监测反馈，`0x36` 编码器角度用于轮式里程诊断。

上位机规划和上传路线。S2 保存已提交的路线，根据 OPS 位姿完成跟踪，并处理转向、作业停靠和失败停机。手动速度由上位机直接给定。路线上传、任务优先级和串口缓冲见同目录的 `docs_system_runtime.md`。

原地转向由独立的 [nav_yaw_control.c](../APP/nav/nav_yaw_control.c) 负责。执行器模型、延迟补偿、调参入口和实测记录见 [docs_nav_yaw_control.md](docs_nav_yaw_control.md)。

路线行驶采用独立的纵向、横向误差分配：沿路径速度由 `TIMED_POS_KP` 修正，横向误差由 `TIMED_CROSS_KP` 修正并按 `TIMED_LATERAL_LIMIT_MM_S` 限幅，避免高速时长期贴边。

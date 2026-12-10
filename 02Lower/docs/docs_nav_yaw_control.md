# 航向转向控制

## 结构

- `APP/nav/nav_yaw_control.c`：航向控制算法，不包含路线状态机。
- `APP/include/nav/nav_yaw_control.h`：控制器状态和单步接口。
- `APP/nav/nav_track.c`：只在原地转向段调用控制器，仍负责目标点、到点确认和路线切换。
- `tests/test_nav_yaw_control.c`：纯延迟模型和零延迟一阶惯性模型的离线回归。

控制律由三部分组成：

1. 用已下发命令历史补偿执行器延迟，得到未来到达时刻的航向预测。
2. 非线性制动曲线和扩张状态观测器（ESO）在预测状态上生成期望角速度。
3. 8 步、8 个候选输入的滚动 MPC 约束终态、角速度和命令变化量。

延迟步数在每次原地转开始后由角速度与命令历史的相关性在线辨识，并在约 24 个姿态样本后冻结，避免端点换向时误判。末端修正只在主运动已经停稳、残余误差仍超过死区时启用。

## 辨识结果

30°/s、0.1→1 Hz 扫频，按姿态接收时间记录 `IMU,GZ`。命令到角速度近似为：

```
GZ(s) / yaw_cmd(s) = 1.286 * exp(-0.145 s)
```

一阶惯性小于 5 ms；拟合 `R²=0.987`。原 PD 过冲的主要原因是指令已经下发、但执行器尚未响应，并非轮速环阻尼不足。

## 调参入口

参数集中在 `APP/include/config/config_app.h`：

- `NAV_YAW_MODEL_GAIN`、`NAV_YAW_MODEL_DELAY_MS`：初始模型。
- `NAV_YAW_BRAKE_DPS2`：预测制动曲线。
- `NAV_YAW_CREEP_DPS`：克服静摩擦的最低接近速度。
- `NAV_YAW_CMD_ACCEL_DPS2`：命令变化率。
- `NAV_YAW_MPC_*`：终态、角速度和命令变化权重。
- `NAV_YAW_TRIM_*`：停稳后的残余误差修正。
- `NAV_YAW_DELAY_*`：在线延迟辨识。

改参数后先跑离线测试，再刷车：

```powershell
gcc -std=c11 -Wall -Wextra -Werror -I APP/include `
  tests/test_nav_yaw_control.c APP/nav/nav_yaw_control.c -lm `
  -o tests/_build/test_nav_yaw_control.exe
tests/_build/test_nav_yaw_control.exe
```

## 实测

- 2026-11-21，单轴 90°：`1.80 s` 到达 90.0°，最终 90.1°，无过冲。
- 2026-11-21，318 点整场：`129.18 s`，状态 `DONE`，终点 `(150,149,0.0°)`；11 次原地转合计 `17.6 s`，上一版为 `31.3 s`，整场缩短约 `25.4 s`。
- 加入横向纠偏和安全偏置后：整场 `119.80 s`，终点 `(150,150,0.2°)`；按 OPS 位姿和 300 mm 方形车身扫掠，黄区最小间距 `+17.36 mm`，无侵入。
- 原先稳定版约 `2.3 s`。
- 原地转后 OPS 位置约漂移 10 mm；下一阶段应在到点确认前补偿四轮速度差异。

物理验证分级仍为：编译、烧录校验、串口通信、单轴运动、整场路线。前一层未通过时不要直接跑整场。

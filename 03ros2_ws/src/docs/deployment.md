# R1 部署与运行

## 已部署服务

| 服务 | 状态 | 说明 |
|---|---|---|
| `r1-camera.service` | 启用 | 双相机 |
| `r1-lidar.service` | 启用 | N10P |
| `r1-qr.service` | 启用 | 二维码 |
| `r1-vision.service` | 启用 | 视觉 v3 |
| `r1-stream.service` | 启用 | MJPEG `:8090` |
| `r1-watchdog.service` | 启用 | 健康监视 |
| `r1-ui.service` | 启用 | 网页 `:80` |
| `r1-board.service` | 启用 | HDMI 比赛主屏 |
| `r1-competition.service` | 启用 | base、Nav2、任务 |
| `r1-upper-web.service` | 禁用 | 旧版直接占串口网页 |

## 地址

| 功能 | 地址 |
|---|---|
| 比赛网页与调参 | `http://192.168.137.2/` |
| MJPEG | `http://192.168.137.2:8090/` |
| 视觉 v3 API | `http://192.168.137.2:8091/api/v3/health` |

## 常用命令

```bash
systemctl status r1-competition r1-ui r1-board
journalctl -u r1-competition -f
journalctl -u r1-ui -f
journalctl -u r1-board -f
```

重启整套比赛控制：

```bash
sudo systemctl restart r1-ui r1-competition
sudo systemctl restart r1-board
```

只重启网页：

```bash
sudo systemctl restart r1-ui
```

## 上电检查

1. `r1-base` 必须成功打开 `/dev/ttyS7`。
2. `/r1/base/pose_valid` 必须变为 `true`。
3. `/odom` 应约为 50 Hz。
4. `/scan` 应约为 12 Hz。
5. Nav2 八个 lifecycle 节点必须全部为 `active`。
6. `/r1/select_start_zone` 返回的 `success` 必须为 `true`。
7. 网页中 OPS 位姿和二维码结果必须更新。

真实 OPS 在启停区重新清零时使用 `ops_local_origin=true`；
历史轨迹回放使用 `ops_local_origin=false`。

```bash
source /opt/ros/humble/setup.bash
source /home/youyeetoo/ros2_ws/install/setup.bash

ros2 topic hz /odom
ros2 topic hz /scan
ros2 topic echo /r1/base/pose_valid --once
ros2 lifecycle get /controller_server
ros2 lifecycle get /planner_server
```

## 当前硬件状态

2026-11-22 最终检查时：

- R1 能打开 `/dev/ttyS7`，无写错误。
- 下层 `0x81` 与 OPS `0x03` 已正常回传。
- `/r1/base/pose_valid=true`，`/odom` 约 50 Hz。
- `/scan` 约 12 Hz，八项 Nav2 lifecycle 全部 `active`。

启停区 2 已实测加载 `318` 个路径点、`14.24 m` 的标准比赛路线。
任务 Action 可正常提交，立即取消返回 `CANCELED`。

点击开始比赛后，开局流程为：

```text
车头保持向前直行 0.35 m
-> 原地顺时针转 90°
-> 停稳 0.4 s
-> 采集 1.5 s 雷达障碍快照
-> 从当前位姿进入第一个比赛点
```

雷达策略：

```text
N10P 硬件持续旋转并发布 /scan
仅开局扫描窗口消费 /scan
生成一次 /r1/startup_obstacles
清空旧价图后写入冻结障碍
Nav2 根据冻结障碍规划路线
后续行驶阶段 local/global costmap 都不再订阅 /scan
```

Nav2 使用 `plan_once.xml`，每个新目标只计算一次路径；行为树中没有周期重规划
和 `ClearEntireCostmap` 恢复动作，避免擦除开局障碍快照。

# RK3588-V3.2.2

目标平台为 Ubuntu 22.04 ARM64、ROS 2 Humble 与 Python 3.10，配套 F429-V6.2.2 和未修改的 01OPS-V3.1。三端保持 R1 schema 514 与 OPS-LINK v2。

**本版为离线修复交付，整车尚未放行。** 先看[本版验收报告](REPORT.md)与[三端来源](integration/README.md)。本次证据集中在 [acceptance](acceptance/summary.json)，其中 [patch322](acceptance/patch322/result.json) 记录六项原始问题的正反用例。旧 validation 目录、旧补丁说明是历史资料，不计入本版测试。

## 文件核对与复验

在解包根目录执行，保持 Python 断言。默认入口检查文件清单、三端协议、同伴源码、回归源码摘要并重算本版判据。它报告严格门槛超限项，退出状态反映归档完整性。第二条命令按本版主批次的严格结果返回状态，超限返回 2。最后一条只重跑协议与专项回归，依赖见 tests/README.md，请将输出写到发布目录之外。

```bash
python3 -B verify.py
python3 -B verify.py --audit-v322
python3 -B deploy/qualify.py --strict --only protocol patch322 --peers ../01OPS-V3.1.zip ../F429-V6.2.2.zip --output ../rk322-cases
```

版本号和测试命令以本报告为准。早期的 --audit-v32-archive 接口仅用于追溯 V3.2 历史数据，不能用它为补丁版判定放行。上位机不自动烧写 MCU。使用本版固件及配对控制逻辑前，请先核对镜像摘要和现场示教数据。

## 配置与迁移

| 配置 | 位置与约束 |
| --- | --- |
| 运行账户 | `youyeetoo`，需有 dialout、video 及桌面会话访问权限 |
| 控制链路 | `/dev/ttyS7`，460800 bps，仅 core 持有 |
| 相机 | [默认 USB 固定路径](03ros2_ws/src/r1_vision/r1_vision/camera.py)，可通过 `R1_MAIN_CAMERA` 和 `R1_QR_CAMERA` 覆盖 |
| 小屏 | X11、`DISPLAY=:0`、`XAUTHORITY=/home/youyeetoo/.Xauthority`，5 英寸、1024×600、1 倍缩放 |
| 运行环境 | 可选 `/etc/r1-v3.env`，使用 systemd EnvironmentFile 格式 |
| 控制台 | TCP 80，本机 ROS 通信及 `/run/r1-v3/core.sock`，仅适合受控隔离网络 |
| 标定根目录 | 默认 `/home/youyeetoo/.config`，可用 `R1_CONFIG_HOME` 指定 |
| 机械臂 | `r1_ui/arm_calibration.json`、`r1_arm/workcell_poses.json` |
| 任务和场地 | `r1_mission/race.json`、`ops_calibration.json`、`field_layout.json`、`station_align.json` |
| 光学 | `r1_vision/camera_intrinsics.json`、`color_calib.json`、`ring_station.json` |
| 复盘 | 运行账户的 `~/.local/share/r1_runs/run_<id>/summary.json`，故障时尽力保留 `last.jpg`，最近 30 局 |

保留原用户标定备份。`race.json` 未明确保存的安装角和倍率从旧 OPS 标定继承。Z、X 出厂文件上界为 155、85 mm，用户缺省上限为 150、77.4 mm。示教位置不会替用户放大已保存的行程。测试夹具的旋转高度、托盘角度和相机参数不自动写入目标机。

## 控制台要点

1. 在场地页选择右下 01 或左下 02，核对实际障碍、速度和飞越开关。拖动生成未保存草稿，确认保存、复核路线版本并完成体检后再发车。`flyby_qr` 默认开启。实际行车位不满足扫码姿态、没有合格飞越走廊或关闭开关时，走停靠扫码腿。
2. 复核回零、行车位、各站观测位、四个工作 Z、抓手和三个托盘槽。运动仅在受控区域、急停可用且无人进入机构扫掠范围时操作。观察位不满足行车包络时，车体停稳再摆臂。
3. “回程间隙”支持输入 `r_backlash_deg` 和 `x_backlash_mm`，范围均为 0 至 3，默认 0。双向实测要求完整真实三环、固定底盘、有效标定和足够双向行程。检查补偿前后数据及 0x82 回读。`unidirectional_approach` 默认为关，开启后只对精放使用正向趋近。退让点超出限位会拒绝执行。
4. 单环试放后查看“实放回拍”的实体环、落点和 X/R 建议，确认对应工位、环号和物料再应用到 `ring_trim`。遮挡补算只用于运行期定位，禁止用于外参或手眼标定。
5. 通过 Web、小屏或按键发车时，等待新清零代次、倍率和门槛回读。飞越时以越过板中心时的锁码结果为准。若未锁定，先制动并确认静止，必要时补位后复扫。始终无有效码就中止，禁止假设任务码。
6. “最近比赛复盘”读取 `/api/runs`。分段时间已扣除并行区间，配准残差与实际回拍偏差分栏。遮挡或缺少先验的环只显示可测数据。异常时先用实物急停、确认停稳，再核对局号、故障子码、OPS 代次和限位。

## 本地比较多局

双击 [validation/runs.html](validation/runs.html)，从本机选取 `~/.local/share/r1_runs/` 或单独选取多份 `summary.json`。一次最多 30 局，每份记录上限 2 MiB。选择整个记录目录还可查看同一 `run_<id>` 下的异常帧。页面在浏览器内处理，不需要机器人在线。内置示例来自离线仿真。

选择一局后，点击任意工位可查看等待、轴运动和并行重叠。对照选项只列出路线版本和扫码结果相同的其他完整局。中止、阶段快照、数据有丢失的记录可以查看，不计入整局分布。视觉表把环模型配准与复观偏心分开，遮挡补算值不参与最大偏心。复盘工具没有实物来源鉴别功能，请分批查看训练、仿真和赛场记录。

## 服务切换与回退

下列命令会操作实际系统服务。须由现场人员在停稳、备份标定、核对同伴版本和完成台架验收后执行。本次离线工作未在实车执行这些命令。

```bash
sudo bash deploy.bash
systemctl status r1-core.service r1-ui.service r1-kiosk.service
journalctl -u r1-core.service -u r1-ui.service -u r1-kiosk.service -b
```

无屏调试可用 `sudo bash deploy.bash --headless`。部署检查遗留的 r1 服务、覆盖配置、串口和端口占用，健康检查失败时恢复。小屏等待 X11 及热插拔，同时连接 DSI-1 和 HDMI-1 时按 DSI 实际宽度排布。

停稳后从保留的发布目录用 `sudo bash rollback.bash` 恢复上一事务。版本目录在 `/opt/r1-v3/releases`，当前指针为 `/opt/r1-v3/current`，事务记录在 `/etc/r1-v3/transactions`。回退不覆盖赛后另行修改的标定。部署和回退均不修改 MCU 固件。

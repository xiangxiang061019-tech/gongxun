# 离线复验指南

本目录的硬件替身只用于测试。不要连接机器人，不要在有正在运行的控制节点的会话里做安装树联测。下列命令从解包根目录执行，测试输出使用树外的新目录。保留断言，禁用 `-O` 和 `PYTHONOPTIMIZE`。

## 从归档到重跑

```bash
python3 -B verify.py
python3 -B tests/audit_challenges.py
python3 -B verify.py --qualify --workers 8 --strict \
  --peers ../01OPS-V3.1.zip ../F429-V6.2.zip --output ../rk32-all
```

`verify.py` 用标准库检查文件集、摘要、Python 3.10 语法、五包三服务、线协议、历史输入和同伴 C 源。它会调用 `deploy/audit_results.py` 根据原始表格重新计算指标，并显示仍未通过的门槛。`audit_challenges.py` 在内存中篡改选定的字段，测试复核器能否逐条拒绝，原始归档不变。

`qualify.py` 对新输出写入 `summary.json`、每阶段的 `result.json` 和明细。`passed` 表示阶段成功执行且内置断言满足，`outside` 列出未满足的定量门槛。`full_suite` 区分完整与局部运行，`all_requested_gates` 为真才代表所有已实现的量化判据同时通过。执行失败退出 1。使用 `--strict` 且存在未达项退出 2，命令行参数错误也退出 2，请以产生的摘要和日志区分。完整测试耗时长，进度会分段输出，建议单独占用主机以减少墙钟波动。请保留所有结果，避免只选择快速样本。

主机要求 Python 3.10+、C11 编译器、NumPy、OpenCV、Pillow、qrcode、zxing-cpp、pyserial、setuptools、Cairo 与 Chromium 或 Chrome。可设 `CC`、`CHROME`。Windows 需 MinGW64 和 Git Bash。x86 主机要验证 AArch64 路径还需 Zig 0.13 或 AArch64 GCC、pyelftools、capstone、unicorn。Linux 需 TurboJPEG 和 libjpeg-turbo 开发包。在 Windows 上复测局部 MJPEG 路径请追加 `--turbojpeg C:/msys64/mingw64/bin/libturbojpeg.dll --jpeg-sdk C:/msys64/mingw64`，路径按本机调整。完整版本记录见 [主机摘要](../validation/summary.json)。不分发编译器、浏览器、系统镜像或预编译设备库。

```bash
python3 -B deploy/qualify.py --only protocol launch entry patch31 \
  --peers ../01OPS-V3.1.zip ../F429-V6.2.zip --output ../rk32-link
python3 -B deploy/qualify.py --only motion32 extra32 budget32 grid32 \
  --workers 8 --strict --output ../rk32-motion
python3 -B deploy/qualify.py --only table32 precision32 bench32 recorder32 fly32 safety32 \
  --output ../rk32-detail
python3 -B deploy/qualify.py --only chain32 default32 world32 \
  --workers 8 --strict --output ../rk32-closed
```

指定同伴文件时必须同时提供两份原始 ZIP 或两个同名解包目录。未指定时从 `tests/fixtures` 编译内置镜像，原件身份与字节映射见 [对接说明](../integration/README.md)。不要将 `--only` 的结果替代完整运行。

## 33 个主机阶段

| 阶段 | 核验内容 |
| --- | --- |
| structure、protocol | 包、接口、禁用依赖、部署方案、串口 ABI、源文件逐字节比对 |
| launch、entry | 发车、写参数与新快照、重传、Web / 小屏 / 按键入口 |
| camera、vision、commission、display、web | 相机所有权、断连、原图算法、标定流程、撤销短降后的连续状态确认、屏幕及真实浏览器按钮、拖障碍草稿 |
| geometry、drive | 继承的地图、路径、导数、轮约束及控制器回放 |
| matches | 14 组 × 1,296 任务的 V3.1 同口径事件模型。`gate` 与 `patched` 保留原报告标签，都运行同一份未打补丁的 V6.2 |
| rings、stack、stack_field | 遮挡三环、固定站圆台顶面、反投影与真实姿态偏差下的放置 |
| timing、onset、shutter、arm64 | 主机耗时、起动制动判断、曝光相位、AArch64 / NEON 比对 |
| patch31 | 旧标定迁移、限位、角度、遮挡、多目标、断连释放、自恢复、部署和回退 |
| table32、precision32 | 停窗学习与同窗连抓、384 组噪声、1,024 组变化节拍与 36 组突变/中断、四帧 MAD、IRLS、遮挡拒绝和纸环约束 |
| bench32、recorder32 | 双向间隙、写回与回滚、实放微调、复盘队列与滚动清理 |
| motion32、extra32、grid32 | 默认双起点与双策略、整数速度档、900 组障碍物及全部可用路线的交叉回放 |
| fly32、safety32 | 640×360 合成 JPEG 实解码、飞越、中心中止、复扫、无码保持、末端轮速、预装取消、夹爪与托盘互锁、低位精修、相位偏转与急停回撤 |
| budget32 | 从固件真实接收器取段长及投影上限，独立放宽接缝速度，计算固定几何的乐观时间 |
| chain32、default32 | 2,135 / 2,080 mm 两停位的双控制器连续仿真与逐动作时序。固定站采用历史理想夹具 |
| world32 | 默认停位、实体环顺序、实际腕尖正解、四帧合成 JPEG、二层采用首层实际落点、独立托盘及物料账 |

每个整局集合独立遍历 `6⁴` 个任务码。每局指定一个起点、轮延时、伺服相位和分度时相，整局场次没有再乘以环境组合。另有 `grid32` 在可行路线逐条交叉 216 种运动工况，并按序列化路线摘要与前两组障碍样本对齐。`extra32` 保留了额外压力子集，`grid32` 计算唯一布局时不重复计数。拒绝起点被封闭的场景，禁止把无路线计作一条零碰撞路径。

`grid32` 另含两项系统扫描。第一项重现对称窄门旧故障并交叉检查非对称绕行、双端约束和转弯后入缝。第二项 `berth32.py` 在两个启停区分别扫描离侧壁 350–625 mm 的障碍中心、310–354 mm 的底边和 24 / 48 / 72 mm 的圆形或方形障碍。在 100%、77%、50% 三档从出库到回库逐条做解析证明及 C 回放。1,728 份布局均须产生可行路线，失败不能删样。曾超时的布局及离侧壁 350 mm、直径或边长 72 mm 的 48 份近障布局每档检查 216 个条件，其余每档 8 个。另取第二个协议摘要种子中的布局 119，复现短段限速后轮端滞后造成的接缝速度不足。逐个整数档检查 50% 到 100% 的 216 个工况。`berth.json` 的 `exit` 第 0 项是旧线帧复验，其余按速度档降序排列。每组行序同 `rate_cases.GRID`，每行均为首腿时长、全段净空、普通区净空、最慢接缝速度、末端位置与航向误差、CBF 周期数和放宽轮速变化率的周期数。旧轨迹测试数据 `berth_failure.json` 仅供离线仿真复现，不可发送给设备。

`fly32` 还会重新规划全部 1,140 份随机输入。每份能飞扫的布局均复验三种反光条件，包括 80 ms 状态报文缺口。实际解码器读取移动合成 JPEG，过线未锁必须中止、静止复扫并按实际停位重新判断接续路线。归档的 `fly32/recovery.jsonl.gz` 保留每帧投票和补位、再启动、净空记录，验收器还将整路下发摘要与 `grid32` 及 `layout_rates` 的独立结果交叉核对。

`chain32` 和 `default32` 中所有联动夹放都有 `approaches.csv.gz` 的指令与反馈时序。`approach_groups.csv` 是按接触序号和关联环分组的最短、居中及最长值。`relaxation.csv` 允许两轮首相位自由选择。`phase_budget.csv` 保持每段行车耗时与首站相对时相，在同一分度时钟上排入首个可用停窗。`known` 预知全部相位，`observe` 要求每次到达后至少有转动证据。两者都免除折臂、视觉、配置和通信等耗时，夹爪只取 120 ms，每类动作取样本最短值。小于 100% 的列进一步虚拟缩短了动作时间。它们只回答条件变化的影响，不计入实测成绩，也不能证明任意构型的全局最短时间。

## 独立配对与节拍试验

```bash
python3 -B tests/dock_check.py --reference ../rk32-all/matches --output ../rk32-dock
python3 -B tests/retiming_check.py --output ../rk32-retime
python3 -B tests/rate_cases.py
python3 -B tests/rate_cases.py --workers 4 --output ../rk32-rate-regression
python3 -B tests/layout_rates.py
python3 -B tests/layout_rates.py --output ../rk32-rates --workers 4
python3 -B tests/axis_budget.py
python3 -B tests/run_modes.py
python3 -B tests/run_modes.py --output ../rk32-modes --workers 4 --reference validation/world32
python3 -B tests/kernel_cost.py --output ../rk32-kernel
python3 -B tests/wrist_equivalence.py --output ../rk32-wrist
python3 -B deploy/probe_camera.py --phases 100 --workers 4 --output ../rk32-paced
```

[窄门回归](aisle32.py) 从 [曾出现碰撞的输入](aisle_failure.json) 重建通道，覆盖 17 个标称侧隙、7 个门位和 6 种形状或摆放方式，每种从两座启停区发车。原失败布局与启停区组合遍历 51 档速度和 216 个底盘条件。其余 1,427 个布局与启停区组合分别运行 5 档和 8 个条件。另将 2 区近门边的 80 个组合在 100% 档扩至 216 条件，其中 1 个组合与原失败工况重叠，按唯一输入计数。两条路线均从发车运行至回库，包含前一腿带入的误差。此组结果与随机样本分开计数。原失败文件中的负值为修复前的仿真碰撞，`validation/grid32/aisle.json` 保留同一工况的复测轨迹。

相机探针按真实节拍投喂合成帧，调度抖动、主机解码与模型时间单列。轨迹微调只在独立测试进程中替换规划器系数。[开发期失败样本](rate_failures.json) 和[逐档复核样本](intermediate_rates.json) 来自发布前两次独立速度扫描。若 C 回放在某腿提前退回，后续腿的零值表示尚未执行。`grid32` 及单独的 `rate_cases.py` 会把这 19 组布局的 29 个速度组合与 216 组底盘参数交叉，保存实际下发帧摘要和每圈数据。降速复验采用 900 组原布局和按两个协议 SHA-256 前 32 位生成的各 120 组新增布局。对 50% 至 99% 的每个整数速度档重算整条路线，新布局还跑原速。原 900 组布局的原速结果在 `grid32`，因此 1,140 组均有 51 档覆盖。降速时每条可执行路线验证 8 个闭环条件。新布局原速按 216 个条件检查，逐个计时并比较单进程与多进程下发字节。封闭布局单列。余量检查在初始建网和细分时记录完整曲线参数，并断言所有发送段均已覆盖。`axis_budget.py` 从每次接触与轴位姿复算标称参考时间。`run_modes.py` 无参数时检查归档，指定输出时对四组策略各回放 1,296 局，包含移动合成码图与实际解码器。固定站为四帧合成 JPEG，转盘为有时间戳的合成检测，机械部分为下位机 C 闭环。历史整帧对照来自原版归档。`comparison/v31` 来自原版代码的独立重跑，使用它原有的 V6 夹具和判据。它没有 V6.2 的新闭环和新段字段。

## Humble 安装树

在隔离的 Ubuntu ARM64 / ROS 2 Humble 中构建。另需 Xvfb、xauth、GTK、Cairo、中文字体及 `xrandr`。安装树联测用独立 DDS 命名空间、虚拟显示和模拟串口。该阶段也会在具备安装树的 Linux 上随完整运行加入。

```bash
bash build.bash
python3 -B deploy/qualify.py --only humble --output ../rk32-humble
bash deploy.bash --plan
bash rollback.bash --plan
```

板端实测仍需独立完成。虚拟机、离线 ELF 和电脑墙钟均无法给出 RK3588 实机时延、相机曝光、机械制动距离或真实落点的保证。

### 急停与重新锁相

`safety32` 调用 [restart32.py](restart32.py)。转盘相位偏转 60°，停车位置 X=2150 mm，在 100 Hz 固件与机械臂 C 模型中完成首腿及第一批抓取。4.3 s 周期覆盖全部首批排列和 36 个相位，6.4 s 周期验证同一停窗实际连抓，另有三个闭爪边界的起转锁止样本。停窗以夹爪发出闭合指令时的物理分度为准。不能用悬停次数代替完成次数。三种夹具不改变整局基准。另有 19 组状态时间、编码器缓存和舵机异常输入。

`shift.csv`、`shift_jaws.csv`、`rest.csv` 位于输出目录的 `safety32` 下。独立检查会按照分度角、运动时间和请求颜色重算每次夹爪距离，复核不允许入盘的边界记录。

### 径向采样核对照

[wrist_equivalence.py](wrist_equivalence.py) 在同一主机单独编译 [V3.1 原始核](../integration/RK3588-V3.1/top_motion_kernel.c)，只作为参照。对每张 JPEG 的整帧和裁剪分别在相同初始状态下比对有效射线数、三项浮点输出的全部字节。另比较 1,024 组半径、步长、起始地址偏移、畸变和边缘裕量组合。同一输入改变填充区再比较一次。表格中同一行的两次输出必须完全相同。宽度 115，四种行填充，水平或垂直边界各测正负偏移。

`paired-cost.csv` 中各组按奇偶序号轮换先后，每版各运行 32 次。此对照只刻画两版本的相对开销。`timing` 阶段的 3,000 次整条 Python 调用及最慢一次仍按原门槛判断。

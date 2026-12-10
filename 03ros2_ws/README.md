# R1 ROS 2 工作空间

R1 板端（Rockchip RK3588 / Ubuntu 22.04 / ROS 2 Humble）的视觉服务集合。
把原先的 `dual_stream.py`（单进程 MJPEG 推流 + 内嵌识别）、`qr_board_v4.py`
（GTK 看板 + 自持相机扫描）、`watch_cams.py`（相机守护）拆成 6 个 ROS 2 包。

---

## 一、为什么要拆

改造前的三个顽疾，根子都是「**谁拥有相机**」不明确：

| 问题 | 改造前表现 | 改造后 |
|------|-----------|--------|
| USB 重枚举导致 `/dev/videoN` 漂移 | 服务抱着 `(deleted)` 节点，帧号停滞但进程不退出，**客户端静默冻结**（画面卡住不报错） | `camera_node` 每 5s 重新解析 by-path，节点变了就重开，自愈 |
| 看板与推流争抢扫码相机 | 「让位窗口」实测只有 **0.48s**，靠 `systemctl` 端口判定会晚 10 秒，推流的 QR 管线直接判死 | `camera_node` 是相机**唯一所有者**，其余节点只订阅 topic |
| 同型号相机无序列号，重启后可能互换 | 靠 `resolve_cams.sh` 在启动时解析一次，运行期无保护 | 同上，运行期持续自愈 |

**核心设计：相机只被 `camera_node` 打开。** 任何其他节点都不许 `cv2.VideoCapture`
或 `v4l2src` 直接碰 `/dev/video*`。

---

## 二、包结构

```
ros2_ws/
├── bin/
│   ├── ros2_run.sh        # 启动器：source ROS + 本工作空间后 exec ros2 run
│   └── start_board.sh     # 看板专用：等 X/HDMI → 摆正双屏 → 起 board_node
├── systemd/               # 5 个单元的仓库副本（安装到 /etc/systemd/system/）
├── config/monitors.xml    # 双屏布局（DSI 0,0 / HDMI 1024,0）
└── src/
    ├── r1_interfaces/     # ament_cmake，只放消息定义
    ├── r1_camera/         # 相机所有者：发布两路 JPEG + 状态
    ├── r1_qr/             # 二维码识别：订阅 JPEG → 发布任务码
    ├── r1_stream/         # HTTP MJPEG 网关：topic → 8090 端点（兼容旧接口）
    ├── r1_board/          # HDMI 看板：订阅任务码 → GTK 渲染
    └── r1_watchdog/       # 诊断：CameraStatus 异常 → /diagnostics
```

| 包 | 节点 | 依赖 | 作用 |
|----|------|------|------|
| `r1_interfaces` | — | std_msgs | `CameraStatus` / `TaskCode` / `TaskProgress` 三个消息 |
| `r1_camera` | `camera_node` | GStreamer, r1_interfaces | **独占**两路相机，每帧发布 `CompressedImage` |
| `r1_qr` | `qr_node` | OpenCV, zxing-cpp, r1_interfaces | 解码 + 投票 + 锁存 |
| `r1_stream` | `stream_node` | r1_interfaces | 8090 HTTP（`/stream` `/stats` `/qr/result` …） |
| `r1_board` | `board_node` | GTK3, r1_interfaces | 5 寸 HDMI 任务码看板 |
| `r1_watchdog` | `watchdog_node` | diagnostic_msgs | 只诊断，**默认不自动重启** |

---

## 三、话题

### 二维码传统解码链

`r1_qr` 不使用 YOLO，也不依赖训练模型。当前链路为：

```text
灰度 JPEG
→ zxing-cpp 快速候选（灰度 / 锐化 / 放大）
→ OpenCV QRCodeDetector.detectMulti 定位四角
→ 透视拉正并补白色静区
→ zxing-cpp 在拉正图上解码
→ 4×3 数字格式校验
→ 连续 3 帧一致后确认
```

相机分辨率按角色独立配置：

```text
main 默认 1280×720@30
qr   默认 1920×1080@30
```

扫码相机已经使用原生 MJPEG 1080P，避免在发布前重新编码。二维码 `upscale`
默认改为 `1.0`，因为 1080P 本身已提供足够像素；只有二维码在画面中很小时
才临时提高到 `1.5` 或 `2.0`。

Ubuntu 22.04 的 `python3-opencv 4.5.4` 没有链接 QUIRC，`detectAndDecode`
不能解出文字；但 `detectMulti` 仍能定位二维码。因此 OpenCV 在这里负责定位、
透视和局部 CLAHE，文字仍由 zxing-cpp 解码。

`qr_node` 参数：

| 参数 | 默认值 | 含义 |
|---|---:|---|
| `use_zxing` | `true` | 使用 zxing-cpp 解文字 |
| `use_opencv` | `true` | 使用 OpenCV 定位四角 |
| `perspective_fallback` | `true` | zxing 直接失败时，透视拉正后再解码 |
| `adaptive_variants` | `true` | 在连续失败时尝试全帧 CLAHE/自适应阈值/Otsu |
| `adaptive_every` | `4` | 每连续失败 4 次运行一次全帧增强 |
| `roi` | 空 | 归一化 `x0,y0,x1,y1`；空表示全画面 |
| `process_hz` | `8.0` | 未确认任务码时的最高扫描频率 |

全帧增强采用限频策略，正常帧只跑快速候选；只有连续失败到阈值时才运行。
现场若 CPU 充裕且二维码始终很难识别，可把 `adaptive_every` 调成 `1`。

逆光时如果相机位置固定，可以把 `roi` 设成二维码所在区域，例如
`0.25,0.20,0.75,0.80`，以减少窗户高光干扰和不必要的计算。

### 扫码相机曝光

扫码相机默认使用 `exposure=160、gain=1、gamma=100`，由
`~/bin/apply_cam_params.sh` 写入。现场曝光配置保存在：

```text
~/.config/r1_vision/camera_exposure.env
```

该文件存在时优先于脚本默认值。进入新场地后，把二维码放在计划工作距离，
运行曝光扫描并应用最佳值：

```bash
python3 ~/tools/qr_exposure_tune.py --samples 3 --apply-best
```

只测试、不保存时省略 `--apply-best`，工具会在结束时恢复原参数。

`resolve_cams.sh` 不再用固定 `/dev/videoN` 猜测缺失相机。主相机未接入时
只报告缺失，不会把扫码相机的另一个 video 节点误当主相机。

| 话题 | 类型 | QoS | 发布者 | 订阅者 |
|------|------|-----|--------|--------|
| `/r1/camera/main/image/compressed` | `sensor_msgs/CompressedImage` | BEST_EFFORT depth 2 | camera | stream, (board 不用) |
| `/r1/camera/qr/image/compressed` | 同上 | 同上 | camera | qr, stream |
| `/r1/camera/{main,qr}/status` | `r1_interfaces/CameraStatus` | RELIABLE depth 10 | camera | stream, watchdog |
| `/r1/task_code` | `r1_interfaces/TaskCode` | RELIABLE depth 10 | qr | board, stream |
| `/r1/task_progress` | `r1_interfaces/TaskProgress` | RELIABLE depth 10 | 控制端 | board |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | RELIABLE | watchdog | — |

**QoS 为什么是 BEST_EFFORT**：图像流宁可丢帧也不能积压，`depth=2` 保证只保留
最新两帧。RELIABLE + depth 10 会在订阅者卡顿时把队列填满，导致延迟越来越大。

---

## 四、数据流

```
                    ┌──────────────┐
  /dev/video13 ────►│              │──► /r1/camera/main/image/compressed ──► stream_node ──► :8090 /stream
  (主相机, Hub)      │ camera_node  │
  /dev/video11 ────►│  (唯一所有者) │──► /r1/camera/qr/image/compressed ──► qr_node ──► /r1/task_code ──┬──► board_node ──► HDMI 5"
  (扫码, 直连)       │              │                                                    │              └──► stream_node ──► :8090 /qr/result
                    └──────────────┘──► /r1/camera/*/status ──► watchdog_node ──► /diagnostics
                                                              └──► stream_node ──► :8090 /stats
```

---

## 五、构建

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build --symlink-install          # 全量
colcon build --packages-select r1_qr    # 单包（约 1.5s）
source install/setup.bash
```

改了 `.msg` 后必须重编 `r1_interfaces`，且**依赖它的包也要重编**（消息类型变了）：

```bash
colcon build --packages-select r1_interfaces r1_camera r1_qr r1_stream r1_board r1_watchdog
```

---

## 六、运行

```bash
# 单个节点前台跑（调试用）
~/ros2_ws/bin/ros2_run.sh r1_camera camera_node
~/ros2_ws/bin/ros2_run.sh r1_qr qr_node
~/ros2_ws/bin/ros2_run.sh r1_board board_node --target hdmi

# 看板的一次性查询（不开窗口）
~/ros2_ws/bin/ros2_run.sh r1_board board_node --report
~/ros2_ws/bin/ros2_run.sh r1_board board_node --geometry-only
```

> **`ros2_run.sh` 里不能加 `set -u`**：ROS 的 `setup.bash` 会引用未定义的
> `AMENT_TRACE_SETUP_FILES`，开 `-u` 会直接 `unbound variable` 退出（status=1）。

---

## 七、systemd 服务

5 个单元，全部 `enabled`（开机自启）：

| 单元 | 启动内容 | Restart |
|------|---------|---------|
| `r1-camera.service` | `camera_node` | on-failure / 5s |
| `r1-qr.service` | `qr_node`（`Wants=r1-camera`） | on-failure / 5s |
| `r1-stream.service` | `stream_node`（`Wants=r1-camera`） | on-failure / 5s |
| `r1-watchdog.service` | `watchdog_node` | always / 10s |
| `r1-board.service` | `start_board.sh` → `board_node`（`Requires=graphical.target`） | on-failure / 8s |

依赖用 **`Wants=` 不用 `Requires=`**：相机重启不该把识别节点一起拉下去 ——
`qr_node` 有锁存（`/dev/shm/r1_task_latch.json`），重启会重新等 3 次确认。

```bash
sudo systemctl status r1-camera r1-qr r1-stream r1-watchdog r1-board
sudo journalctl -u r1-qr -f
```

看板日志**不在 journald**，在 `/home/youyeetoo/logs/qr_board.log`
（GTK 程序输出重定向过去了）；启动器自己的日志在 `logs/board_start.log`。

---

## 八、必须知道的坑

1. **`msg.data = bytes` 会慢 1230 倍**。rclpy 对 `bytes` 走逐元素 C 序列化，
   100KB 一帧要 **16.02ms**（≈6.25MB/s）；换成 `array.array('B', raw)` 只要
   **0.013ms**。`camera_node._on_sample()` 里必须用 array，否则两路相机
   采集率会从 29.5fps 崩到 2.9fps（回调被阻塞）。
2. **GStreamer 必须先 `Gst.init()`**。不初始化直接 `parse_launch` 会打
   `gst_is_initialized ()` 断言然后**段错误**（不可捕获）。`_ensure_gst()` 幂等。
3. **发布要放在 GStreamer 回调里**，不能开 60Hz 定时器轮询「有新帧就发」——
   两次 tick 之间到 2 帧会跳过 1 帧，实测只有 26.4Hz。
4. **`rclpy.init()` 默认接管 SIGTERM**，它的处理器只调 `rclpy.shutdown()`，
   而 `board_node` 阻塞在 C 的 `Gtk.main()` 里 → 信号被吞，`kill -TERM` 杀不掉。
   必须 `signal_handler_options=SignalHandlerOptions.NO` + 自装信号处理器
   （`GLib.idle_add(Gtk.main_quit)`）。
5. **退出顺序**：`worker.stop()` → `executor.shutdown()` → `join` →
   `destroy_node()` → `rclpy.shutdown()`。顺序错会
   `terminate called without an active exception` + `Aborted`。
6. **看板不能重写渲染逻辑**。`board_node` 通过 `qb.QrScanWorker = lambda _args: worker`
   替换数据源，然后调旧版 `qb.main()` —— 排版/逐位着色/12mm 合规来自已过
   18 状态穷举验收的 `src/qr_board_v4.py`，重写等于把硬判分项重新引入风险。
7. **`qb.main()` 签名是 `def main():` 不接受参数**，要临时替换 `sys.argv` 再调。
8. **双屏布局要循环施加**。`~/.config/monitors.xml` 的 `monitorspec` 字段
   （vendor/product/serial/rate）必须与 Mutter 的权威值逐字一致，否则整份配置
   被丢弃、回退成「两屏镜像到 +0+0」，看板就画错屏。`start_board.sh` 里
   **连续 3 次检查都稳定**才继续，不能发一次 `xrandr` 就认为好了。
9. **`start_board.sh` 的路径基准**：脚本在 `<ws>/bin/`，`_WS` = 上一级，
   `_R1` = 上两级。日志必须落 `$_R1/logs/`，误写 `$_WS/logs/` 会静默失败。
10. **杀进程不要用 `pkill -f`**。它会匹配到调用者自己的 `bash -c`，表现为
    SSH 直接断开（`connection lost mid-flight`）。用遍历 `/proc/<pid>/cmdline`、
    只杀 `basename(argv[0]).startswith('python')` 的脚本，且要跳过自身 pid。

---

## 九、与改造前的接口兼容

`stream_node` 把 topic 重新包装成**与旧 `dual_stream.py` 逐字相同**的 HTTP 端点：

```
/  /index.html  /qr  /both
/stream  /qr/stream  /snapshot  /qr/snapshot
/raw_snapshot  /qr/raw_snapshot
/stats  /qr/result  /qr/scan
```

所以 PC 上位机（`vision_page.py` 用 urllib 拉 MJPEG）和浏览器 `<img src>` **零改动**。

> 顺带修掉一个旧坑：改造前页面模板里 `{fps} · 0 帧` 是**服务端硬编码占位**
> （`{fps}` 取构造参数，恒为字面 "30fps"），只有前端 JS 成功 fetch `/stats`
> 才改写，而 JS 的 `catch(e) {}` 静默吞异常 → 看起来「帧率一直是 0」。
> 本版把真实 `frames` 直接渲染进 HTML。

---

## 十、验收清单

改完任何节点后至少跑这些：

```bash
# 1. 帧率零丢帧（应两路各 ~29.6Hz）
ros2 topic hz /r1/camera/main/image/compressed
ros2 topic hz /r1/camera/qr/image/compressed

# 2. 状态
ros2 topic echo /r1/camera/main/status --once

# 3. 看板 18 状态穷举（12mm 合规 + 逐位着色 + 只有两态）
python3 ~/tools/check_all_states_v4.py

# 4. 看板 12mm 独立复核（不信程序自报，量截图像素）
python3 /tmp/grab_hdmi.py /tmp/b.png && python3 /tmp/check_board_mm.py /tmp/b.png

# 5. 整机重启后重验：5 服务 active/enabled、屏幕 1024x600+1024+0、
#    相机参数被写回、/dev/shm 锁存被清空
```

---

## 十一、历史

- 2026-10-17：从 `dual_stream.py` + `qr_board_v4.py` + `watch_cams.py` 拆成 6 包，
  5 个 systemd 单元接管开机自启，旧 `dualstream` / `dualstream-watch` 已
  `disable --now`（保留 unit 文件与源码作为回退点，在 `archive/` 与 `src/`）。
- 旧实现仍可用：`sudo systemctl start dualstream`（disabled，只能人工起）。

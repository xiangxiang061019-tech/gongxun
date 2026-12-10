# 三圆环工位识别结果（r1_vision → 上位机 / 控制端）
#
# ★ 为什么单独一条消息而不是塞进 MaterialDetection：
#   两者是**不同工位、不同时刻**的事：物料是「台面上有几件、什么颜色」，
#   三圆环是「工位在画面里偏了多少毫米/多少度」。混在一条消息里会让
#   「物料没认出来」连带把「圆环稳定了」也一起写空，下游没法区分。
#
# ★ 为什么有 calibrated 字段：
#   参考工程把「参考圆心 + 像素→毫米 2x2 仿射」写死在配置里，那是**那台相机**
#   的标定结果。本机的中心标定必须现场重做 —— 在那之前 error_*_mm 一律为 0
#   且 calibrated=false。**上层必须先用 calibrated 判断毫米值能不能用**：
#   把 0 当成「已经对齐」是这套消息最容易犯的错。
std_msgs/Header header

# 相机名，恒为 'main'（俯视工作台）
string camera

# ── 状态位 ───────────────────────────────────────────────────────────
bool detected            # 这一帧找到满足几何约束的三个靶
bool stable              # 连续 N 帧圆心抖动在门槛内
bool calibrated          # error_x_mm/error_y_mm/position_error_mm 是否有效

# ── 几何 ─────────────────────────────────────────────────────────────
float32 confidence       # 识别置信度 0..1（共线/透视/支持数/分档的综合分）
RingObs[] rings          # 恰好 3 个：ring1 / ring2(中间) / ring3，按 X 排序
float32 station_yaw_deg  # 三靶连线方向（度，图像坐标系；标定后是工位角）
float32 angle_error_deg  # 相对参考角的偏差（度，已归一化到 ±180）

# ── 毫米误差（calibrated=false 时无意义）──────────────────────────────
float32 error_x_mm       # 中间靶相对参考位置在工位面的 x 偏差
float32 error_y_mm       # 同上，y 偏差
float32 position_error_mm  # 三个靶里最大的偏差模长（验收用这个）

# ── 质量指标（现场调参用）────────────────────────────────────────────
float32 affine_residual  # 局部仿射模型残差，> 最大门限即判本帧不合格
float32 perspective_ratio  # 三环间距比 s12/s23，应接近 1
bool within_tolerance    # stable 且位置/角度都在验收精度内
float32 process_ms       # 本帧检测耗时
string scope             # full / roi / full_fallback
string detail            # 中文状态说明（给界面直接显示，不用二次翻译）

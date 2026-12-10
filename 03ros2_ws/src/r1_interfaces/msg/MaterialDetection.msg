# 一帧物料检测结果
#
# 这是「相机会看到什么」的完整答复：某一帧里找到几个物料、各是什么颜色、
# 在画面的哪个位置。上层（看板、决策、以后接的机械臂）只订阅这个就够。
#
# 为什么保留 detected 与 materials 两套信息：
#   · detected=false + count=0 → 视野里确实没东西（相机正常、算法正常）
#   · detected=false + error!='' → 这一帧没算成（不能当成「没东西」）
# 上层必须能区分这两种，否则会把「算法失败」误判成「转盘空」而上报空位。

std_msgs/Header header

# 来源相机名（目前恒为 'main'；预留 'qr' 以便扫码相机兼职近距识别）
string camera

# 检出并成功定色的物料列表
#
# 列表中的每件带自己的 stable / stable_frames / age_s：稳定判定是**逐件**
# 做的，一件偶发假目标不会把其它物料的确认帧数清零（整帧签名判定踩过这个
# 坑 —— 实测画面里静止四件物料永远到不了 stable=true）。
Material[] materials

# materials 的长度（冗余字段，省得订阅端每次取 len，也便于 ros2 topic echo 直读）
uint8 count

# 本帧是否产出了可采信结果（false 时看 error）
bool detected

# **全部**物料是否都已逐件确认。等价于 `all(m.stable for m in materials)`，
# 且 count>0。上层做「整盘可以开始搬」这类判断时用这个；
# 只看某一件时用 materials[i].stable。
bool stable

# 本帧已确认物料数 / 总检出数。上层可直接比较两个数是否相等。
uint8 stable_count

# 检出但颜色判不出的圆盘数。>0 说明画面里有东西，但打光/色卡需要调。
uint8 unknown_count

# 本帧结果里最「新鲜」的那件的保持时长（秒）。逐件 age_s 在 materials 里。
float32 age_s

# 本帧从收到图像到算完耗时的毫秒数（含 JPEG 解码）
float32 process_ms

# 空心捕获：本帧处理失败的原因（空串表示成功）
string error

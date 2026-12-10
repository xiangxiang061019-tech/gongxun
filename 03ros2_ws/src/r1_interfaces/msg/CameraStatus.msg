# 单路相机健康状态（camera_node 周期性发布）
#
# 设计意图：把「设备节点漂移」「帧停滞」「相机被占用」这三类历史顽疾
# 统一成一条可被 watchdog 与看板同时消费的状态消息，避免各自重复探测。

std_msgs/Header header

string name             # 'main' | 'qr'
string device           # 实际打开的 /dev/videoN（解析后的真实节点，不是 by-path 模板）
string resolution       # '1280x720'
int32  target_fps       # 期望帧率
float32 actual_fps      # 实测帧率（滑动窗口）
uint64 frames           # 累计帧数（单调递增，用于判断停滞）
bool   has_frame        # 是否至少出过一帧
bool   stalled          # 帧号在 STALL 判定窗口内未增长
string error            # 空串表示正常；非空为人可读原因
string by_path          # 用于重解析的 by-path 稳定标识

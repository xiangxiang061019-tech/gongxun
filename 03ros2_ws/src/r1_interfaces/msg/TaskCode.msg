# 任务码（四组三位数，命题定义）
#
# 命题原文：第一组=第一批颜色与搬运顺序；第二组=第一批在粗加工区和暂存区的放置位置；
# 第三组=第二批颜色与搬运顺序；第四组=第二批在粗加工区的放置位置。
# 颜色编号：红1 黄2 蓝3 绿4 黑5 浅蓝6。
#
# 注意：group2/group4 是「位号」，不是颜色编号 —— 它们与 group1/group3 按位一一对应。

std_msgs/Header header

string text                 # 完整原码，如 '156+123+516+231'；空串表示当前无码
uint8[] group1              # 长度 3，颜色编号 1..6
uint8[] group2              # 长度 3，位号（现场为 1..3）
uint8[] group3              # 长度 3，颜色编号 1..6
uint8[] group4              # 长度 3，位号
bool   confirmed            # 是否已通过连续 N 次一致性投票
bool   latched              # 是否为锁存值（推流重启/相机丢失后仍显示上次确认的码）
string decoder              # 'zxing' | 'opencv' | 'quirc' | ''
float32 decode_ms           # 最近一次成功解码耗时
uint64 scans                # 累计尝试次数
uint64 hits                 # 累计命中次数
float32 age_s               # 距最近一次成功识别的时间（秒）；无码时为 -1

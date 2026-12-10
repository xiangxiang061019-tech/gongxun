# 单个物料检测结果（颜色 + 图像位置）
#
# 色号与命题一致：红色1、黄色2、蓝色3、绿色4、黑色5、浅蓝6。
# 0 表示「检出轮廓但颜色判不出」，绝不用于正常结果 —— 让调用方
# 显式看到「有东西但不知道是什么」，比猜一个色号安全。

uint8 COLOR_UNKNOWN=0
uint8 COLOR_RED=1
uint8 COLOR_YELLOW=2
uint8 COLOR_BLUE=3
uint8 COLOR_GREEN=4
uint8 COLOR_BLACK=5
uint8 COLOR_LIGHT_BLUE=6

# 色号（1..6）与英文名（red/yellow/blue/green/black/light_blue）
uint8 color_id
string color_name

# 轮廓中心，**已换算回原始图像素**（不是处理缩放后的坐标）
float32 center_x
float32 center_y

# 轮廓面积（原始像素）
float32 area_px

# 相对参考点的方位角，度，图像坐标系（右为 0°，顺时针为正）。
# 参考点优先取转盘圆心；没有转盘结果时取图像中心。
# 用于让上层算出「哪个物料在哪个方位」，进而规划抓取顺序。
float32 angle_deg

# 命中的抓取区名（left/right/down），未标定或不在任何区内为空串
string slot

# 颜色判定的裕度 0..1：1 表示像素在 HSV 区间正中心，0 表示贴在边界上。
# 反光、阴影边缘会给出低裕度，上层可据此要求「多帧裕度都高」再采信。
float32 color_margin

# 物料顶面圆的半径（原始像素）。抓取规划需要它来估算夹爪开口与对中误差。
# 检测路线是「Hough 找圆 → 圆盘内统计」，所以半径是原生输出，不是反算的。
float32 radius

# 圆盘内的色度 S*V/255 均值。低色度（<45）判黑，背景/白纸/金属只有 8-20。
# 上层若要区分「真黑物料」与「暗背景」，看这个比看 V 可靠。
float32 chroma

# 这件物料是否已连续多帧被稳定看到（逐件判定，不受同帧其它假目标影响）。
# 上层应当只对 stable=true 的物料做抓取决策：单帧检出的目标受反光/抖动
# 影响大，参考工程也是靠连续帧确认才发送。
bool stable

# 该件已连续被看到的帧数（stable=true 时 >= 节点参数 confirm_need）
uint8 stable_frames

# 该件已经保持静止的秒数（从第一次出现在当前位置算起）
float32 age_s

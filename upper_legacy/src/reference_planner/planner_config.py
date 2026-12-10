"""上位机可调参数集中表。

协议字段、动作码和诊断编号属于通信契约，继续由各自的协议模块维护；
本文件只保存地图、规划、界面和串口运行中需要调试的默认值。
"""


#============================== 地图与底盘参数 ==============================
MAP_WIDTH_MM                  = 2400       # 比赛场地宽度，单位 mm；地图坐标范围为 0 到该值
MAP_HEIGHT_MM                 = 2400       # 比赛场地高度，单位 mm；地图坐标范围为 0 到该值
MAP_GRID_MM = 25
MAP_ROBOT_WIDTH_MM = 300
MAP_ROBOT_LENGTH_MM = 300
MAP_SAFETY_MARGIN_MM          = 20
MAP_CHANNEL_WIDTH_MM          = 400        # 中央通道宽度，单位 mm；用于显示和通道闭合判定
MAP_CHANNEL_CLOSURE_LENGTH_MM = 300        # 鼠标封闭通道的长度，单位 mm；用于生成临时障碍
MAP_STORAGE_KEEP_OUT_RECT_MM   = (910.0, 2250.0, 1490.0, 2400.0)  # 暂存区实体长条禁行范围，单位 mm；动作停靠点位于其外侧


#============================== 任务路径参数 ================================
MISSION_APPROACH_DISTANCE_MM                   = 100.0  # 普通动作靠近点距离，单位 mm；长直线路段保留靠近点
MISSION_STORAGE_APPROACH_DISTANCE_MM           = 200.0  # 暂存动作靠近点距离，单位 mm；暂存区空间较窄时使用
MISSION_STORAGE_SECOND_ACCEPTANCE_MM            = 10     # 第二批暂存到位容差，单位 mm；需要更精确对准时使用
MISSION_STORAGE_SECOND_MIN_TIMEOUT_MS           = 12000  # 第二批暂存最短超时，单位 ms；包含原地转向和横移
MISSION_MIN_APPROACH_LEG_MM                     = 450.0  # 插入靠近点的最短路径长度，单位 mm；短路径不额外插点
MISSION_QR_SHORT_LATERAL_MERGE_MM              = 160.0  # 二维码入口可并入前段斜线的短修正长度，单位 mm；仅在连续路径安全时使用
MISSION_QR_MAX_LATERAL_MM                     = 200.0  # 扫码前允许保留车头的最大侧移，单位mm；长绕行优先沿行驶轴线转向
MISSION_QR_TURN_SEARCH_STEP_MM                = 20.0   # 长横移起点转身受阻时沿原通道搜索安全转向位置的步长，单位mm
MISSION_QR_TRANSIT_TURN_ACCEPTANCE_MM         = 10     # 新增扫码通行转向的径向位置容差，单位mm；计入完整旋转实体扫掠
MISSION_QR_DETOUR_TURN_COST_MM               = 250.0  # 扫码绕行候选每个折角的等效距离代价，单位mm；优先长直线与可圆角通道
MISSION_QR_DETOUR_LANE_OFFSETS_MM            = (0, -50, 50, -100, 100)  # 扫码绕行侧通道相对锚点的候选偏移，单位mm；每段遵守完整封路
MISSION_LATERAL_DIRECTION_RATIO              = 0.707  # 侧向主导平移的停车/限速门槛，约sin45°；前向主导斜线不套横移包络，与固件一致
MISSION_LATERAL_STOP_ACCEPTANCE_MM           = 10     # 全程保留横移的停车位置容差上限，单位mm；不连续放行到后续直行
MISSION_PASS_THROUGH_ACCEPTANCE_MM             = 100    # 通过点位置容差，单位 mm；只用于连续通行点
MISSION_STORAGE_PASS_THROUGH_ACCEPTANCE_MM    = 50     # 暂存进场连续点容差，单位 mm；抑制入口漂移过冲
MISSION_STORAGE_TRANSIT_Y_OFFSET_MM             = 50.0  # 暂存横向通行线相对动作点的期望偏移，单位 mm；用于保留可调余量
MISSION_STORAGE_TRANSIT_CLEARANCE_MM            = 25.0  # 暂存横向通行线到暂存长条的最小实测安全距离，单位 mm
MISSION_STORAGE_TRANSIT_BODY_HALF_LENGTH_MM = 170.0
MISSION_STORAGE_TURN_ACCEPTANCE_MM            = 25     # 暂存转弯点位置容差，单位 mm；原地转弯前先精确对齐
MISSION_SMALL_TURN_DEADBAND_DEG                = 20.0  # 小角度转向死区，单位 deg；小修正交给平移完成
MISSION_QR_STOP_ACCEPTANCE_MM                  = 10     # 扫码独立停车每轴容差，单位 mm；固件也收紧旧路线扫码点
MISSION_CORNER_APPROACH_CORRECT_MAX_MM         = 14.0   # 远端直线移动纠偏的横偏上限，单位mm；固件同名预算同步，入弯门槛仍单独确认
MISSION_CORNER_APPROACH_TRACK_RESERVE_MM       = 10.0   # 圆角接近线横偏余量，单位 mm；与固件低速纠偏触发阈值同步
MISSION_CORNER_APPROACH_YAW_RESERVE_DEG        = 2.0    # 圆角接近线航向误差，单位 deg；与固件恢复前进门槛同步
MISSION_STOP_ACCEPTANCE_MM                     = 40     # 停靠动作位置容差，单位 mm；用于最终动作点确认


#============================== 原料区末段横移进场 ================================
MISSION_RAW_SIDE_CORRIDOR_X_MM       = 2110.0
MISSION_RAW_ENTRY_LATERAL_MM         = 70.0   # 作业点前待靠点到原料点的横移距离，单位mm；两批共用
MISSION_RAW_ENTRY_TRANSITION_MM      = 160.0   # 侧通道向待靠点过渡的纵向余长，单位mm；保持工作航向平移
MISSION_RAW_ENTRY_ACCEPTANCE_MM      = 10      # 横移前及最终原料动作点停车容差，单位mm
MISSION_RAW_CORNER_PRESTEER_MS       = 650.0   # 右下角进入原料通道前的转向准备时间，单位ms；与固件同步
MISSION_RAW_CORNER_PRESTEER_MAX_MM   = 140.0   # 右下角转向准备最远距离，单位mm；按完整车身扫掠校验
MISSION_RAW_CORNER_PRESTEER_YAW_DEG  = 8.0     # 右下角切点前车头预转上限，单位deg；其他圆角沿用通用预算

#============================== 原料区抓取完成后的横移离场 ================================
MISSION_RAW_DEPARTURE_DISTANCE_MM   = 100.0  # 向场内横移的距离，单位 mm；两批原料完成后保持作业航向，地图 X 减少该值后才允许转向
MISSION_RAW_DEPARTURE_ACCEPTANCE_MM = 10     # 横移离场点的位置容差，单位 mm；停稳后交给后续路线，避免普通经过点容差提前跳过横移


#============================== 粗加工入口独立转向 ================================
MISSION_ROUGH_ENTRY_TURN_ENABLE        = True  # 两批粗加工末端短平移前是否使用独立位置转向；False 恢复原动作组织供对比
MISSION_ROUGH_ENTRY_TURN_ACCEPTANCE_MM = 10

#============================== 作业入口移动旋转 ================================
MISSION_ENTRY_ROTATE_ENABLE             = False  # 入口移动旋转试验开关；默认到安全点再快速转向，差异响应模型显示更快且避免粗加工旋转贴近禁行块
MISSION_RAW_ENTRY_TURN_ACCEPTANCE_MM     = 10     # 原料入口到点转向的径向容差，单位mm；完整转身外廓受右侧禁行块约束，预备移到转向完成后
MISSION_ENTRY_ROTATE_LENGTHS_MM         = (300,260,220,200,160,140,120)  # 入口旋转候选长度，单位mm；从前方直线内切出，不跨前一圆角或停车
MISSION_ENTRY_ROTATE_EXIT_MM            = 25.0   # 终点残速收敛最大前移，单位mm；与固件一致，后续工作航向平移保留
MISSION_ENTRY_ROTATE_HANDOFF_MM         = 30.0   # 移动旋转后至机械预备点的平移余长，单位mm；先确认工作航向再准备
MISSION_ENTRY_ROTATE_START_ACCEPT_MM    = 5      # 旋转起点交接径向容差，单位mm；非零末速交接，计入扫掠预算
MISSION_ENTRY_ROTATE_YAW_ENVELOPE_DEG   = 10.0   # 规划时检查名义车头±航向误差，单位deg；不能侵入实体


#============================== 二维码后已验证圆角：保留专用几何入口 ================================
MISSION_QR_RAW_PIVOT_ENABLE               = True   # 仅替换扫码后第一批原料前的右弯，False恢复原动作
MISSION_QR_RAW_PIVOT_RADIUS_MM            = 240.0  # 圆角半径，单位mm；较280后移入口40mm并增加名义实体间距，下位机同步
MISSION_QR_RAW_PIVOT_LANE_SHIFT_MM        = 40.0   # 北向接近线向东偏移，单位mm；转弯进入通道中部
MISSION_QR_RAW_PIVOT_ROW_SHIFT_MM         = 45.0   # 圆角出口相对原东向线向北偏移，单位mm
MISSION_QR_RAW_PIVOT_TRACK_ERROR_MM       = 25.0   # 圆角航点接收容差，单位mm；对应下位机减速纠偏软门槛，不再膨胀生成范围
MISSION_QR_RAW_PIVOT_HARD_ERROR_MM        = 90.0   # 下位机严重脱轨边界的兼容对照，单位mm；不再用于生成时障碍隔离
MISSION_QR_RAW_PIVOT_BODY_MARGIN_MM       = 5.0    # 下位机固定实体保护余量的兼容对照，单位mm；不再叠加至上位机生成判断
MISSION_CORNER_PRESTEER_YAW_DEG          = 4.0    # 名义切点前的预转航向范围，单位deg；与固件同步
MISSION_CORNER_PRESTEER_MAX_MM           = 80.0   # 圆角前车头渐进预转的最远距离，单位mm；与固件同步，平移仍沿原接近线
MISSION_QR_RAW_PIVOT_YAW_ENVELOPE_DEG     = 10.0   # 下位机航向前瞻预算的兼容对照，单位deg；不再用于生成时航向膨胀
MISSION_QR_RAW_PIVOT_EXIT_LIMIT_MM        = 300.0  # 出口向东前移检查范围，单位mm；允许运动中完成航向收敛，下位机同步
MISSION_QR_RAW_PIVOT_SAMPLE_DEG           = 0.25   # 圆角实体扫掠采样步长，单位deg；补偿半步角点位移以免漏检采样间的碰撞
MISSION_QR_RAW_PIVOT_SAMPLE_MM            = 2.0    # 接近、出口及合流采样步长，单位mm；计入半步补偿
MISSION_QR_RAW_PIVOT_CLEARANCE_MM         = 0.0    # 扫码圆角允许进入原30mm地图余量，实体禁行区仍保留
MISSION_QR_RAW_PIVOT_OBSTACLE_DIAMETER_MM = 50.0   # 红色封路中心的圆形实物直径，单位mm；局部转身/圆角扫掠共用，普通路线仍整通道绕行

#============================== 区域调试逼近点 ================================
# 兼容既有 DEBUG 名称：AREA,...,GO 与正式任务动作点共用这些实测坐标，图纸圆环中心不改。
# 每次实测只改一个坐标/航向，确认连续多次稳定后再保存；下位机 mission_config.h 需同步。
MISSION_DEBUG_ROUGH_APPROACH_POINTS_MM = ((300.0,1050.0),(300.0,1200.0),(300.0,1350.0))
MISSION_DEBUG_ROUGH_APPROACH_YAW_DEG = -90.0      # 粗加工逼近航向，单位 deg；进入圆环视觉前使用
MISSION_ROUGH_RING2_REBASE_POINT_MM = MISSION_DEBUG_ROUGH_APPROACH_POINTS_MM[1]
MISSION_ROUGH_RING2_REBASE_YAW_DEG = MISSION_DEBUG_ROUGH_APPROACH_YAW_DEG
MISSION_DEBUG_STORAGE_APPROACH_POINTS_MM = (      # 暂存圆环 1/2/3 的底盘逼近点，单位 mm；实测微调
    (1040.0, 2020.0), (1190.0, 2070.0), (1340.0, 2020.0),
)
MISSION_DEBUG_STORAGE_APPROACH_YAW_DEG = 180.0    # 暂存逼近航向，单位 deg；进入圆环视觉前使用
MISSION_STORAGE_RING2_REBASE_POINT_MM = MISSION_DEBUG_STORAGE_APPROACH_POINTS_MM[1]
MISSION_STORAGE_RING2_REBASE_YAW_DEG = MISSION_DEBUG_STORAGE_APPROACH_YAW_DEG
MISSION_DEBUG_RAW_APPROACH_POINT_MM = (2110.0, 1155.0)  # 原料区底盘逼近点，单位 mm；实测微调
MISSION_DEBUG_RAW_APPROACH_YAW_DEG = 90.0         # 原料区逼近航向，单位 deg；进入原料视觉前使用
MISSION_DEBUG_QR_APPROACH_POINT_MM = (1150.0,340.0)
MISSION_DEBUG_QR_APPROACH_YAW_DEG = 0.0           # 二维码区逼近航向，单位 deg；扫码前使用

#============================== 通道基准点与区域等待位 ================================
# 三处通道锚点供点位测试和正式路线按需参考；仅在通道安全时插入，封闭或不安全时回退。
MISSION_DEBUG_NAVIGATION_POINTS = {
    "CENTER":     ((1190.0, 1190.0), 0.0),    # 中央通道中心点，单位 mm/deg；实测微调
    "LEFT_TURN":  ((300.0, 1950.0), -90.0),  # 进入暂存区的左上拐点，单位 mm/deg；粗加工离场可保持车头并倒车
    "RIGHT_TURN": ((2000.0, 1950.0), 90.0),   # 进入暂存区的右上拐点，单位 mm/deg；实测微调
}
MISSION_DEBUG_AREA_WAITING_POINTS = {
    # 等待位固定使用环 2 的实测逼近点，避免与上面的区域逼近参数脱节。
    "ROUGH":   (MISSION_DEBUG_ROUGH_APPROACH_POINTS_MM[1], MISSION_DEBUG_ROUGH_APPROACH_YAW_DEG, 2),
    "STORAGE": (MISSION_DEBUG_STORAGE_APPROACH_POINTS_MM[1], MISSION_DEBUG_STORAGE_APPROACH_YAW_DEG, 2),
    # 原料区等待位：到位后执行原料识别预备姿态，不启动抓取批次。
    "RAW":     (MISSION_DEBUG_RAW_APPROACH_POINT_MM, MISSION_DEBUG_RAW_APPROACH_YAW_DEG, 0),
    # 二维码区当前只有导航等待位；到位后可单独发送二维码任务。
    "QR":      (MISSION_DEBUG_QR_APPROACH_POINT_MM, MISSION_DEBUG_QR_APPROACH_YAW_DEG, 0),
}


#============================== A* 路径简化参数 ==============================
PLANNER_SHORT_TRANSLATION_MM = 100.0  # 短平移距离，单位 mm；仅短段保持已有车头朝向，长段先转到行驶轴线
PLANNER_SHORT_JUNCTION_MM    = 60.0   # 可删除的小拐点长度，单位 mm；仅在连续直线安全时合并
PLANNER_SAFETY_SAMPLE_MM     = 25.0   # 连续线段采样间隔，单位 mm；用于验证快捷线不穿越障碍


#============================== 界面显示参数 ================================
GUI_CANVAS_SIZE              = 760    # 地图画布边长，单位 px；影响显示比例而不改变地图坐标
GUI_GRID_LABEL_STEP_MM       = 400    # 网格坐标标注间隔，单位 mm；仅影响界面刻度
GUI_MAX_LOG_LINES            = 1000   # 界面最多显示日志行数，单位行；保存导出本次会话全部历史，不受此值限制
GUI_ROUTE_ARROW_SPACING_PX   = 95.0   # 路径方向箭头间隔，单位 px；仅影响绘图密度
GUI_ROUTE_ARROW_LENGTH_PX    = 24.0   # 路径方向箭头长度，单位 px；仅影响绘图尺寸
GUI_DEFAULT_PORT = "COM12"
GUI_DEFAULT_BAUDRATE         = 460800 # 默认串口波特率，单位 bit/s；必须与下位机 USART1 一致
GUI_DEFAULT_ROUTE_ID          = "1"    # 默认路线编号；用于路线传输和状态查询
GUI_WINDOW_GEOMETRY          = "1280x900"  # 主窗口初始尺寸，单位 px；仅影响界面布局
GUI_WINDOW_MIN_WIDTH         = 1120   # 主窗口最小宽度，单位 px；防止控件被压缩
GUI_WINDOW_MIN_HEIGHT        = 780    # 主窗口最小高度，单位 px；防止日志区不可见
GUI_TASK_ROUTE_COLORS        = (             # 任务阶段绘图颜色；仅影响界面显示
    "#d62728", "#ff8c00", "#2ca02c", "#9467bd",
    "#17becf", "#8c564b", "#e377c2", "#1f77b4",
    "#bcbd22", "#7f7f7f", "#003f5c", "#a23b72",
    "#2f6690", "#f77f00", "#386641", "#6a4c93",
)


#============================== 串口运行参数 ================================
SERIAL_ROUTE_INTER_FRAME_DELAY_S = 0.02  # 路线帧发送间隔，单位 s；为下位机接收队列留出处理时间
SERIAL_ROUTE_COMMIT_TIMEOUT_S    = 3.0   # 完整路线发送后等待提交 ACK 的上限，单位 s；超时只报告下发失败，不自动启动或重发
SERIAL_MAX_LOG_LINE_BYTES        = 4096  # 单行日志最大长度，单位 byte；防止异常输入占满缓存



#============================== 正式路线通行圆角 ==============================
MISSION_TRANSIT_CORNER_ENABLE           = True                                              # 普通通行90度圆角总开关；不影响独立扫码稳定弯开关
MISSION_TRANSIT_CORNER_TRACK_RESERVE_MM = 20.0                                              # 新通行圆角差异响应的横向扫掠余量，单位mm；覆盖圆角和出口修正，不改变固件25/90mm保护
MISSION_TRANSIT_CORNER_YAW_RESERVE_DEG  = 20.0                                              # 新通行圆角动态航向扫掠范围，单位deg；包含10度指令前瞻与反馈滞后，不作用于扫码稳定弯
MISSION_TRANSIT_CORNER_BOUNDARY_RESERVE_MM = MISSION_QR_RAW_PIVOT_HARD_ERROR_MM                                           # 通行圆角场界位置余量，单位mm；覆盖固件严重脱轨门槛内的偏差，另加完整车身旋转外廓、实体保护及采样余量
MISSION_TRANSIT_CORNER_RADII_MM         = (240, 220, 200, 180, 160, 140, 120)               # 可用半径候选，单位mm；与虚拟顶点偏移联合比较实际入口，空间不足保留停车转向
MISSION_CORNER_MIN_APPROACH_MM          = 60.0                                              # 入口前最小直行余长，单位mm；包含18mm起转提前
MISSION_CORNER_HANDOFF_RESERVE_MM       = 100.0                                             # 300mm出弯修正后至下一点预留长度，单位mm；不跨过动作/转向
MISSION_CORNER_VERTEX_SHIFTS_MM         = (0, 10, -10, 20, -20, 40, -40, 60, -60, 80, -80)  # 沿入弯方向调整虚拟顶点，单位mm；10mm候选可居中400mm窄通道，禁止复制上角绝对坐标

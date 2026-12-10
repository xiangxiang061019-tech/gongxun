"""R1 视觉识别包（API v3：框架 + 功能模块）。

════════════════════════════════════════════════════════════════════
分层（刻意严格，别合并）
════════════════════════════════════════════════════════════════════
  color_model.py   纯 numpy 的六色判定（无 cv2、无 ROS）
  det_material.py  cv2 检测层：掩膜→形态学→轮廓→几何筛→物料结果（无 ROS）
  ring_detect.py   转盘三圆环检测（纯 cv2/numpy）
  vision_node.py   ROS 节点：订阅 CompressedImage → 调检测器 → 发消息
  framework.py     API v3 内核：Feature / App / 路由 / 统一信封 / 状态聚合
  features/        功能模块：连接、参数、颜色标定、识别、圆环、流程
  tune_server.py   HTTP 传输层（只把请求交给 framework.APP）

下层永远不知道上层的存在。这样：
  · 算法可以用合成图离线测（无需相机、无需 ros2 run）
  · 「识别不准」和「ROS 不通」永远是两个可以分开排查的问题
  · 以后换数据源（比如直接吃 MJPEG 流而非 ROS topic）不用改算法

加一个新功能：在 features/ 里复制一个模块 → 在 features/__init__.py 的
FEATURES 加一行 → 重启。内核、传输层、前端都不用动。
"""

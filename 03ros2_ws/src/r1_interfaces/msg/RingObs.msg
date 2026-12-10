# 一个同心靶（三圆环工位上的一个「环堆」）
#
# 一个靶由 3~5 圈同心圆环组成，图像上表现为「圆心几乎重合、直径不同」的
# 多个椭圆边缘。r1_vision 先用 Canny+fitEllipse 拿到每个椭圆的中心/轴长，
# 再把圆心相近的归成一类 —— 这一类的共同中心就是「靶心」。
#
# 坐标一律是**原图像素**（不是 0.4 倍处理图），与 Material 消息口径一致。
float32 center_x        # 靶心 x（原图像素）
float32 center_y        # 靶心 y（原图像素）

# 拟合椭圆的两轴全长（像素）与角度（cv2.fitEllipse 口径）。
# 用来在推流画面上画出椭圆、也算透视比/仿射残差。
float32 axis_x
float32 axis_y
float32 angle_deg

# 同心聚类得到的有效直径（近 4 档中值），单位像素
float32 diameter_px

# 这一类的支持轮廓数与长轴分档数 —— 现场调参看「为什么这个靶没认出来」
uint16 support
uint16 bands

# R1 坐标与雷达标定约定

## 坐标轴

| 坐标 | +X | +Y | 正航向 |
|---|---|---|---|
| OPS 地图/显示 | 右 | 车头前方 | 从 +Y 向车体左侧逆时针 |
| ROS `base_link` | 车头前方 | 车体左侧 | 从 +X 向 +Y 逆时针 |

本项目的 `base_link` 取四轮机构原地旋转中心在地面的投影，
`base_link.z = 0`。如果 OPS 测量点不在此位置，`r1_base` 必须先按
OPS 到 `base_link` 的杠杆臂换算位姿。

OPS 测量点转换到 ROS `base_link`：

```text
base_link.x = OPS.y
base_link.y = -OPS.x
```

如果 `base_link` 保持与 OPS 地图同轴，则位置仍为 OPS 的 `(X,Y)`；
发布 ROS 四元数时航向应写为：

```text
ros_yaw = OPS_A + 90°
```

HDMI/网页地图采用 OPS 显示轴，因此不能把 ROS 的 `yaw` 原值直接画到
屏幕上。显示层需要：

```text
display_yaw = ros_yaw - 90°
```

例如车辆在启停区重新清零后 OPS `A≈0°`，ROS `yaw≈90°`，地图显示
`A≈0°`，车头箭头朝上（场地前方）。

网页和 HDMI 的车体位置必须取完整 `map -> base_link` TF，不能直接画
`/odom` 的局部 `(x,y)`。否则 OPS 在启停区清零时，页面会把启停区中心的
车辆画到场地原点。

## 雷达平移

`laser_x` 是雷达中心沿车头方向的位移，向前为正。

`laser_y` 是雷达中心沿车体左侧方向的位移，向左为正。

若位置直接写成 OPS 坐标 `(ops_x, ops_y)`：

```text
laser_x = ops_y
laser_y = -ops_x
```

测量方法：

1. 用铅垂线将 `base_link` 原点投影到地面，记为 `B`。
2. 用铅垂线将雷达旋转中心投影到地面，记为 `L`。
3. 通过左右轮中心或车体对称基准找到车体纵向中心线；再用 3-4-5
   直角法画出过 `B` 的横向线。
4. 过 `L` 分别作两条轴的垂线，读取有符号距离：
   - 沿车头方向到横向线的距离为 `laser_x`，向前为正；
   - 沿车体左侧方向到纵向线的距离为 `laser_y`，向左为正。
5. 至少从左右两侧各测一次并取平均，目标误差为 ±5 mm。

单位为 ROS 参数要求的米。例如 `x=120 mm, y=-35 mm` 写作：

```text
laser_x = 0.120
laser_y = -0.035
```

`laser_z` 是地面到雷达扫描光平面中心的高度。`base_link.z=0` 时，
该值就是卷尺量到的扫描平面离地高度。Nav2 二维 Costmap 主要使用
`x/y/yaw`，但完整 TF 仍应填写真实高度。

## 雷达旋转

`laser_yaw` 是雷达自身 +X 相对车头 +X 的逆时针旋转角，单位为弧度。

在车体中心线上、雷达前方放置远处目标。设目标在 `base_link` 中的
坐标为 `(X_t,Y_t)`，雷达安装后的已知位置为 `(x_l,y_l)`，则目标相对
雷达中心的期望车体方位角为：

```text
expected = atan2(Y_t - y_l, X_t - x_l)
```

从原始 `/scan` 测得目标中心角为 `observed`，则：

```text
laser_yaw = expected - observed
```

当雷达安装点近似与 `base_link` 原点重合时，`expected` 接近 0，
此时可简化为 `laser_yaw = -observed`。

最好分别在前方、左侧和右侧放置窄目标，用多个方程做最小二乘；
直墙应拟合墙面直线，不要用墙的左右端点和单个噪点计算。

验收时，车头正前方目标应位于 0°，左侧 90°，后方 ±180°，右侧 -90°。

当前 N10P 安装为雷达前方相对 `base_link` 逆时针旋转 `+90°`，对应：

```text
laser_y = +0.130 m
laser_yaw = +1.570796 rad
```

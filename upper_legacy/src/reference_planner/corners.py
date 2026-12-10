"""通用90度连续圆角几何；车头航向与前进/倒车的路径切线分别表达。"""
from math import ceil, cos, sin, radians, hypot


def corner_geometry(exit_mm, exit_yaw_deg, radius_mm, sweep_deg, reverse=False):
    """返回入口、圆心、入/出弯行驶单位向量；sweep按世界CCW为正。"""
    offset = 180.0 if reverse else 0.0
    incoming = radians(exit_yaw_deg - sweep_deg + offset)
    outgoing = radians(exit_yaw_deg + offset)
    u, v = (cos(incoming), sin(incoming)), (cos(outgoing), sin(outgoing))
    center = (exit_mm[0]-radius_mm*u[0], exit_mm[1]-radius_mm*u[1])
    entry = (center[0]-radius_mm*v[0], center[1]-radius_mm*v[1])
    return entry, center, u, v


def corner_poses(exit_mm, exit_yaw_deg, radius_mm, sweep_deg, reverse=False, step_deg=0.25):
    """完整名义实体姿态；绘图、碰撞和导出使用同一份几何。"""
    entry, center, u, v = corner_geometry(exit_mm, exit_yaw_deg, radius_mm, sweep_deg, reverse)
    count = ceil(abs(sweep_deg)/step_deg)
    return [((center[0]-radius_mm*v[0]*cos(a)+radius_mm*u[0]*sin(a),
              center[1]-radius_mm*v[1]*cos(a)+radius_mm*u[1]*sin(a)),
             exit_yaw_deg-sweep_deg+sweep_deg*i/count)
            for i in range(count+1) for a in [radians(90*i/count)]]


def line_poses(start, end, yaw, step_mm=2.0):
    """含两端的直线采样；调用方须补偿半步位移。"""
    count = max(1, ceil(hypot(end[0]-start[0], end[1]-start[1])/step_mm))
    return [((start[0]+(end[0]-start[0])*i/count,
              start[1]+(end[1]-start[1])*i/count), yaw) for i in range(count+1)]


def execution_path(points, start_mm):
    """从实际执行航点还原名义路径，不经过被圆角替换的折线顶点。"""
    path = [start_mm]
    for p in points:
        if 'PIVOT_BR_CW' in p.flags:
            path.extend(xy for xy, yaw in corner_poses(p.point_mm, p.yaw_deg,
                        p.corner_radius_mm, p.corner_sweep_deg, p.motion == 'REVERSE'))
        else:
            path.append(p.point_mm)
    return path


def entry_rotation_poses(start_mm,end_mm,exit_yaw_deg,sweep_deg,step_mm=2.0):
    """v5入口中心沿直线，车头随位置进度变化；供扫掠、绘图和导出验证。"""
    poses=line_poses(start_mm,end_mm,exit_yaw_deg,step_mm)
    return [(xy,exit_yaw_deg-sweep_deg+sweep_deg*t*t*(3-2*t))
            for i,(xy,_) in enumerate(poses) for t in [i/(len(poses)-1)]]

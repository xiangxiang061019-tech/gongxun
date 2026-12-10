"""Draw the field geometry shared by Nav2 and the web console."""

import math


def viewport(canvas, size):
    width = max(100, canvas.winfo_width())
    height = max(100, canvas.winfo_height())
    scale = min((width - 24) / (size + 490), (height - 44) / size)
    origin_x = (width - (size + 170) * scale) / 2
    origin_y = (height - size * scale) / 2

    def pixel(x, y):
        return origin_x + x * scale, origin_y + (size - y) * scale

    return pixel, scale


def draw_field(canvas, field, plan, selected_zone):
    canvas.delete('all')

    def label(x, y, value, color='#344560', font_size=9, angle=0):
        canvas.create_text(x, y, text=value, fill=color, angle=angle,
                           font=('Noto Sans CJK SC', font_size, 'bold'))

    if not field:
        label(canvas.winfo_width()/2, canvas.winfo_height()/2, '等待场地地图')
        return
    size = field['size_mm']
    middle = size / 2
    pixel, scale = viewport(canvas, size)

    def box(bounds, fill, outline):
        left, bottom, right, top = bounds
        canvas.create_rectangle(*pixel(left, top), *pixel(right, bottom),
                                fill=fill, outline=outline)

    def circle(x, y, radius, **style):
        canvas.create_oval(x-radius, y-radius, x+radius, y+radius, **style)

    box((0, 0, size, size), '#dbe2ec', '#8191a6')
    canvas.create_line(*pixel(middle, 0), *pixel(middle, size),
                       fill='#a0aec0', dash=(4, 5))
    canvas.create_line(*pixel(0, middle), *pixel(size, middle),
                       fill='#a0aec0', dash=(4, 5))
    for left, bottom, right, top in field['no_drive']:
        box((left, bottom, right, top), '#f9eabd', '#c4aa6b')
        label(*pixel((left + right)/2, (bottom + top)/2), '禁行区', '#725c30')
    for zone in field['start_zones']:
        left, _, right, top = zone['rect']
        selected = zone['zone'] == selected_zone
        box(zone['rect'], '#2854bd' if selected else '#b9cdf9', '#6784bf')
        label(*pixel((left + right)/2, top - 62), f"{zone['zone']:02d}",
              '#ffffff' if selected else '#27457d')

    stations = field['stations']
    for station in (stations['rough'], stations['storage']):
        box(station['rect'], '#f9fbfd', '#8797ab')
        for ring in station['rings']:
            for radius in (30, 48):
                circle(*pixel(*ring), radius * scale, outline='#64778e')
    box(stations['qr']['rect'], '#30455d', '#26384e')
    edge_x, edge_y = pixel(middle, 0)
    label(edge_x, edge_y + 13, '二维码板')
    edge_x, edge_y = pixel(middle, size)
    label(edge_x, edge_y - 12, '暂存区')
    edge_x, edge_y = pixel(0, middle)
    label(edge_x - 12, edge_y, '粗加工区', angle=90)

    table = stations['turntable']
    center_x, center_y = pixel(*table['center'])
    radius = table['diameter_mm'] * scale / 2
    pitch_radius = table['pitch_diameter_mm'] * scale / 2
    circle(center_x, center_y, radius, fill='#f6dabc', outline='#ad7442', width=2)
    circle(center_x, center_y, pitch_radius, outline='#aa835b', dash=(3, 3))
    for slot in range(3):
        angle = math.radians(slot * 120 + 30)
        circle(center_x + pitch_radius*math.cos(angle),
               center_y + pitch_radius*math.sin(angle), 25*scale,
               fill='#fff2df', outline='#a7794f')
    label(center_x, center_y + radius + 12, '原料转盘', '#714924')
    label(center_x, center_y + radius + 26,
          f"Ø{table['diameter_mm']}", '#714924', font_size=8)

    if plan:
        points = [pixel(point.x, point.y) for point in plan.points]
        if len(points) > 1:
            coords = [value for point in points for value in point]
            canvas.create_line(*coords, fill='#f9fbff', width=6, joinstyle='round')
            canvas.create_line(*coords, fill='#274fc4', width=3, joinstyle='round')
        groups = {}
        for index, checkpoint in enumerate(plan.checkpoints, start=1):
            groups.setdefault((checkpoint.x, checkpoint.y), []).append(str(index))
        for position, indices in groups.items():
            x, y = pixel(*position)
            circle(x, y, 11 if len(indices) > 1 else 8,
                   fill='#ffffff', outline='#29499f', width=2)
            label(x, y, '/'.join(indices), '#243d7a', font_size=8)

    scale_x, scale_y = pixel(525, 0)
    scale_y += 13
    canvas.create_line(scale_x-500*scale, scale_y, scale_x, scale_y,
                       fill='#526780', width=2)
    label(scale_x + 29, scale_y, '500 mm', '#526780', font_size=8)
    edge_x, edge_y = pixel(size, size)
    label(edge_x - 12, edge_y - 12, '↑ Y', '#526780')


def draw_vehicle(canvas, field, pose):
    canvas.delete('live')
    if not field or pose is None:
        return
    x, y, yaw = pose
    pixel, scale = viewport(canvas, field['size_mm'])
    center_x, center_y = pixel(x, y)
    angle = math.radians(yaw)
    forward = (-math.sin(angle), -math.cos(angle))
    right = (math.cos(angle), -math.sin(angle))
    half = 140 * scale

    def corner(ahead, lateral):
        return (center_x + forward[0]*ahead + right[0]*lateral,
                center_y + forward[1]*ahead + right[1]*lateral)

    body = (corner(-half, -half), corner(half, -half),
            corner(half, half), corner(-half, half))
    canvas.create_polygon(*[value for point in body for value in point],
                          fill='#12483c', outline='#63dcac', width=2, tags='live')
    canvas.create_polygon(*corner(half*.73, 0), *corner(-half*.3, -half*.52),
                          *corner(-half*.3, half*.52), fill='#d0fce9', tags='live')

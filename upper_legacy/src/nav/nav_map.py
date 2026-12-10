"""Field geometry and swept chassis checks, all distances in mm."""
from dataclasses import dataclass
from math import ceil, cos, hypot, radians, sin

SIZE = 2400
GRID = 50  # nominal obstacle diameter; clicked cells are conservatively filled
HALF = 150
CLEARANCE = 20
CORNER = HALF * 2 ** 0.5


@dataclass(frozen=True, slots=True)
class Pose:
    x: float
    y: float
    yaw: float  # 0 up (+Y), 90 left (-X), CCW positive


@dataclass(frozen=True, slots=True)
class Rect:
    x0: float
    y0: float
    x1: float
    y1: float

    @property
    def axes(self):
        return ((self.x0 + self.x1) / 2, (self.y0 + self.y1) / 2,
                (self.x1 - self.x0) / 2, (self.y1 - self.y0) / 2)


YELLOW = (Rect(550, 550, 1000, 1000), Rect(1400, 550, 1850, 1000),
          Rect(550, 1400, 1000, 1850), Rect(1400, 1400, 1850, 1850))
STATIONS = {
    "启停区2": Rect(0, 0, 300, 300), "启停区1": Rect(2100, 0, SIZE, 300),
    "粗加工区": Rect(0, 910, 150, 1490), "暂存区": Rect(910, 2250, 1490, SIZE),
    "二维码区": Rect(1050, 0, 1350, 50), "原料区": Rect(2320, 1050, SIZE, 1350),
}
DESTINATIONS = {
    "十字中心": (1200, 1200), "二维码区前": (1200, 350), "原料区前": (2100, 1200),
    "粗加工区前": (350, 1200), "暂存区前": (1200, 2050),
}


def wrap(degrees):
    return (degrees + 180.0) % 360.0 - 180.0


def rotate_xy(x, y, quarters):
    for _ in range(quarters % 4):
        x, y = SIZE - y, x
    return x, y


def rotate_rect(rect, quarters):
    a = rotate_xy(rect.x0, rect.y0, quarters)
    b = rotate_xy(rect.x1, rect.y1, quarters)
    return Rect(min(a[0], b[0]), min(a[1], b[1]), max(a[0], b[0]), max(a[1], b[1]))


def lerp(a, b, t):
    return Pose(a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), a.yaw + t * wrap(b.yaw - a.yaw))


def rectangle_separation(x, y, c, s, rect):
    """Largest separating gap of the four axes of the two oriented boxes."""
    rx, ry, hx, hy = rect
    dx, dy = x - rx, y - ry
    ac, ass = abs(c), abs(s)
    ext = HALF * (ac + ass)
    return max(abs(dx) - hx - ext, abs(dy) - hy - ext,
               abs(dx*c + dy*s) - HALF - hx*ac - hy*ass,
               abs(dy*c - dx*s) - HALF - hx*ass - hy*ac)


class Field:
    def __init__(self, occupied=(), quarter_turns=0):
        self.rotation = quarter_turns % 4
        self.occupied = frozenset(occupied)
        if any(not (0 <= i < SIZE // GRID and 0 <= j < SIZE // GRID) for i, j in self.occupied):
            raise ValueError("障碍格超出地图")
        self.yellow = tuple(rotate_rect(r, self.rotation) for r in YELLOW)
        self.stations = {name: rotate_rect(r, self.rotation) for name, r in STATIONS.items()}
        self.obstacles = tuple(Rect(i*GRID, j*GRID, (i+1)*GRID, (j+1)*GRID)
                               for i, j in sorted(self.occupied))
        self.blocked = self.yellow + tuple(r for name, r in self.stations.items()
                                           if not name.startswith("启停区")) + self.obstacles
        self.boxes = tuple(r.axes for r in self.blocked)
        self.destinations = {name: rotate_xy(*p, self.rotation) for name, p in DESTINATIONS.items()}

    def start(self, zone):
        r = self.stations[f"启停区{zone}"]
        return Pose((r.x0+r.x1)/2, (r.y0+r.y1)/2, 0.0)

    def fits(self, p, margin=CLEARANCE):
        a = radians(p.yaw)
        c, s = cos(a), sin(a)
        ext = HALF * (abs(c) + abs(s))
        if min(p.x, p.y, SIZE-p.x, SIZE-p.y) + 1e-7 < ext:
            return False
        for b in self.boxes:
            x, y, hx, hy = b
            if abs(x-p.x) >= hx+ext+margin or abs(y-p.y) >= hy+ext+margin:
                continue
            if rectangle_separation(p.x, p.y, c, s, b) < margin - 1e-7:
                return False
        return True

    def sweep(self, a, b):
        """Conservative continuous check between samples, including angular motion."""
        d = hypot(b.x-a.x, b.y-a.y)
        ang = wrap(b.yaw-a.yaw)
        if not self.fits(a) or not self.fits(b):
            return False
        n = max(1, ceil(d/10), ceil(abs(ang)/3))
        for i in range(n):
            q, r = lerp(a, b, i/n), lerp(a, b, (i+1)/n)
            m = lerp(a, b, (i+0.5)/n)
            lo, hi = sorted((q.yaw, r.yaw))
            # A square's maximum projected half width is at 45 + 90k degrees.
            e = max(HALF * (abs(cos(radians(t))) + abs(sin(radians(t)))) for t in (lo, hi))
            if ceil((lo-45)/90)*90+45 <= hi:
                e = CORNER
            if min(q.x, q.y, r.x, r.y, SIZE-q.x, SIZE-q.y, SIZE-r.x, SIZE-r.y) + 1e-7 < e:
                return False
            # Every point in the swept square moves at most this far from
            # its midpoint pose. Use zero movement inflation for the axis
            # normal to a straight, fixed-heading path (exact projected hull).
            c, s = cos(radians(m.yaw)), sin(radians(m.yaw))
            shift_x, shift_y = (r.x-q.x)/2, (r.y-q.y)/2
            rot = CORNER * abs(radians(ang)) / (2*n)
            ext = HALF*(abs(c)+abs(s))
            for x, y, hx, hy in self.boxes:
                dx, dy = m.x-x, m.y-y
                if (abs(dx)-hx-ext-abs(shift_x)-rot >= CLEARANCE or
                    abs(dy)-hy-ext-abs(shift_y)-rot >= CLEARANCE or
                    abs(dx*c+dy*s)-HALF-hx*abs(c)-hy*abs(s)-abs(shift_x*c+shift_y*s)-rot >= CLEARANCE or
                    abs(dy*c-dx*s)-HALF-hx*abs(s)-hy*abs(c)-abs(shift_y*c-shift_x*s)-rot >= CLEARANCE):
                    continue
                return False
        return True

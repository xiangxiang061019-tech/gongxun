"""A* on a 50 mm lattice with four cardinal headings and checked pivots."""
from functools import lru_cache
import heapq
from itertools import count
from math import hypot

from .nav_map import GRID, SIZE, Pose

# h=0 朝 +Y（上），h=1 朝 -X（左），逆时针。
DIR = ((0, 1), (-1, 0), (0, -1), (1, 0))


def search(field, start, goal, goal_heading=None):
    def pose(node):
        i, j, h = node
        return Pose(i*GRID, j*GRID, h*90.0)

    @lru_cache(maxsize=None)
    def flat(i, j):
        return field.fits(Pose(i*GRID, j*GRID, 0.0))

    @lru_cache(maxsize=None)
    def can_turn(i, j):
        return field.sweep(Pose(i*GRID, j*GRID, 0.0), Pose(i*GRID, j*GRID, 90.0))

    @lru_cache(maxsize=None)
    def drive_clear(a, b):
        return field.sweep(pose(a), pose(b))

    begin = (round(start.x/GRID), round(start.y/GRID), round(start.yaw/90.0) % 4)
    finish = tuple(round(v/GRID) for v in goal)
    if not flat(*begin[:2]):
        raise ValueError("启停区已被障碍占用，或车身无法摆下")
    if not flat(*finish):
        raise ValueError("目标点放不下 300 × 300 mm 车身，请换一个方格")
    if begin[:2] == finish and goal_heading in (None, begin[2]):
        return [pose(begin)]

    def heuristic(i, j):
        return GRID * (abs(finish[0]-i) + abs(finish[1]-j))

    serial = count()
    queue = [(heuristic(*begin[:2]), next(serial), 0.0, begin)]
    best, previous = {begin: 0.0}, {}
    while queue:
        _, _, g, a = heapq.heappop(queue)
        if g != best.get(a):
            continue
        i, j, h = a
        if (i, j) == finish and (goal_heading is None or goal_heading == h):
            states = [a]
            while states[-1] != begin:
                states.append(previous[states[-1]])
            return [pose(n) for n in reversed(states)]
        di, dj = DIR[h]
        moves = []
        for sign in (1, -1):
            x, y = i+di*sign, j+dj*sign
            b = (x, y, h)
            if 0 <= x <= SIZE//GRID and 0 <= y <= SIZE//GRID and flat(x, y) and drive_clear(a, b):
                # Prefer forward, and move away from an edge when there is a choice.
                edge = min(x, y, SIZE//GRID-x, SIZE//GRID-y) * GRID
                moves.append((b, GRID * (1.0 if sign > 0 else 1.65) + max(0, 200-edge)*0.10))
        # A 300 mm square centered in a 300 mm boundary dock cannot spin.
        # Allow carefully checked lateral escape/correction, penalized heavily.
        for sign in (1, -1):
            x, y = i-dj*sign, j+di*sign
            b = (x, y, h)
            if 0 <= x <= SIZE//GRID and 0 <= y <= SIZE//GRID and flat(x, y) and drive_clear(a, b):
                moves.append((b, GRID*4.0))
        if can_turn(i, j):
            # A square has identical swept occupancy for either 90-degree pivot.
            moves.extend((((i, j, (h+1)%4), 118.0),
                          ((i, j, (h-1)%4), 118.0),
                          # Keep a 180-degree reversal as one checked pivot.
                          ((i, j, (h+2)%4), 210.0)))
        for b, step in moves:
            gb = g+step
            if gb < best.get(b, float("inf")):
                best[b], previous[b] = gb, a
                heapq.heappush(queue, (gb+heuristic(*b[:2]), next(serial), gb, b))
    raise ValueError("当前障碍布局没有能通过的路线；请检查机器人和障碍之间的间隙")

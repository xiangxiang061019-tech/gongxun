"""Optimize a local timed elastic band (position, yaw and inter-knot time).

The straight/pivot A* path provides topology. A safe tangent arc seeds each
eligible corner. Obstacles are penalized during optimization, then the whole
candidate, with wire rounding, passes a hard swept-footprint check.
"""
from math import atan2, ceil, cos, degrees, hypot, pi, radians, sin

import numpy as np
from scipy.optimize import least_squares

from .nav_map import CLEARANCE, GRID, SIZE, Pose, rectangle_separation, wrap


def arc(a, corner, b, radius):
    u = np.array((corner.x-a.x, corner.y-a.y), dtype=float)
    v = np.array((b.x-corner.x, b.y-corner.y), dtype=float)
    u /= np.linalg.norm(u)
    v /= np.linalg.norm(v)
    p = np.array((corner.x, corner.y)) - radius*u
    q = np.array((corner.x, corner.y)) + radius*v
    center = p + radius*v
    sign = 1.0 if u[0]*v[1] > u[1]*v[0] else -1.0
    angle = atan2(p[1]-center[1], p[0]-center[0])
    num = max(8, ceil(pi*radius/2/22.0))
    path = [Pose(*(center+radius*np.array((cos(angle+sign*pi/2*i/num),
                                           sin(angle+sign*pi/2*i/num)))),
                 a.yaw+sign*90*i/num) for i in range(num+1)]
    path[0], path[-1] = Pose(*p, a.yaw), Pose(*q, a.yaw+sign*90)
    return path


def optimize(field, seed, top_speed, reverse=False):
    initial = np.array([(p.x, p.y, radians(p.yaw)) for p in seed], dtype=float)
    segments = len(seed)-1
    sz = 3*(segments-1)
    yaw_limit = radians(60)
    sign = -1.0 if reverse else 1.0
    diff = np.diff(initial, axis=0)
    distance = np.linalg.norm(diff[:, :2], axis=1)
    dt0 = np.maximum.reduce((distance/top_speed, abs(diff[:, 2])/yaw_limit, np.full(segments, 0.08)))
    ref = initial[1:-1].ravel()
    wiggle = np.tile([6.0, 6.0, radians(5)], segments-1)
    lo = np.concatenate((ref-wiggle, dt0*0.75))
    hi = np.concatenate((ref+wiggle, dt0*2.25))
    near = tuple(box for box in field.boxes if
                 min(initial[:, 0])-260 < box[0]+box[2] and max(initial[:, 0])+260 > box[0]-box[2] and
                 min(initial[:, 1])-260 < box[1]+box[3] and max(initial[:, 1])+260 > box[1]-box[3])

    def unpack(z):
        return np.vstack((initial[0], z[:sz].reshape(-1, 3), initial[-1])), z[sz:]

    def residual(z):
        p, dt = unpack(z)
        d = np.diff(p, axis=0)
        angle = (p[:-1, 2]+p[1:, 2])/2
        c, s = np.cos(angle), np.sin(angle)
        vx, vy = d[:, 0]/dt, d[:, 1]/dt
        forward, lateral = sign*(-s*vx+c*vy), -c*vx-s*vy
        omega = d[:, 2]/dt
        acceleration_dt = (dt[:-1]+dt[1:])/2
        ext = 150.0*(abs(c)+abs(s))
        mid = (p[1:]+p[:-1])/2
        boundary = np.minimum.reduce((mid[:, 0], SIZE-mid[:, 0], mid[:, 1], SIZE-mid[:, 1])) - ext
        obstacle = [max(0.0, CLEARANCE+4.0-rectangle_separation(x,y,ct,st,box)) / 3
                    for (x,y,_),ct,st in zip(mid,c,s) for box in near]
        return np.concatenate((
            (z[:sz]-ref)/np.tile([10.0,10.0,radians(6)], segments-1),
            1.20*dt, lateral/7.0, np.maximum(0.0, -forward)/5.0,
            np.maximum(0.0, forward-top_speed)/8.0,
            np.maximum(0.0, abs(omega)-yaw_limit)/0.08,
            np.maximum(0.0, abs(np.diff(forward))/acceleration_dt-100.0)/30,
            np.diff(omega)/acceleration_dt*0.12,
            np.maximum(0.0, 4.0-boundary)/3.0, obstacle,
        ))

    result = least_squares(residual, np.concatenate((ref,dt0)), bounds=(lo, hi),
                           max_nfev=12, ftol=2e-3, xtol=2e-3, gtol=2e-3)
    candidate, dt = unpack(result.x)
    poses = [Pose(x,y,degrees(a)) for x,y,a in candidate]
    # Turn interpolation must march along the arc, never fold back.
    d_yaw = np.diff(candidate[:, 2])
    turn_sign = 1.0 if seed[-1].yaw > seed[0].yaw else -1.0
    monotone = np.all(d_yaw*turn_sign >= 0.0) and np.all(abs(d_yaw) < radians(24))
    angles = (candidate[1:, 2]+candidate[:-1, 2])/2.0
    dv = np.diff(candidate[:, :2], axis=0)
    tangent = sign*(-np.sin(angles)*dv[:,0]+np.cos(angles)*dv[:,1])
    cross = -np.cos(angles)*dv[:,0]-np.sin(angles)*dv[:,1]
    accepted = (monotone and np.all(tangent > 2.0) and np.all(abs(cross) <= 0.25*tangent)
                and valid_band(field, poses))
    if not accepted:
        poses, dt = seed, dt0
    speeds = []
    for first, second, interval in zip(poses, poses[1:], dt):
        distance = hypot(second.x-first.x, second.y-first.y)
        delta = abs(radians(wrap(second.yaw-first.yaw)))
        speeds.append(min(top_speed, distance/max(float(interval), delta/yaw_limit, 0.04)))
    return poses, speeds, bool(accepted)


def quantize(p):
    return Pose(round(p.x), round(p.y), round(wrap(p.yaw)*100)/100)


def valid_band(field, poses):
    q = [quantize(p) for p in poses]
    return all(field.sweep(a,b) for a,b in zip(q, q[1:]))

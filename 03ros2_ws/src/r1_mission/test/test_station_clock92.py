"""Timed runs with the real stationary OPS, QR and direct-ring paths."""
import math

import pytest

from match92 import STAGES, simulate
from station_clock92 import StationClock
from test_timing92 import ROUTE


@pytest.mark.parametrize("period", [4.30,4.35])
@pytest.mark.parametrize("z", [40.,89.])
def test_full_station_budget(period,z):
    s = StationClock()
    r = simulate(ROUTE,period,stations=s,raw_x=20.,raw_z=z)
    checks = s.summary()
    assert checks["wheel_checks"]>300 and checks["camera_frames"]==18
    assert checks["min_station_clearance_mm"]>=14.
    assert r["grabs"]==r["places"]==12
    assert [event["color"] for event in r["events"]]==[1,5,6]*2
    assert all(float(event["dwell_s"])>=.18 for event in r["events"])
    assert [row["stage"] for row in r["rows"]]==list(STAGES)
    assert math.isclose(sum(row["elapsed_s"] for row in r["rows"]),r["total_s"])
    assert r["total_s"]<=175.


@pytest.mark.parametrize("task",["156+123+516+231","615+231+165+132","651+213+516+132"])
def test_non_matching_order_cannot_buy_time(task):
    s = StationClock()
    r = simulate(ROUTE,4.30,stations=s,raw_x=20.,code=task)
    assert s.summary()["ops_updates"]==4
    c,_,d,_ = task.split("+")
    assert [event["color"] for event in r["events"]]==list(map(int,c+d))
    assert r["total_s"]>175. and r["wait_s"]>10.


def test_unfavourable_dwell_is_reported():
    s = StationClock()
    r = simulate(ROUTE,6.67,stations=s,raw_x=20.)
    assert s.summary()["outer"] and r["total_s"]>180.
    assert r["grabs"]==r["places"]==12

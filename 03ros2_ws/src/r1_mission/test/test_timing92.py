"""Conditional time budgets, including the costs of failing to see a stop."""
import itertools
import math

import pytest
from match92 import simulate, STAGES

# One complete, intact 95% profile from the 288-leg replay. No per-leg minima.
ROUTE = dict(zip(STAGES,(6.75,6.19,6.75,9.53,9.49,6.83,9.53,13.91)))


@pytest.mark.parametrize("period",[4.30,4.35,4.40])
def test_eight_legs_two_complete_batches_conditional_budget(period):
    trace=simulate(ROUTE,period)
    assert trace["total_s"] <= 175.
    assert trace["overlap"]>0 and trace["moves"]>150
    assert trace["grabs"]==trace["places"]==12 and trace["transfers"]==24
    assert [r["stage"] for r in trace["rows"]]==list(STAGES)
    assert [p["color"] for p in trace["events"]]==[1,5,6]*2
    assert all(int(p["frames"])>=4 and float(p["dwell_s"])>=.18 for p in trace["events"])
    assert math.isclose(trace["route_s"],68.98)
    assert math.isclose(trace["total_s"],68.98+trace["raw_s"]+trace["ring_s"]+8*(.1+.08)+.8+.2,
                        abs_tol=.0005)


@pytest.mark.parametrize("seq",list(itertools.permutations("156")))
@pytest.mark.parametrize("second",[True,False])
def test_actual_disk_order_does_not_change_task_order(seq,second):
    a,b=("156","".join(seq)) if second else ("".join(seq),"156")
    r=simulate(ROUTE,4.3,code=f"{a}+321+{b}+213")
    assert [p["color"] for p in r["events"]]==list(map(int,a+b))
    assert r["total_s"]>r["route_s"]+r["wait_s"]


def test_slow_dwell_exposes_time_risk():
    late=simulate(ROUTE,6.67)
    assert late["total_s"]>180 and late["wait_s"]>20.


def test_verified_warm_return_is_faster_without_skipping_descent_checks():
    slow,fast=[simulate(ROUTE,3.9,tracking=k) for k in (False,True)]
    assert not any(p["motion_reason"]=="fresh_return" for p in slow["events"])
    assert [p["motion_reason"]=="fresh_return" for p in fast["events"]]==[False,True,False]*2
    assert slow["wait_s"]-fast["wait_s"]>20.
    assert fast["moves"]==slow["moves"] and fast["grabs"]==slow["grabs"]==12


def test_serial_remains_available():
    slow=simulate(ROUTE,4.3,overlap=False)
    fast=simulate(ROUTE,4.3)
    assert not slow["overlap"] and slow["ring_s"]>=fast["ring_s"]+5.
    assert slow["places"]==fast["places"]==12

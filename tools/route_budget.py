"""Report ideal lower bounds for the separated nominal route; no ROS or motion."""
import math

from verify_ops_straight import PKG, load_field
from r1_mission.drive_plan import Pose, distance, wrap
from r1_mission.mission_definition import load_mission_definition
from r1_mission.ops_straight import FORWARD_LIMIT_MPS, TURN_LIMIT_RADPS, checked_steps
from r1_mission.run_recorder import ROUTE_BUDGET_S


def main():
    field = load_field()
    mission = load_mission_definition(PKG / 'config/mission.yaml')
    for zone, start in mission.start_zones.items():
        pose = Pose(start.x, start.y, math.radians(start.yaw_deg))
        steps = []
        for cp in mission.checkpoint_sequence(zone):
            target = Pose(cp.x, cp.y, math.radians(cp.yaw_deg))
            leg = mission.corridors.plan(field, pose, target, allow_reverse=True)
            if leg is None:
                raise RuntimeError(f'No route: {zone} {cp.stage}')
            steps.extend(checked_steps(field, leg.poses()))
            pose = target
        travel = sum(distance(step.start, step.target) for step in steps)
        turns = [abs(wrap(step.target.yaw - step.start.yaw)) for step in steps if step.rotating]
        # Give every translation the forward cap, even reverse and connectors.
        # Instant accel/decel and no dwell make this an ideal lower bound only.
        seconds = travel / FORWARD_LIMIT_MPS + sum(turns) / TURN_LIMIT_RADPS
        print(f'zone={zone} travel_m={travel:.3f} turns={len(turns)} '
              f'turn_deg={math.degrees(sum(turns)):.1f} ideal_lower_bound_s={seconds:.2f} '
              f'budget_s={ROUTE_BUDGET_S:.0f}')


if __name__ == '__main__':
    main()

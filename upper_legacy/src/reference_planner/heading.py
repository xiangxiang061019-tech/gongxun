"""Choose chassis headings independently of mecanum translation direction."""

from .planner_config import PLANNER_SHORT_TRANSLATION_MM as SHORT_TRANSLATION_MM

CARDINAL_HEADINGS = (0.0, 90.0, 180.0, -90.0)


def select_translation_yaw(
    requested_yaw: float,
    previous_yaw: float | None = None,
    *,
    distance_mm: float,
) -> float:
    """Keep short corrections lateral; use map axes for longer travel.

    Translation targets remain untouched. A mecanum chassis can follow a
    diagonal without pointing along it, so grid rounding must not become a
    small steering command. At a diagonal tie, prefer the current heading.
    Callers apply deliberate action/docking headings separately.
    """
    if previous_yaw is not None and distance_mm <= SHORT_TRANSLATION_MM:
        return previous_yaw

    def angular_distance(first: float, second: float) -> float:
        return abs((first - second + 180.0) % 360.0 - 180.0)

    reference = previous_yaw if previous_yaw is not None else 0.0
    return min(CARDINAL_HEADINGS, key=lambda yaw: (
        round(angular_distance(yaw, requested_yaw), 9),
        angular_distance(yaw, reference),
    ))

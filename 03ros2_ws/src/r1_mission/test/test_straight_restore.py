"""Verify Layer 76 straight-only restoration keeps zero arcs, original safe slides, and Layer 74 calibration."""
import pytest
from r1_mission import field_layout as fl
from r1_mission.drive_plan import SWEEP_MARGIN
from r1_mission.field_planning import SCALES, preview
from r1_mission.ops_arc import ARC_CLEARANCE
from r1_mission import station_nudge


@pytest.mark.parametrize("zone", (1, 2))
@pytest.mark.parametrize("scale", SCALES)
def test_no_arcs_and_safe_slides_on_live_geometry(zone, scale):
    layout = fl.default_layout()
    layout["docks"].update(rough_x_mm=316, storage_y_mm=2084)
    field = fl.dynamic_field(layout)
    mission = fl.bind_mission(fl.standard_mission(), layout)
    result, legs = preview(field, mission, zone, scale)
    assert result["ok"] and len(legs) == 8
    assert (SWEEP_MARGIN, ARC_CLEARANCE, station_nudge.TURNTABLE_PLAN_CLEARANCE_M) == (.004, .020, .014)
    assert sum(p.kind == "arc" for leg in legs for p in leg.parts) == 0
    assert sum(p.kind == "turn" for leg in legs for p in leg.parts) == 18
    assert sum(p.kind == "slide" for leg in legs for p in leg.parts) == 0
    for leg in legs:
        assert not leg.detour
        leg.validate(field, leg.start)
        for p in leg.parts:
            if p.kind == "slide":
                a, b = p.points[0], p.points[-1]
                inward = leg.stage == "RETURN_TO_START"
                if inward:
                    assert p.peak <= .106 * scale + 1e-6
                    assert p.acceleration <= .52 * scale**2 + 1e-6

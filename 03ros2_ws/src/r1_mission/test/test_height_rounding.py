import pytest

from r1_mission.workcell_geometry import work_heights


def test_safe_z_in_hundredths():
    lim = {"z": {"min_limit": 0., "safe": 100., "max_limit": 150.}}
    z, safe = work_heights({"ground_layer2_z": 112.08}, lim)
    assert safe == 137.08 and str(safe) == "137.08"
    assert z["ground_layer2_z"] == 112.08
    assert work_heights({"ground_layer2_z": 146.}, lim)[1] == 148.
    with pytest.raises(ValueError):
        work_heights({"ground_layer2_z": 150.}, lim)


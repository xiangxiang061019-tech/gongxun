"""Exercise both production arm status consumers and the actual wait path."""
from threading import Lock
from types import SimpleNamespace as NS

import pytest

from r1_mission.arm_executor import ArmWorkcellExecutor
from r1_mission.mission_node import MissionNode
from r1_ui.bridge_node import _decode_arm_status


def decode(raw):
    packet = bytes(raw).hex()
    receiver = NS(_station_lock=Lock(), _lower_arm={})
    MissionNode._on_lower_arm_status(receiver, NS(data=packet))
    return _decode_arm_status(packet, 0.), receiver._lower_arm[str(raw[3])]


@pytest.mark.parametrize("axis", [0, 1])
@pytest.mark.parametrize("code,meaning", list(enumerate([
    "参数非法", "FD投递失败", "总线占用异常", "FD应答失败", "电机未使能", "堵转保护锁存",
    "位置反馈超时", "状态反馈超时", "释放总线异常"], 1)))
def test_motor_details_reach_both_waiters(axis, code, meaning):
    raw = bytearray(36)
    raw[:4] = bytes([4, 2, 17, axis])
    raw[33:] = bytes([0xe0+code, 0x0B, 0xAB])
    for info in decode(raw):
        assert info["fault_detail"] == code and meaning in info["fault_detail_name"]
        assert info["motor_flags"] == "0x0B"
        wait = NS(_now=lambda: 0., poses=NS(move_timeout_s=1.), _check_stop=lambda: None,
                  _read_arm_state=lambda: {str(axis): info})
        with pytest.raises(RuntimeError) as error:
            ArmWorkcellExecutor._wait_axes(wait, {axis: 1.})
        assert str(error.value) == f"axis {axis} faulted (MOTOR: {info['fault_detail_name']}, mf=0x0B)"


@pytest.mark.parametrize("axis,fault,marker,length", [
    (0, 2, 5, 36), (0, 2, 0x82, 36), (0, 2, 0x94, 36), (0, 2, 0xE0, 36),
    (1, 2, 0xEA, 36), (0, 1, 0xE8, 36), (1, 0, 0xE8, 36), (2, 2, 0xE7, 36),
    (2, 2, 29, 36), (0, 2, 0xE6, 28), (1, 2, 0xE1, 35)])
def test_legacy_and_homing_frames_remain_unchanged(axis, fault, marker, length):
    raw = bytearray(36)
    raw[:4] = bytes([4, fault, 0, axis])
    raw[33:] = bytes([marker, 0x10, 0x27])
    ui, mission = decode(raw[:length])
    for info in (ui, mission):
        assert not set(info).intersection({"fault_detail", "fault_detail_name", "motor_flags"})
    if marker == 29:
        assert ui["rotate_min_z_mm"] == 100.
    if fault == 2:
        wait = NS(_now=lambda: 0., poses=NS(move_timeout_s=1.), _check_stop=lambda: None,
                  _read_arm_state=lambda: {str(axis): ui})
        with pytest.raises(RuntimeError) as error:
            ArmWorkcellExecutor._wait_axes(wait, {axis: 1.})
        assert str(error.value) == f"axis {axis} faulted (MOTOR)"

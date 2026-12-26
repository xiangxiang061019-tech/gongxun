"""Layer 92 standalone launch entry for the additional F429 95% profile.

Read the pinned bringup as a source of launch entities. Nothing below modifies
the installed package, its module, its generator or its original arguments.
"""
from hashlib import sha256
from pathlib import Path
import runpy

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument


BRINGUP_SHA = "dc8fe921ffcfed2e0bbe20f9bed32edbe12b49c7d428e4dc0153795b0ba0e451"
SPEED = "f429_speed_scale"


def generate_launch_description():
    base = Path(get_package_share_directory("r1_bringup"))/"launch"/"r1_full.launch.py"
    if sha256(base.read_bytes()).hexdigest() != BRINGUP_SHA:
        raise RuntimeError("r1_bringup 启动文件与 Layer 91 固定基线不一致")
    source = runpy.run_path(str(base))["generate_launch_description"]()
    entries = list(source.entities)
    match = [i for i, e in enumerate(entries) if isinstance(e, DeclareLaunchArgument) and e.name == SPEED]
    if len(match) != 1:
        raise RuntimeError("找不到唯一的底盘速度参数")
    entries[match[0]] = DeclareLaunchArgument(
        SPEED, default_value="0.75", choices=["0.75","0.85","0.90","0.95","1.0"])
    return LaunchDescription(entries)

"""Compose the real frozen launch descriptions without starting ROS or a process."""
import hashlib
from pathlib import Path
import runpy
import sys
from types import ModuleType

import pytest

MISSION=Path(__file__).resolve().parents[1]
FULL=MISSION.parent/"r1_bringup"/"launch"/"r1_full.launch.py"
PIN="dc8fe921ffcfed2e0bbe20f9bed32edbe12b49c7d428e4dc0153795b0ba0e451"


class Description:
    def __init__(self,entries):
        self.entities=entries


class Item:
    def __init__(self,*args,**kw):
        self.args=args
        self.kw=kw


class Declaration(Item):
    @property
    def name(self):
        return self.args[0]

    def validate(self,value):
        if "choices" in self.kw and value not in self.kw["choices"]:
            raise ValueError(self.name)
        return value


@pytest.fixture
def launch(monkeypatch):
    def provide(name,**kw):
        obj=ModuleType(name)
        vars(obj).update(kw)
        monkeypatch.setitem(sys.modules,name,obj)
    provide("ament_index_python")
    provide("ament_index_python.packages",get_package_share_directory=lambda p:str(MISSION.parent/p))
    provide("launch",LaunchDescription=Description)
    provide("launch.actions",DeclareLaunchArgument=Declaration,IncludeLaunchDescription=Item)
    provide("launch.conditions",IfCondition=Item,UnlessCondition=Item)
    provide("launch.launch_description_sources",PythonLaunchDescriptionSource=Item)
    provide("launch.substitutions",LaunchConfiguration=Item,PathJoinSubstitution=Item,PythonExpression=Item)
    provide("launch_ros")
    provide("launch_ros.actions",Node=Item)
    provide("launch_ros.parameter_descriptions",ParameterValue=Item)
    provide("launch_ros.substitutions",FindPackageShare=Item)
    def load(path):
        return runpy.run_path(str(path))["generate_launch_description"]().entities
    return load


def arg(entities):
    speed,=[e for e in entities if isinstance(e,Declaration) and e.name=="f429_speed_scale"]
    return speed


@pytest.mark.parametrize("value",["0.75","0.85","0.90","0.95","1.0"])
def test_two_stage_launch_and_exact_float_parameter(launch,value):
    assert hashlib.sha256(FULL.read_bytes()).hexdigest()==PIN
    old=launch(FULL)
    with pytest.raises(ValueError):
        arg(old).validate("0.95")
    choices=launch(MISSION/"launch"/"stations92.launch.py")
    assert len(choices)==len(old)
    assert arg(old).kw["choices"]==["0.75","0.85","0.90","1.0"]
    assert arg(choices).kw["choices"]==["0.75","0.85","0.90","0.95","1.0"]
    selection=choices if value=="0.95" else old
    args=[dict(e.kw["launch_arguments"]) for e in selection if "launch_arguments" in e.kw]
    incoming,=[a for a in args if "f429_speed_scale" in a]
    assert incoming["f429_speed_scale"].args==("f429_speed_scale",)
    assert incoming["enable_station_ops"].args==("enable_station_ops",)
    first=arg(selection).validate(value)
    mission=launch(MISSION/"launch"/"mission.launch.py")
    second=arg(mission).validate(first)
    node,=[e for e in mission if e.kw.get("package")=="r1_mission"]
    row,=[d for d in node.kw["parameters"] if isinstance(d,dict) and "f429_speed_scale" in d]
    scale=row["f429_speed_scale"]
    assert scale.args[0].args==("f429_speed_scale",)
    assert scale.kw["value_type"] is float and scale.kw["value_type"](second)==float(value)
    assert row["enable_station_ops"].kw["value_type"] is bool
    assert hashlib.sha256(FULL.read_bytes()).hexdigest()==PIN


@pytest.mark.parametrize("value",["0.0","0.94","0.96","1.00","1.1","nan"])
def test_new_launch_refuses_unknown_speed(launch,value):
    for entry in ("stations92.launch.py","mission.launch.py"):
        with pytest.raises(ValueError,match="f429_speed_scale"):
            arg(launch(MISSION/"launch"/entry)).validate(value)


def test_unpinned_bringup_does_not_execute(launch,monkeypatch,tmp_path):
    bad=tmp_path/"launch"/FULL.name
    bad.parent.mkdir()
    bad.write_text("raise AssertionError('must not execute')",encoding="utf8")
    monkeypatch.setattr(sys.modules["ament_index_python.packages"],"get_package_share_directory",lambda p:str(tmp_path))
    with pytest.raises(RuntimeError,match="固定基线"):
        launch(MISSION/"launch"/"stations92.launch.py")

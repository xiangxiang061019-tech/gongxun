"""Check reference UI inheritance and native/shared-port transaction contracts."""
import copy
import math
from pathlib import Path
import struct
import sys
import time
from types import SimpleNamespace
import unittest
from unittest import mock
sys.dont_write_bytecode=True
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))
from navigation.navigation_window import ReferenceNavigationWindow
from navigation.navigation_transfer import SharedReferenceTransport, frame_bytes
from rk.rk_serial import RkSerial
from reference_planner.gui import PathPlannerApp
from reference_planner.map_config import make_default_map
from reference_planner.mission import plan_task_route
from reference_planner.export import build_route_document
from reference_planner.route_transfer import decode_route_frames
from reference_planner.serial_protocol import Frame
import chassis.chassis_page as rk_upper_gui


class V:
    def __init__(self,value):self.value=value
    def get(self):return self.value
    def set(self,value):self.value=value


def transport():
    serial=SimpleNamespace(is_open=True,frames=[])
    def write(frame):
        serial.frames.append(frame)
        return len(frame)
    serial.write = write
    host=SimpleNamespace(ser=serial,rk=RkSerial(serial, sequence=5),last_status={'ops_flags':3},
                         last_rx_time=time.monotonic(),estop_state=False,enable_var=V(False),
                         route_mode=False,zero_all=lambda:None)
    events=[]
    return SharedReferenceTransport(host,events.append),host,events


class ReferenceNavigationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.results={zone:plan_task_route(make_default_map(),start) for zone,start in ((1,(2250.,150.)),(2,(150.,150.)))}
    def test_ui_inherits_reference_map_details_obstacle_and_export_methods(self):
        self.assertTrue(issubclass(ReferenceNavigationWindow,PathPlannerApp))
        self.assertIs(ReferenceNavigationWindow._draw_task_route,PathPlannerApp._draw_task_route)
        self.assertIs(ReferenceNavigationWindow._export,PathPlannerApp._export)
        self.assertIs(ReferenceNavigationWindow._draw_execution_waypoints,PathPlannerApp._draw_execution_waypoints)
    def test_complete_reference_missions_preserve_eight_stage_actions_and_corners(self):
        for zone,result in self.results.items():
            self.assertTrue(result.success,result.reason)
            self.assertLessEqual(len(result.execution_waypoints),128)
            self.assertEqual([p.action for p in result.waypoints],['SCAN_QR','PICK_RAW','PLACE_ROUGH','PLACE_STORAGE','PICK_RAW','PLACE_ROUGH','PLACE_STORAGE','FINISH'])
            self.assertTrue(any('TURN_IN_PLACE' in p.flags for p in result.execution_waypoints))
            self.assertEqual(result.start_pose.point_mm,(150.,150.) if zone==2 else (2250.,150.))
    def test_turntable_is_included_in_generic_return_planning(self):
        m=make_default_map()
        self.assertFalse(m.can_place_robot((2250,1200)))
        self.assertTrue(m.can_place_robot((2110,1200)))
    def test_outer_frame_uses_existing_protocol_sequence_length_and_crc(self):
        t,host,_=transport();t.calibrate(150,150,0,2)
        raw=host.ser.frames[-1]
        self.assertEqual(raw[:4],b'\xa5\x5a\x01\x29')
        self.assertEqual(int.from_bytes(raw[4:6],'little'),5)
        self.assertEqual(raw[8],0x20)
        self.assertEqual(int.from_bytes(raw[-2:],'little'),rk_upper_gui.crc16_ccitt(raw[2:-2]))
        self.assertFalse(t.calibrated)
        t.receive(0x36,bytes((0x20,0,0,0)));self.assertTrue(t.calibrated)
    def test_full_reference_wire_semantics_survive_a5_adapter(self):
        t,host,_=transport();t.calibrated=True
        t.send_route(self.results[2],route_id=71)
        operations=copy.deepcopy(t.operations)
        decoded=decode_route_frames([Frame(op,p) for op,p in operations])
        self.assertEqual(decoded.route_id,71)
        self.assertEqual(len(decoded.waypoints),len(self.results[2].execution_waypoints))
        self.assertTrue(all(len(p)<=95 for op,p in operations))
        self.assertEqual([set(p['flags']) for p in decoded.waypoints],
                         [set(p.flags)|({'REVERSE'} if p.motion=='REVERSE' else set())
                          for p in self.results[2].execution_waypoints])
        self.assertTrue(all(p['timeout_ms']==120000 for p in decoded.waypoints))
        self.assertTrue(all(p['acceptance_mm']==4 for p in decoded.waypoints if 'STOP_ACTION' in p['flags']))
    def test_ack_transaction_rejects_wrong_route_and_early_commit(self):
        t,host,_=transport();t.calibrated=True;t.send_route(self.results[2],route_id=17)
        t.receive(0x36,bytes((0x32,0,17,0)));self.assertIsNone(t.committed_id)
        t.receive(0x36,bytes((0x30,0,18,0)));self.assertEqual(t.pending,0x30)
        while t.pending is not None:
            op=t.pending;t.receive(0x36,bytes((op,0,17,0)))
        self.assertEqual(t.committed_id,17)
    def test_extended_corner_fields_survive_shared_port_protocol(self):
        document={'schema':'mission-route','version':3,'waypoints':[{'x_mm':1200,'y_mm':1200,'yaw_deg':0,'timeout_ms':120000,
                    'acceptance_mm':25,'flags':['PASS_THROUGH','PIVOT_BR_CW'],
                    'action':'NONE','action_arg':0,'stage_id':2,'motion':'FORWARD',
                    'corner_radius_mm':240,'corner_sweep_deg':-90,'entry_length_mm':0}]}
        t,host,_=transport();t.calibrated=True;t.send_route(document,route_id=8)
        decoded=decode_route_frames([Frame(op,p) for op,p in t.operations])
        self.assertEqual(decoded.waypoints[0]['corner_radius_mm'],240)
        self.assertEqual(decoded.waypoints[0]['corner_sweep_deg'],-90)
    def test_nack_and_timeout_cannot_enable_start(self):
        for timeout in (True,False):
            t,host,_=transport();t.calibrated=True;t.send_route(self.results[2],route_id=19)
            if timeout:
                with mock.patch('navigation.navigation_transfer.time.monotonic',return_value=t.deadline+1):t.poll()
            else:t.receive(0x37,bytes((0x30,3,19,0)))
            with self.assertRaises(RuntimeError):t.send_route_start(19)
            self.assertIsNone(t.committed_id)
    def test_start_respects_estop_and_stale_pose_then_enables_zero_heartbeat(self):
        t,host,_=transport();t.committed_id=3;t.calibrated=True
        host.estop_state=True
        with self.assertRaises(RuntimeError):t.send_route_start(3)
        self.assertFalse(host.ser.frames)
        host.estop_state=False;host.last_rx_time-=2
        with self.assertRaises(RuntimeError):t.send_route_start(3)
        host.last_rx_time=time.monotonic();t.send_route_start(3)
        self.assertEqual(host.ser.frames[0][3],0x01)
        self.assertEqual(host.ser.frames[0][8+12],1)
        self.assertEqual(host.ser.frames[1][8],0x33)
        self.assertFalse(t.active)
        t.receive(0x36,bytes((0x33,0,3,0)));self.assertTrue(t.active)
    def test_shared_port_close_never_closes_chassis_lease(self):
        t,host,_=transport();t.close();self.assertTrue(host.ser.is_open)
    def test_stop_supersedes_incomplete_upload(self):
        t,host,_=transport();t.calibrated=True;t.send_route(self.results[2],route_id=7)
        t.send_route_cancel(7)
        self.assertEqual(t.pending,0x34)
        self.assertFalse(t.active)

    def test_pending_upload_rejects_start_without_side_effects(self):
        t,host,_=transport();t.calibrated=True;t.committed_id=9;t.pending=0x31
        with self.assertRaises(RuntimeError):t.send_route_start(9)
        self.assertFalse(host.ser.frames)
        self.assertFalse(host.route_mode)
    def test_start_timeout_cancels_possibly_started_car_and_releases_controls(self):
        t,host,events=transport();t.calibrated=True;t.committed_id=9
        t.send_route_start(9)
        with mock.patch('navigation.navigation_transfer.time.monotonic',return_value=t.deadline+1):t.poll()
        self.assertFalse(host.route_mode)
        self.assertFalse(host.enable_var.get())
        self.assertIsNone(t.committed_id)
        self.assertEqual(events[-1].payload[0],0x33)
        self.assertEqual(host.ser.frames[-2][8],0x34)
        self.assertEqual(host.ser.frames[-1][3],0x01)
    def test_completion_and_fault_status_release_navigation_ownership(self):
        for state in (2,3):
            t,host,_=transport();t.calibrated=True;t.committed_id=9
            t.send_route_start(9);t.receive(0x36,bytes((0x33,0,9,0)))
            payload=bytearray(24);payload[0]=state;payload[19]=1
            t.receive(0x38,payload)
            self.assertFalse(t.active)
            self.assertFalse(host.route_mode)
    def test_invalidated_base_cannot_restart_committed_route(self):
        t,host,_=transport();t.calibrated=True;t.committed_id=9
        t.receive(0x38,bytes(24))
        with self.assertRaises(RuntimeError):t.send_route_start(9)
        self.assertFalse(host.ser.frames)
    def test_host_heartbeat_never_injects_manual_speeds_during_reference_route(self):
        from test_waypoint_regression import make_app
        host=make_app();host.wp_running=False;host.route_mode=True
        host.send_command()
        raw=host.ser.frames[-1]
        self.assertEqual(struct.unpack_from('<iii',raw,8),(0,0,0))
        self.assertEqual(raw[20],1)
        host.enable_var.set(False);host.send_command()
        self.assertEqual(host.ser.frames[-1][20],0)


if __name__=='__main__':unittest.main(verbosity=2)

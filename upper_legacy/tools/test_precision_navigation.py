"""Precision regressions using actual planner/window methods and fake I/O."""
import json
import math
from pathlib import Path
import sys
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest import mock

sys.dont_write_bytecode=True
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))
import navigation.navigation_map as nav_map
import navigation.navigation_debug as nav_debug
from navigation.navigation_transfer import RouteUploader,BEGIN,POINT,COMMIT,ACK,NACK


class Value:
    def __init__(self,value=None): self.value=value
    def get(self): return self.value
    def set(self,value): self.value=value


def window():
    w=nav_debug.NavDebugWindow.__new__(nav_debug.NavDebugWindow)
    w.frames=[]
    w.logs=[]
    w.log=w.logs.append
    w._append_log=w.log
    w._send=lambda op,p=b'': w.frames.append((op,bytes(p))) or True
    w._refresh_tree=lambda:None
    w._route_active=False
    w._pending_start=False
    w._points=[]
    w._planned=[]
    w._points_ops=False
    w._points_bytes=[]
    w._upload_payloads=[]
    w._uploaded_points=[]
    w._upload_state='idle'
    w._next_route_id=10
    w._start_zone=2
    w._plan_start=None
    w._calib=(0.,0.,0.,150.,2250.,0.)
    w._sx=w._sy=1.
    w._mirror=False
    w.ack_var=Value()
    w.heading_var=Value('0 朝场地右方')
    w.sx_var=w.sy_var=Value(0)
    w.mirror_var=Value(0)
    w.app=SimpleNamespace(last_status={'x_mm':0,'y_mm':0,'yaw_mdeg':0,'ops_flags':3},
                          last_rx_time=time.monotonic(),estop_state=False,
                          route_mode=False,enable_var=Value(True),zero_all=lambda:None)
    w._uploader=RouteUploader(w._send)
    return w


class RouteGeometryTests(unittest.TestCase):
    def test_missions_use_safe_turns_and_no_long_lateral_travel(self):
        for zone in (1,2):
            for heading in (0.,90.,180.,-90.):
                with self.subTest(zone=zone,heading=heading):
                    dock=nav_map.START_DOCK[zone]
                    previous=(*dock[:2],heading)
                    points,targets=nav_map.plan_mission(zone,current_pose=previous)
                    self.assertIsNotNone(points,targets)
                    self.assertLessEqual(len(points),64)
                    planner=nav_map.FieldPlanner()
                    for p in points:
                        self.assertTrue(planner.can_place_robot(*p[:3]),p)
                        d=math.hypot(p[0]-previous[0],p[1]-previous[1])
                        turn=abs(nav_map.wrap_angle(p[2]-previous[2]))
                        if turn>1e-5:
                            self.assertLess(d,1e-5,(previous,p))
                            self.assertTrue(planner.can_rotate_robot(*p[:2]),p)
                        elif d>1e-5:
                            self.assertTrue(planner.segment_clear(previous,p,p[2]))
                            a=math.radians(p[2])
                            lateral=abs(-math.sin(a)*(p[0]-previous[0])+math.cos(a)*(p[1]-previous[1]))
                            self.assertLessEqual(lateral,100.00001,(previous,p))
                            if lateral>1e-5:
                                self.assertLessEqual(d,nav_map.CONNECT_MM+1e-5)
                        previous=p
                    self.assertEqual(points[-1][:3],dock)

    def test_start_anchors_are_exact_zone_centers(self):
        for zone,rect in ((1,nav_map.START_ZONE_1),(2,nav_map.START_ZONE_2)):
            x,y,yaw=nav_map.START_DOCK[zone]
            self.assertEqual((x,y),((rect[0]+rect[2])/2,(rect[1]+rect[3])/2))
            self.assertEqual(x-150,rect[0])
            self.assertEqual(y+150,rect[3])

    def test_old_rough_point_is_rejected_by_full_body(self):
        p=nav_map.FieldPlanner()
        self.assertFalse(p.can_place_robot(1200,2115,180))
        self.assertTrue(p.can_place_robot(*nav_map.STATIONS['粗加工2']))
        self.assertFalse(p.can_place_robot(75,500,0))

    def test_turn_requires_room_for_diagonal_sweep(self):
        p=nav_map.FieldPlanner()
        self.assertTrue(p.can_rotate_robot(1200,1200))
        self.assertFalse(p.can_rotate_robot(1200,600))
        self.assertFalse(p.can_rotate_robot(150,2250))

    def test_unknown_heading_and_invalid_target_are_not_silently_snapped(self):
        points,error=nav_map.plan_waypoints([(1200,1200,0,1,60,4)],(150,2250))
        self.assertIsNone(points)
        points,error=nav_map.plan_waypoints([(1200,2115,180,1,60,4)],(1200,1200,0))
        self.assertIsNone(points)
        self.assertIn('外廓',error)

    def test_taught_long_leg_uses_travel_heading_before_station_heading(self):
        previous=(0.,0.,0.)
        points=nav_map.prepare_taught_route([(1000.,0.,0.,1,60.,4.)],previous)
        for p in points:
            dx,dy=p[0]-previous[0],p[1]-previous[1]
            if math.hypot(dx,dy)>100:
                a=math.radians(p[2])
                self.assertAlmostEqual(math.cos(a)*dx+math.sin(a)*dy,0.)
                self.assertEqual(nav_map.wrap_angle(p[2]-previous[2]),0.)
            elif abs(nav_map.wrap_angle(p[2]-previous[2]))>1e-5:
                self.assertEqual((dx,dy),(0.,0.))
            previous=p
        self.assertEqual(points[-1][:3],(1000.,0.,0.))


class FrameTests(unittest.TestCase):
    def test_round_trip_and_heading_match_for_axis_and_mirror_settings(self):
        w=window()
        for a0 in (-179.,0.,43.,179.):
            for h0 in (0.,37.,90.,180.):
                for sx in (-1.,1.):
                    for sy in (-1.,1.):
                        for mirror in (False,True):
                            w._calib=(37.,-19.,a0,150.,2250.,h0)
                            w._sx,w._sy,w._mirror=sx,sy,mirror
                            for heading in (-90.,0.,37.,90.,180.):
                                x=150+100*math.cos(math.radians(heading))
                                y=2250+100*math.sin(math.radians(heading))
                                ox,oy,oa=w._field_to_ops(x,y,heading)
                                fx,fy=w._ops_to_field(ox,oy)
                                self.assertAlmostEqual(fx,x)
                                self.assertAlmostEqual(fy,y)
                                self.assertAlmostEqual((ox-37)/100,math.sin(math.radians(oa)))
                                self.assertAlmostEqual((oy+19)/100,-math.cos(math.radians(oa)))
                            self.assertAlmostEqual(nav_map.wrap_angle(w._field_to_ops(150,2250,h0)[2]-a0),0)

    def test_field_planner_receives_transformed_live_pose(self):
        w=window()
        w._points=[(1200,1200,0,1,60,4)]
        with mock.patch.object(nav_map,'plan_waypoints',return_value=([(1200,1200,0,1,60,4)],'')) as plan:
            w._plan()
        self.assertEqual(plan.call_args.args[1],(150.,2250.,0.))

    def test_stale_or_uncalibrated_pose_cannot_prepare_field_upload(self):
        w=window()
        w._points=[(1200,1200,0,1,60,4)]
        w._calib=None
        w._upload()
        self.assertFalse(w.frames)
        w._calib=(0,0,0,150,2250,0)
        w.app.last_rx_time-=2
        w._upload()
        self.assertFalse(w.frames)

    def test_teaching_cannot_mix_with_field_coordinates(self):
        w=window()
        w._points=[(1200,1200,0,1,60,4)]
        w._record_point()
        self.assertEqual(len(w._points),1)
        self.assertFalse(w._points_ops)

    def test_ops_session_loss_invalidates_old_calibration_and_upload(self):
        w=window()
        w._uploader.state='ready'
        w._points_bytes=[bytes(20)]
        w._check_reference_status({'ops_flags':0,'uptime_ms':100})
        self.assertIsNone(w._calib)
        self.assertFalse(w._points_bytes)

    def test_board_restart_invalidates_old_calibration(self):
        w=window()
        w._calib_last_uptime=1000
        w._check_reference_status({'ops_flags':3,'uptime_ms':10})
        self.assertIsNone(w._calib)

    def test_json_export_shape_can_be_imported(self):
        w=window()
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'route.json'
            path.write_text(json.dumps({'map_frame':nav_map.MAP_FRAME,'coordinates':'field','points':[{'x':1200,'y':1200,'yaw':90}]}),encoding='utf-8')
            with mock.patch.object(nav_debug.filedialog,'askopenfilename',return_value=str(path)):
                w._import_json()
        self.assertEqual(w._points[0][:3],(1200.,1200.,90.))


class TransferTests(unittest.TestCase):
    def test_commit_ack_is_required_for_ready(self):
        sent=[]
        u=RouteUploader(lambda op,p: sent.append((op,p)) or True)
        u.start([bytes(20)],7,0.)
        self.assertEqual(sent[-1][0],BEGIN)
        self.assertFalse(u.acknowledge(ACK,bytes([COMMIT,0]),0.1))
        self.assertEqual(u.state,'uploading')
        u.acknowledge(ACK,bytes([BEGIN,0]),0.1)
        u.poll(0.2)
        self.assertEqual(sent[-1][0],POINT)
        u.acknowledge(ACK,bytes([POINT,0]),0.3)
        u.poll(0.4)
        self.assertEqual(sent[-1][0],COMMIT)
        self.assertEqual(u.state,'uploading')
        u.acknowledge(ACK,bytes([COMMIT,0]),0.5)
        self.assertEqual(u.state,'ready')

    def test_nack_and_timeout_block_start(self):
        for timeout in (False,True):
            w=window()
            w._uploader.start([bytes(20)],1,0.)
            if timeout:
                w._uploader.poll(2.)
            else:
                w._uploader.acknowledge(NACK,bytes([BEGIN,3]),0.1)
            w._start()
            self.assertEqual(w._uploader.state,'error')
            self.assertFalse(any(op==nav_debug.MSG_START for op,p in w.frames))

    def test_editing_invalidates_confirmed_route(self):
        w=window()
        w._uploader.state='ready'
        w._points_bytes=[bytes(20)]
        w._clear_points()
        w._start()
        self.assertFalse(w._points_bytes)
        self.assertFalse(w.frames)

    def test_start_does_not_clear_emergency_stop(self):
        w=window()
        w._uploader.state='ready'
        w._points_bytes=[bytes(20)]
        w._uploaded_points=[(0,0,0,1,60,4)]
        w.app.estop_state=True
        w._start()
        self.assertTrue(w.app.estop_state)
        self.assertFalse(w.frames)

    def test_start_waits_for_ack_and_sends_enabled_zero_heartbeat_first(self):
        w=window()
        w._uploader.state=w._upload_state='ready'
        w._points_bytes=[bytes(20)]
        w._uploaded_points=[(0,0,0,1,60,4)]
        w._start()
        self.assertEqual([op for op,p in w.frames],[0x01,nav_debug.MSG_START])
        self.assertEqual(w.frames[0][1][12],1)
        self.assertTrue(w._pending_start)
        self.assertFalse(w._route_active)
        w._on_ack(ACK,bytes([nav_debug.MSG_START,0]))
        self.assertFalse(w._pending_start)
        self.assertTrue(w._route_active)

    def test_route_upload_is_nonblocking_and_uses_raw_point_bytes(self):
        w=window()
        w._points_ops=True
        w._points=[(0,0,-180,1,60,4)]
        with mock.patch.object(nav_debug.time,'sleep',side_effect=AssertionError('blocking upload')):
            w._upload()
        self.assertEqual([op for op,p in w.frames],[BEGIN])
        self.assertEqual(int.from_bytes(w._upload_payloads[0][8:12],'little',signed=True),-180000)
        self.assertFalse(w._points_bytes)


if __name__=='__main__':
    unittest.main(verbosity=2)

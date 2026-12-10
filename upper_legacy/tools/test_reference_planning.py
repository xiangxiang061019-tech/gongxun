"""Reference map, trajectory geometry, wire ownership and migration checks."""
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest import mock
sys.dont_write_bytecode=True
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))
import navigation.navigation_map as nav_map
import navigation.navigation_debug as nav_debug
from navigation.navigation_service import reference_map, local_trajectory, local_wire, MAP_FRAME
from reference_planner.map_config import make_default_map
from navigation.navigation_transfer import RouteUploader,BEGIN,POINT,LOCAL_CHUNK,COMMIT,ACK,NACK
from test_precision_navigation import window


class ReferencePlanningTests(unittest.TestCase):
    def tearDown(self):
        nav_map.CLOSURES.clear()

    def test_map_geometry_matches_reference_without_rotation(self):
        reference=make_default_map()
        for name,rect in reference.station_regions.items():
            self.assertEqual(nav_map.ZONES[name],nav_map._rect_tuple(rect))
        self.assertEqual(nav_map.START_DOCK[2][:2],(150.,150.))
        self.assertEqual(nav_map.START_DOCK[1][:2],(2250.,150.))
        self.assertEqual(nav_map.RAW_DISK,(*reference.semicircle_regions['原料区'].center_mm,150.))
        self.assertEqual(reference_map().config.robot_width_mm,300)
        self.assertEqual(reference_map().config.robot_length_mm,300)

    def test_reference_astar_is_used_for_unobstructed_corridor(self):
        p=nav_map.FieldPlanner()
        path=p.plan_poses((500,300,0),(1200,300,0))
        self.assertIsNotNone(path)
        self.assertEqual(p.last_backend,'reference_xy_astar')
        self.assertEqual(path[-1],(1200.,300.,0.))

    def test_exact_endpoint_next_to_blocked_rounded_cell_still_plans(self):
        p=nav_map.FieldPlanner()
        self.assertIsNotNone(p.plan_poses((375,375,0),(1150,375,0)))

    def test_channel_blockage_changes_route_and_cannot_be_crossed(self):
        nav_map.toggle_blockage(1200,600)
        self.assertEqual(len(nav_map.CLOSURES),1)
        p=nav_map.FieldPlanner()
        self.assertFalse(p.segment_clear((1200,300),(1200,1200),90))
        points=p.plan_poses((500,300,0),(1200,1200,90))
        self.assertIsNotNone(points,p.last_error)
        for a,b in zip(points,points[1:]):
            if math.dist(a[:2],b[:2])>0:
                self.assertTrue(p.segment_clear(a,b,b[2]))

    def test_trajectory_retimes_long_legs_and_keeps_zero_endpoint_speed(self):
        for length in (10,100,1000,2000):
            samples=local_trajectory((0,0,0),(length,0,0))
            self.assertEqual(len(samples),8)
            self.assertEqual(samples[0].t_ms,0)
            self.assertGreaterEqual(samples[-1].t_ms,1000*length/120)
            self.assertEqual(samples[0].vx_mm_s,0)
            self.assertEqual(samples[-1].vx_mm_s,0)
            for a,b in zip(samples,samples[1:]):
                self.assertLess(a.t_ms,b.t_ms)
                self.assertLessEqual(math.hypot(b.vx_mm_s,b.vy_mm_s),120.001)
                self.assertLessEqual(abs(b.vx_mm_s-a.vx_mm_s)/((b.t_ms-a.t_ms)/1000),100.1)

    def test_turn_uses_shortest_yaw_and_rejects_boundary_sweep(self):
        samples=local_trajectory((0,0,179),(0,0,-179))
        self.assertAlmostEqual(samples[-1].yaw_deg,181)
        self.assertTrue(all(s.x_mm==s.y_mm==0 for s in samples))
        with self.assertRaises(ValueError):
            local_trajectory((150,150,0),(150,150,90),checker=nav_map.FieldPlanner())

    def test_wire_preserves_field_ops_positions_headings_and_velocity(self):
        w=window()
        w._calib=(37.,-19.,43.,150.,150.,0.)
        start=(400.,300.,0.);end=(1000.,300.,0.)
        field=local_trajectory(start,end)
        ops=local_trajectory(start,end,to_ops=w._field_to_ops)
        for a,b in zip(field,ops):
            self.assertAlmostEqual(w._ops_to_field(b.x_mm,b.y_mm)[0],a.x_mm)
            self.assertAlmostEqual(w._ops_to_field(b.x_mm,b.y_mm)[1],a.y_mm)
            self.assertAlmostEqual(math.hypot(a.vx_mm_s,a.vy_mm_s),math.hypot(b.vx_mm_s,b.vy_mm_s))
        self.assertTrue(all(len(b)==28 for b in local_wire(start,end)))

    def test_local_chunks_fit_96_byte_protocol_and_commit_covers_samples(self):
        samples=local_wire((0,0,0),(1000,0,0))
        point=nav_debug.pack_point(0,1000,0,0,0x11,1200,4)
        frames=[];u=RouteUploader(lambda op,p:frames.append((op,p)) or True,gap_s=0)
        u.start([point],12,0,trajectories=[samples])
        now=0
        while u.state=='uploading':
            self.assertLessEqual(len(frames[-1][1]),96)
            self.assertNotEqual(u.state,'ready')
            op=u.pending
            now+=.1
            u.acknowledge(ACK,bytes([op,0]),now);u.poll(now)
        self.assertEqual(u.state,'ready')
        self.assertEqual([op for op,p in frames],[BEGIN,POINT,LOCAL_CHUNK,LOCAL_CHUNK,LOCAL_CHUNK,COMMIT])
        expected=(sum(point)+sum(sum(s) for s in samples))&0xffff
        self.assertEqual(int.from_bytes(frames[-1][1],'little'),expected)

    def test_local_chunk_nack_prevents_commit_and_start(self):
        samples=local_wire((0,0,0),(1000,0,0))
        point=nav_debug.pack_point(0,1000,0,0,0x11,1200,4)
        sent=[];u=RouteUploader(lambda op,p:sent.append(op) or True,gap_s=0)
        u.start([point],1,0,trajectories=[samples])
        for op in (BEGIN,POINT):
            u.acknowledge(ACK,bytes([op,0]),.1);u.poll(.2)
        u.acknowledge(NACK,bytes([LOCAL_CHUNK,6]),.3)
        self.assertEqual(u.state,'error')
        self.assertNotIn(COMMIT,sent)

    def test_old_field_json_is_rejected_and_ops_teaching_stays_available(self):
        w=window()
        with tempfile.TemporaryDirectory() as directory:
            file=Path(directory)/'points.json'
            file.write_text(json.dumps({'coordinates':'field','points':[[1200,1200,0]]}),encoding='utf-8')
            with mock.patch.object(nav_debug.filedialog,'askopenfilename',return_value=str(file)):
                w._import_json()
            self.assertFalse(w._points)
            self.assertTrue(any('旧版' in m for m in w.logs))
            file.write_text(json.dumps({'coordinates':'ops','points':[[1200,1200,0]]}),encoding='utf-8')
            with mock.patch.object(nav_debug.filedialog,'askopenfilename',return_value=str(file)):
                w._import_json()
            self.assertTrue(w._points_ops)
            self.assertEqual(len(w._points),1)


if __name__=='__main__':
    unittest.main(verbosity=2)

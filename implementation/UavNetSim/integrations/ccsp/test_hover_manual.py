"""Manual input watchdog, movement limits and perception recovery."""
import math
import os
from pathlib import Path
import sys
import tempfile
import time
import unittest
from unittest.mock import patch
sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'artifacts/vision-deps'))
import numpy as np
from hover_manual import ManualControl, measurement_status, track_frame, flight_telemetry, validate_envelope
from hover_speed import DetectionTracker, RoadProjector, make_speed_estimator

BASE = np.array([[0,0,1,0],[0,1,0,0],[-1,0,0,100],[0,0,0,1]],dtype=float)

class ManualTests(unittest.TestCase):
    def test_input_watchdog_and_speed_cap(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'input';control=ManualControl(path, speed=1, vertical_speed=1)
            self.assertEqual(control.command()['velocity_ned'],[0,0,0])
            path.write_text('3 4 12 0\n')
            cmd=control.command()
            self.assertAlmostEqual(math.dist(cmd['velocity_ned'],[0,0,0]),1)
            self.assertEqual(cmd['input_status'],'ready')
            os.utime(path,(time.time()-2,time.time()-2))
            self.assertEqual(control.command()['velocity_ned'],[0,0,0])
            for bad in ('1 2', 'nan 0 0 0', '1 2 3 inf', 'broken'):
                path.write_text(bad)
                self.assertEqual(control.command()['input_status'],'input_unavailable')

    def test_independent_vertical_limit(self):
        control=ManualControl('/unused', speed=2, vertical_speed=.4)
        for value in (-30,30):
            with patch.object(control,'read_input',return_value=([30,0,value,0],'ready')):
                cmd=control.command()['velocity_ned']
                self.assertLessEqual(math.dist(cmd,[0,0,0]),2)
                self.assertAlmostEqual(abs(cmd[2]),.4)
                self.assertGreater(cmd[0],1)
        for value in (0,1.6,float('nan')):
            with self.assertRaises(ValueError):ManualControl('/unused',vertical_speed=value)

    def test_flight_telemetry_uses_image_time_and_road_plane(self):
        first=flight_telemetry(BASE,[.1,.2,3],1)
        self.assertEqual(first['height_above_road_m'],97)
        self.assertIsNone(first['speed_m_s'])
        moved=BASE.copy();moved[:3,3]+=[.3,.4,.1]
        result=flight_telemetry(moved,[.1,.2,3],1.5,
            {'camera_to_world':BASE.tolist(),'sim_time_s':1})
        self.assertAlmostEqual(result['horizontal_speed_m_s'],1)
        self.assertAlmostEqual(result['vertical_speed_m_s'],.2)
        self.assertAlmostEqual(result['height_above_road_m'],96.99)

    def test_yaw_shortest_path_and_release(self):
        control=ManualControl('/unused', speed=1);control.yaw=179
        with patch.object(control,'read_input',return_value=([0,0,0,-179],'ready')):
            self.assertAlmostEqual(control.command()['yaw_deg'],180.5)
        with patch.object(control,'read_input',return_value=([0,0,0,180.5],'ready')):
            self.assertEqual(control.command()['velocity_ned'],[0,0,0])
        self.assertEqual(ManualControl('/unused',6).speed,6)
        for speed in (0,6.1,float('nan')):
            with self.assertRaises(ValueError):ManualControl('/unused',speed)

    def test_initial_gui_heading_does_not_turn_vehicle(self):
        control=ManualControl('/unused', speed=1)
        with patch.object(control,'read_input',return_value=([0,0,0,180],'ready')):
            control.align_yaw(0)
            self.assertEqual(control.command()['yaw_deg'],0)
        with patch.object(control,'read_input',return_value=([-30,0,0,180],'ready')):
            cmd=control.command()
            np.testing.assert_allclose(cmd['velocity_ned'],[1,0,0],atol=1e-12)
            self.assertEqual(cmd['yaw_deg'],0)
        with patch.object(control,'read_input',return_value=([0,0,0,190],'ready')):
            self.assertAlmostEqual(control.command()['yaw_deg'],1.5)
        with patch.object(control,'read_input',return_value=([0,0,0,control.yaw],'input_unavailable')):
            self.assertAlmostEqual(control.command()['yaw_deg'],1.5)
        with patch.object(control,'read_input',return_value=([0,0,0,0],'input_unavailable')):
            with self.assertRaises(RuntimeError):control.align_yaw(0)

    def test_validity_envelope_and_recovery(self):
        self.assertEqual(measurement_status(BASE,BASE),'valid')
        for axis,amount,reason in ((0,51,'outside_horizontal_range'),(2,26,'outside_height_range')):
            m=BASE.copy();m[axis,3]+=amount
            self.assertEqual(measurement_status(m,BASE),reason)
        m=BASE.copy();m[2,0]=-math.cos(math.radians(19))
        self.assertEqual(measurement_status(m,BASE),'valid')
        m[2,0]=-math.cos(math.radians(21))
        self.assertEqual(measurement_status(m,BASE),'camera_tilt_exceeded')
        m=BASE.copy();m[0,0]=np.nan
        self.assertEqual(measurement_status(m,BASE),'invalid_camera_pose')
        # Pure yaw rotation is permitted.
        m=BASE.copy();m[:3,:3]=np.array([[0,-1,0],[1,0,0],[0,0,1]])@BASE[:3,:3]
        self.assertEqual(measurement_status(m,BASE),'valid')
        self.assertEqual(measurement_status(BASE,BASE),'valid')

    def test_configurable_envelope(self):
        m=BASE.copy();m[0,3]+=30;m[2,3]+=15
        self.assertEqual(measurement_status(m,BASE),'valid')
        self.assertEqual(measurement_status(m,BASE,25,10),'outside_horizontal_range')
        m[0,3]=0
        self.assertEqual(measurement_status(m,BASE,25,10),'outside_height_range')
        for horizontal,height in ((float('nan'),20),(101,20),(50,41),(50,0)):
            with self.assertRaises(ValueError):validate_envelope(horizontal,height)
        m[0,3]=50;m[2,3]=120
        self.assertEqual(measurement_status(m,BASE),'valid')
        m[0,3]+=.001
        self.assertEqual(measurement_status(m,BASE),'outside_horizontal_range')

    def test_invalid_interval_clears_speeds_without_reusing_ids(self):
        for mode in ('regression','kalman'):
            tracker=DetectionTracker(stabilize_camera=True)
            history=make_speed_estimator(mode)
            projector=RoadProjector(1000,1000,90,BASE,[0,0,0])
            tracker.identity.next_id=17
            history.update(0,[{'track_id':16,'bbox':[490,490,510,510]}],projector)
            frame={'sim_time_s':.1,'measurement_status':'outside_horizontal_range'}
            raw,tracks=track_frame(tracker,history,frame,projector,None,[])
            self.assertEqual((raw,tracks),([],[]))
            self.assertEqual(tracker.identity.next_id,17)
            self.assertFalse(getattr(history,'histories',getattr(history,'states',{})))
            for i in range(2,20):
                t=i*.1;frame={'sim_time_s':t,'measurement_status':'valid'}
                _,tracks=track_frame(tracker,history,frame,projector,None,
                    [{'bbox':[490,490,510,510],'confidence':.9,'class_id':0}])
                rows=history.update(t,tracks,projector)
            self.assertEqual(rows[0]['track_id'],17)
            self.assertEqual(rows[0]['status'],'valid')
            self.assertAlmostEqual(rows[0]['speed_m_s'],0)

if __name__=='__main__':unittest.main()

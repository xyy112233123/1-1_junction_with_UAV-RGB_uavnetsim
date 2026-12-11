"""Physical route state machine and moving-camera Kalman regression tests."""
import unittest
import os
import sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'artifacts/vision-deps'))
os.environ.setdefault('YOLO_AUTOINSTALL','false')
import numpy as np
from hover_motion import Patrol
from hover_speed import RoadProjector, make_speed_estimator, stabilized_box, DetectionTracker, VehicleIdentity

class MotionTests(unittest.TestCase):
    def test_waypoints_are_issued_once_and_timeout(self):
        p=Patrol([2,3,-100])
        self.assertEqual(p.update(0,[2,3,-100])['target_ned'],[12,3,-100])
        self.assertIsNone(p.update(5,[6,3,-100]))
        self.assertEqual(p.update(10,[12,3,-100])['target_ned'],[2,13,-100])
        self.assertEqual(p.reached,1)
        with self.assertRaises(RuntimeError):p.update(101,[12,3,-100])

    def test_limits_and_camera_envelope(self):
        for r,s in [(4,1),(16,1),(10,0),(10,float('nan'))]:
            with self.assertRaises(ValueError):Patrol([0,0,-100],r,s)
        p=Patrol([0,0,-100]);a=np.eye(4);b=a.copy();b[0,3]=10
        p.check_camera(b,a)
        b[2,3]=4
        with self.assertRaises(RuntimeError):p.check_camera(b,a)

    def test_tracking_box_cancels_camera_translation(self):
        base=np.array([[0,0,1,10],[0,1,0,20],[-1,0,0,100],[0,0,0,1]],dtype=float)
        ref=RoadProjector(1000,1000,90,base,[0,0,0])
        shifted=base.copy();shifted[:2,3]+=[8,-6]
        src=RoadProjector(1000,1000,90,shifted,[0,0,0])
        point=src.world_to_pixel([10,20,0]);center=ref.world_to_pixel([10,20,0])
        box=[point[0]-5,point[1]-10,point[0]+5,point[1]+10]
        np.testing.assert_allclose(stabilized_box(box,src,ref),[center[0]-5,center[1]-10,center[0]+5,center[1]+10],atol=1e-8)

    def test_slow_opposing_arrival_does_not_take_departed_id(self):
        base=np.array([[0,0,1,10],[0,1,0,20],[-1,0,0,100],[0,0,0,1]],dtype=float)
        p=RoadProjector(1000,1000,90,base,[0,0,0]);h=VehicleIdentity(moving_camera=True)
        def track(raw,x,velocity):
            uv=p.world_to_pixel([x,20,0])
            return {'track_id':raw,'bbox':[uv[0]-5,uv[1]-10,uv[0]+5,uv[1]+10],
                    'appearance':[1.,0.],'identity_velocity_xy_m_s':[velocity,0.]}
        for i in range(10):old=h.update(i*.1,[track(1,10+i*.6,6)],p)[0]
        row=h.update(2,[track(2,22,-.5)],p)[0]
        self.assertNotEqual(row['track_id'],old['track_id'])

    def test_tracker_keeps_identity_and_publishes_actual_image_box(self):
        base=np.array([[0,0,1,10],[0,1,0,20],[-1,0,0,100],[0,0,0,1]],dtype=float)
        tracker=DetectionTracker(stabilize_camera=True);identities=set()
        for i in range(16):
            matrix=base.copy();matrix[0,3]+=0 if i<8 else 12
            p=RoadProjector(1000,1000,90,matrix,[0,0,0])
            uv=p.world_to_pixel([10,20,0])
            box=[uv[0]-6,uv[1]-12,uv[0]+6,uv[1]+12]
            rows=tracker.update([{'bbox':box,'confidence':.9,'class_id':0}],i*.1,p)
            if i==4:
                self.assertEqual(rows,[])
            if i>=5:
                self.assertEqual(len(rows),1)
                identities.add(rows[0]['track_id'])
                np.testing.assert_allclose(rows[0]['bbox'],box)
        self.assertEqual(len(identities),1)

    def test_partial_and_merged_boxes_do_not_poison_identity(self):
        base=np.array([[0,0,1,10],[0,1,0,20],[-1,0,0,100],[0,0,0,1]],dtype=float)
        p=RoadProjector(1000,1000,90,base,[0,0,0])
        h=VehicleIdentity(moving_camera=True)
        def track(raw, x=10., scale=1.):
            uv=p.world_to_pixel([x,20,0])
            return {'track_id':raw,'bbox':[uv[0]-5*scale,uv[1]-12*scale,
                    uv[0]+5*scale,uv[1]+12*scale], 'appearance':[1.,0.]}
        for i in range(10):
            old=h.update(i*.1,[track(1)],p)[0]
        saved=h.states[old['track_id']]['point'].copy()
        for t,scale,x in [(1.,.45,8.5),(1.1,1.8,11.)]:
            self.assertEqual(h.update(t,[track(1,x,scale)],p),[])
            np.testing.assert_allclose(h.states[old['track_id']]['point'],saved)
        recovered=h.update(2.,[track(2)],p)[0]
        self.assertEqual(recovered['track_id'],old['track_id'])
        self.assertTrue(recovered['identity_recovered'])

    def test_confirmed_stationary_vehicle_recovers_without_new_vehicle_delay(self):
        base=np.array([[0,0,1,10],[0,1,0,20],[-1,0,0,100],[0,0,0,1]],dtype=float)
        p=RoadProjector(1000,1000,90,base,[0,0,0])
        h=DetectionTracker(stabilize_camera=True)
        uv=p.world_to_pixel([10,20,0])
        t={'track_id':1,'bbox':[uv[0]-5,uv[1]-12,uv[0]+5,uv[1]+12],
           'appearance':[1.,0.]}
        for i in range(10):
            rows=h.identity.update(i*.1,[t],p)
            if rows:old=rows[0]
        returning={**t,'track_id':99,'pending_raw':True}
        confirmed=h.confirm_tracks(1.5,[returning],p)
        self.assertEqual(len(confirmed),1)
        self.assertEqual(h.identity.update(1.5,confirmed,p)[0]['track_id'],old['track_id'])
        stranger={**t,'track_id':100,'appearance':[0.,1.]}
        self.assertEqual(h.confirm_tracks(1.6,[stranger],p),[])

    def test_known_raw_track_can_accelerate_during_partial_box_gap(self):
        base=np.array([[0,0,1,10],[0,1,0,20],[-1,0,0,100],[0,0,0,1]],dtype=float)
        p=RoadProjector(1000,1000,90,base,[0,0,0]);h=VehicleIdentity(moving_camera=True)
        def track(x):
            uv=p.world_to_pixel([x,20,0])
            return {'track_id':1,'bbox':[uv[0]-5,uv[1]-12,uv[0]+5,uv[1]+12],
                    'appearance':[1.,0.]}
        for i in range(10):old=h.update(i*.1,[track(10)],p)[0]
        returned=h.update(1.7,[track(16.5)],p)[0]
        self.assertEqual(returned['track_id'],old['track_id'])
        far=h.update(2.5,[track(50)],p)[0]
        self.assertNotEqual(far['track_id'],old['track_id'])

    def test_new_raw_fragment_does_not_create_second_vehicle(self):
        base=np.array([[0,0,1,10],[0,1,0,20],[-1,0,0,100],[0,0,0,1]],dtype=float)
        p=RoadProjector(1000,1000,90,base,[0,0,0]);h=VehicleIdentity(moving_camera=True)
        def track(raw,x=10.,y=20.,scale=1.):
            uv=p.world_to_pixel([x,y,0])
            return {'track_id':raw,'bbox':[uv[0]-5*scale,uv[1]-12*scale,
                    uv[0]+5*scale,uv[1]+12*scale],'appearance':[1.,0.]}
        for i in range(25):old=h.update(i*.1,[track(1)],p)[0]
        self.assertEqual(h.update(2.5,[track(2,x=11.2,scale=.55)],p),[])
        # An adjacent lane is a separate vehicle, even with the same colour.
        other=h.update(2.6,[track(3,y=24.,scale=.55)],p)[0]
        self.assertNotEqual(other['track_id'],old['track_id'])
        returned=h.update(2.7,[track(2)],p)[0]
        self.assertEqual(returned['track_id'],old['track_id'])

    def test_pose_compensation_for_static_and_moving_targets(self):
        base=np.array([[0,0,1,10],[0,1,0,20],[-1,0,0,100],[0,0,0,1]],dtype=float)
        for velocity in ([0,0],[3,4]):
            dynamic=make_speed_estimator('kalman');fixed=make_speed_estimator('kalman')
            initial=RoadProjector(1000,1000,90,base,[0,0,0])
            for i in range(101):
                t=i*.1;matrix=base.copy();matrix[:2,3]+=[t,-.5*t]
                angle=.01*t;c,s=np.cos(angle),np.sin(angle)
                matrix[:3,:3]=np.array([[c,-s,0],[s,c,0],[0,0,1]])@base[:3,:3]
                p=RoadProjector(1000,1000,90,matrix,[0,0,0])
                uv=p.world_to_pixel([10+velocity[0]*t,20+velocity[1]*t,0])
                tracks=[{'track_id':1,'bbox':[uv[0]-5,uv[1]-5,uv[0]+5,uv[1]+5]}]
                a=dynamic.update(t,tracks,p)[0];b=fixed.update(t,tracks,initial)[0]
            self.assertEqual(a['status'],'valid')
            self.assertAlmostEqual(a['speed_m_s'],np.linalg.norm(velocity),places=5)
            if velocity==[0,0]:self.assertGreater(b['speed_m_s'],.5)

if __name__=='__main__':unittest.main()

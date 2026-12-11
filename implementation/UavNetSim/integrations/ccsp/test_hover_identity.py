"""Identity recovery must preserve short-loss IDs without merging other cars."""
import unittest
import numpy as np
from hover_speed import VehicleIdentity, SpeedHistory, suppress_duplicate_boxes, DetectionTracker


class Plane:
    @staticmethod
    def pixel_to_world(uv):
        return np.asarray(uv,dtype=float)


def track(raw,x,y=0):
    return {'track_id':raw,'bbox':[x-.2,y-.2,x+.2,y+.2], 'confidence':.9,'class_id':0}


class IdentityTests(unittest.TestCase):
    def test_short_loss_new_raw_id_then_old_raw_id(self):
        identity=VehicleIdentity()
        first=identity.update(0,[track(1,0)],Plane())[0]['track_id']
        self.assertEqual(identity.update(.1,[],Plane()),[])
        recovered=identity.update(.2,[track(2,.1)],Plane())[0]
        self.assertEqual(recovered['track_id'],first)
        self.assertTrue(recovered['identity_recovered'])
        self.assertEqual(recovered['raw_track_id'],2)
        self.assertEqual(identity.update(.3,[track(1,.15)],Plane())[0]['track_id'],first)

    def test_motion_prediction_recovers_moving_car(self):
        identity=VehicleIdentity()
        first=identity.update(0,[track(1,0)],Plane())[0]['track_id']
        identity.update(.1,[track(1,1)],Plane())
        identity.update(.2,[track(1,2)],Plane())
        identity.update(.3,[],Plane())
        self.assertEqual(identity.update(.8,[track(20,8)],Plane())[0]['track_id'],first)

    def test_ambiguous_two_cars_are_not_merged(self):
        identity=VehicleIdentity()
        old=identity.update(0,[track(1,-.5),track(2,.5)],Plane())
        new=identity.update(.2,[track(3,0)],Plane())[0]
        self.assertNotIn(new['track_id'],[r['track_id'] for r in old])

    def test_two_new_tracks_cannot_claim_one_lost_id(self):
        identity=VehicleIdentity()
        first=identity.update(0,[track(1,0)],Plane())[0]['track_id']
        new=identity.update(.2,[track(2,-.3),track(3,.3)],Plane())
        self.assertEqual(len({r['track_id'] for r in new}),2)
        self.assertNotIn(first,[r['track_id'] for r in new])

    def test_parked_car_reacquires_after_long_camera_occlusion(self):
        identity=VehicleIdentity(moving_camera=True)
        car=lambda raw,x,colour=(1.,0.): {**track(raw,x), 'appearance':list(colour)}
        for n in range(31):
            old=identity.update(n*.1,[car(1,10)],Plane())[0]['track_id']
        returned=identity.update(18,[car(2,10.12)],Plane())[0]
        self.assertEqual(returned['track_id'],old)
        self.assertTrue(returned['identity_recovered'])

    def test_parked_car_return_with_edge_box_offset(self):
        identity=VehicleIdentity(moving_camera=True)
        car=lambda raw,x: {**track(raw,x), 'appearance':[1.,0.]}
        for n in range(31):
            old=identity.update(n*.1,[car(1,10)],Plane())[0]['track_id']
        returned=identity.update(21,[car(2,11.25)],Plane())[0]
        self.assertEqual(returned['track_id'],old)

    def test_old_parking_anchor_does_not_block_departure(self):
        identity=VehicleIdentity(moving_camera=True)
        car=lambda raw,x: {**track(raw,x), 'appearance':[1.,0.]}
        for n in range(31):
            old=identity.update(n*.1,[car(1,0)],Plane())[0]['track_id']
        for n in range(1,9):
            identity.update(3+n*.1,[car(1,n*.7)],Plane())
        returned=identity.update(4.4,[car(2,9.8)],Plane())[0]
        self.assertEqual(returned['track_id'],old)

    def test_slow_car_return_after_long_occlusion(self):
        identity=VehicleIdentity(moving_camera=True)
        car=lambda raw,x: {**track(raw,x), 'appearance':[1.,0.]}
        for n in range(31):
            old=identity.update(n*.1,[car(1,n*.1)],Plane())[0]['track_id']
        self.assertIsNone(identity.states[old]['anchor_point'])
        returned=identity.update(18,[car(2,18.)],Plane())[0]
        self.assertEqual(returned['track_id'],old)

    def test_parked_anchor_rejects_far_or_different_car(self):
        for x,colour in [(12.,(1.,0.)), (10.,(0.,1.))]:
            identity=VehicleIdentity(moving_camera=True)
            car=lambda raw,where,hue: {**track(raw,where), 'appearance':list(hue)}
            for n in range(31):
                old=identity.update(n*.1,[car(1,10,(1.,0.))],Plane())[0]['track_id']
            returned=identity.update(18,[car(2,x,colour)],Plane())[0]
            self.assertNotEqual(returned['track_id'],old)

    def test_parked_raw_id_jump_to_neighbor_uses_spatial_anchor(self):
        identity=VehicleIdentity(moving_camera=True)
        car=lambda raw,x: {**track(raw,x), 'appearance':[1.,0.]}
        for n in range(31):
            rows=identity.update(n*.1,[car(1,0),car(2,2.6)],Plane())
        first,second=[row['track_id'] for row in rows]
        resumed=identity.update(3.1,[car(1,2.6)],Plane())[0]
        self.assertEqual(resumed['track_id'],second)
        self.assertNotEqual(resumed['track_id'],first)

    def test_raw_id_jump_after_camera_gap_needs_appearance(self):
        for colour,same in [([1.,0.],True),([0.,1.],False)]:
            identity=VehicleIdentity(moving_camera=True)
            for n in range(10):
                old=identity.update(n*.1,[{**track(7,n*.5),'appearance':[1.,0.]}],Plane())[0]['track_id']
            returned=identity.update(2.,[{**track(7,10.),'appearance':colour}],Plane())[0]
            self.assertEqual(returned['track_id']==old,same)

    def test_evaluation_rejects_overlap_with_distant_vehicle(self):
        from evaluate_hover_speed import associate
        observed=[{'bbox':[0,0,10,10], 'world_xy_m':[0.,0.]}]
        distant=[{'image_bbox':[0,0,10,10], 'xyz':[3.2,0.,0.]}]
        nearby=[{'image_bbox':[0,0,10,10], 'xyz':[.8,0.,0.]}]
        self.assertEqual(associate(observed,distant),[])
        self.assertEqual(associate(observed,nearby),[(0,0)])

    def test_expiry_and_impossible_jump_get_new_id(self):
        for timestamp,x in [(2.,0),(.1,10)]:
            identity=VehicleIdentity()
            first=identity.update(0,[track(1,0)],Plane())[0]['track_id']
            self.assertNotEqual(identity.update(timestamp,[track(1,x)],Plane())[0]['track_id'],first)

    def test_recovered_identity_does_not_reuse_stale_speed(self):
        identity,history=VehicleIdentity(),SpeedHistory()
        for t in [0,.1,.2,.3,.4]:
            row=history.update(t,identity.update(t,[track(1,0)],Plane()),Plane())[0]
        self.assertEqual(row['status'],'valid')
        self.assertEqual(history.update(.5,identity.update(.5,[],Plane()),Plane()),[])
        row=history.update(.9,identity.update(.9,[track(2,0)],Plane()),Plane())[0]
        self.assertEqual(row['track_id'],1)
        self.assertEqual(row['status'],'warming_up')
        self.assertIsNone(row['speed_m_s'])

    def test_cross_class_duplicate_suppression_preserves_neighbor(self):
        boxes=[{'bbox':[0,0,10,10],'confidence':.9,'class_id':0},
               {'bbox':[.1,.1,10.1,10.1],'confidence':.8,'class_id':1},
               {'bbox':[12,0,22,10],'confidence':.7,'class_id':0}]
        self.assertEqual(suppress_duplicate_boxes(boxes),[boxes[0],boxes[2]])

    def test_full_vehicle_box_replaces_front_and_rear(self):
        boxes=[{'bbox':[0,0,20,50],'confidence':.35,'class_id':0},
               {'bbox':[1,0,19,23],'confidence':.8,'class_id':0},
               {'bbox':[0,20,20,50],'confidence':.9,'class_id':0},
               {'bbox':[24,0,44,50],'confidence':.85,'class_id':0}]
        original=[dict(x) for x in boxes]
        kept=suppress_duplicate_boxes(boxes)
        self.assertEqual(len(kept),2)
        self.assertEqual(kept[0]['bbox'],boxes[0]['bbox'])
        self.assertEqual(kept[0]['confidence'],.9)
        self.assertEqual(boxes,original)

    def test_moderate_overlap_neighbors_remain_separate(self):
        boxes=[{'bbox':[0,0,20,50],'confidence':.9,'class_id':0},
               {'bbox':[15,0,35,50],'confidence':.8,'class_id':0}]
        self.assertEqual(suppress_duplicate_boxes(boxes),boxes)

    def test_rejected_raw_alias_does_not_cause_repeated_id_changes(self):
        identity=VehicleIdentity()
        identity.update(0,[track(1,0)],Plane())
        new_id=identity.update(.1,[track(1,10)],Plane())[0]['track_id']
        for t in [.2,.3,.4]:
            self.assertEqual(identity.update(t,[track(1,10)],Plane())[0]['track_id'],new_id)

    def test_new_track_requires_confirmation_and_short_loss_keeps_it(self):
        detector=DetectionTracker.__new__(DetectionTracker)
        detector.track_confirmation={}
        detector.new_track_confirmations=5
        self.assertEqual(detector.confirm_tracks(0,[track(1,0)]),[])
        self.assertEqual(detector.confirm_tracks(.1,[track(1,0),track(2,5)]),[])
        self.assertEqual(detector.confirm_tracks(.2,[track(1,0)]),[])
        self.assertEqual(detector.confirm_tracks(.3,[track(1,0)]),[])
        self.assertEqual([t['track_id'] for t in detector.confirm_tracks(.4,[track(1,0)])],[1])
        self.assertEqual(detector.confirm_tracks(.5,[]),[])
        self.assertEqual([t['track_id'] for t in detector.confirm_tracks(.8,[track(1,0)])],[1])
        self.assertEqual(detector.confirm_tracks(.9,[track(2,5)]),[])
        self.assertEqual(detector.confirm_tracks(3,[track(1,0)]),[])

    def test_long_loss_requires_appearance_and_unique_motion_candidate(self):
        identity=VehicleIdentity()
        car=lambda raw,x,y=0,colour=(1.,0.): {**track(raw,x,y),'appearance':list(colour)}
        first=identity.update(0,[car(1,0)],Plane())[0]['track_id']
        identity.update(.1,[car(1,1)],Plane())
        recovered=identity.update(2.1,[car(20,17,3)],Plane())[0]
        self.assertEqual(recovered['track_id'],first)
        self.assertTrue(recovered['identity_recovered'])
        self.assertNotEqual(identity.update(4.2,[car(30,17,3,(0.,1.))],Plane())[0]['track_id'],first)

    def test_long_loss_rejects_ambiguous_same_colour_neighbors(self):
        identity=VehicleIdentity()
        cars=[{**track(i,x),'appearance':[1.,0.]} for i,x in [(1,-1),(2,1)]]
        old=identity.update(0,cars,Plane())
        recovered=identity.update(2,[{**track(3,0),'appearance':[1.,0.]}],Plane())[0]
        self.assertNotIn(recovered['track_id'],[r['track_id'] for r in old])
        self.assertEqual(identity.update(2.1,[],Plane()),[])

    def test_partial_box_center_shift_requires_matching_colour(self):
        for colour, expected_same in [([1.,0.], True),([0.,1.], False)]:
            identity=VehicleIdentity()
            first={**track(1,0),'bbox':[-2,-4,2,4],'appearance':[1.,0.]}
            old=identity.update(0,[first],Plane())[0]['track_id']
            partial={**track(2,3),'bbox':[2,-2,4,2],'appearance':colour}
            recovered=identity.update(.4,[partial],Plane())[0]
            self.assertEqual(recovered['track_id']==old,expected_same)

    def test_appearance_does_not_keep_expired_id_forever(self):
        identity=VehicleIdentity()
        car={**track(1,0),'appearance':[1.,0.]}
        old=identity.update(0,[car],Plane())[0]['track_id']
        self.assertNotEqual(identity.update(4.1,[car],Plane())[0]['track_id'],old)

    def test_parallel_tracklets_do_not_jump_to_adjacent_lane(self):
        identity=VehicleIdentity()
        car=lambda raw,x,y: {**track(raw,x,y),'appearance':[1.,0.],
                              'identity_velocity_xy_m_s':[2.,0.]}
        first=identity.update(0,[car(1,0,0),car(2,2.3,-2.3)],Plane())[0]['track_id']
        identity.update(.1,[car(1,.2,0),car(2,2.5,-2.3)],Plane())
        self.assertEqual(identity.update(1.5,[car(3,6.5,0)],Plane())[0]['track_id'],first)

    def test_gentle_bend_uses_both_measured_headings(self):
        identity=VehicleIdentity()
        car=lambda raw,x,y: {**track(raw,x,y),'appearance':[1.,0.],
                              'identity_velocity_xy_m_s':[1.7,-2.6]}
        first=identity.update(0,[car(1,0,0)],Plane())[0]['track_id']
        identity.update(.1,[car(1,.12,-.31)],Plane())
        self.assertEqual(identity.update(2.2,[car(3,6.32,-10.41)],Plane())[0]['track_id'],first)

    def test_strict_motion_match_precedes_expanded_neighbor(self):
        identity=VehicleIdentity()
        car=lambda raw,x: {**track(raw,x),'appearance':[1.,0.]}
        first=identity.update(0,[car(1,0),car(2,3.2)],Plane())[0]['track_id']
        self.assertEqual(identity.update(.8,[car(3,.2)],Plane())[0]['track_id'],first)

    def test_partial_center_uncertainty_adds_to_acceleration(self):
        identity=VehicleIdentity()
        car=lambda raw,x: {**track(raw,x),'bbox':[x-1,-3,x+1,3],'appearance':[1.,0.]}
        first=identity.update(0,[car(1,0)],Plane())[0]['track_id']
        self.assertEqual(identity.update(1,[car(2,4.7)],Plane())[0]['track_id'],first)

    def test_recent_unique_track_precedes_stale_departed_candidate(self):
        identity=VehicleIdentity()
        car=lambda raw,x: {**track(raw,x),'appearance':[1.,0.]}
        old=identity.update(0,[car(1,0),car(2,4)],Plane())
        identity.update(1.8,[car(2,4)],Plane())
        recovered=identity.update(2,[car(3,3)],Plane())[0]
        self.assertEqual(recovered['track_id'],old[1]['track_id'])

    def test_long_turn_recovers_with_strong_appearance(self):
        identity=VehicleIdentity()
        car=lambda raw,x,y: {**track(raw,x,y),'appearance':[1.,0.], 'identity_velocity_xy_m_s':[0.,7.]}
        first=identity.update(0,[car(1,0,0)],Plane())[0]['track_id']
        identity.update(.1,[car(1,.5,.5)],Plane())
        recovered=identity.update(3.5,[car(2,0,25)],Plane())[0]
        self.assertEqual(recovered['track_id'],first)

    def test_opposite_direction_arrival_cannot_use_large_turn_gate(self):
        identity=VehicleIdentity()
        car=lambda raw,x,y: {**track(raw,x,y),'appearance':[1.,0.],
                              'identity_velocity_xy_m_s':[-5.,-5.]}
        first=identity.update(0,[car(1,0,0)],Plane())[0]['track_id']
        identity.update(.1,[car(1,.5,.5)],Plane())
        self.assertNotEqual(identity.update(3.5,[car(2,0,25)],Plane())[0]['track_id'],first)

    def test_turn_tolerates_moderate_appearance_change(self):
        identity=VehicleIdentity()
        car=lambda raw,x,y,appearance: {**track(raw,x,y),'appearance':appearance,
            'identity_velocity_xy_m_s':[-1.4,-7.3]}
        first=identity.update(0,[car(1,0,0,[1.,0.])],Plane())[0]['track_id']
        identity.update(.1,[car(1,-.46,-.42,[1.,0.])],Plane())
        self.assertEqual(identity.update(2.4,[car(2,-7.36,-15.62,[.69,.31])],Plane())[0]['track_id'],first)

    def test_long_turn_rejects_unbounded_jump(self):
        identity=VehicleIdentity()
        car=lambda raw,x: {**track(raw,x),'appearance':[1.,0.]}
        first=identity.update(0,[car(1,0)],Plane())[0]['track_id']
        self.assertNotEqual(identity.update(3.5,[car(2,30)],Plane())[0]['track_id'],first)

    def test_recently_departed_car_can_return_beyond_parked_anchor(self):
        identity=VehicleIdentity(moving_camera=True)
        car=lambda raw,x: {**track(raw,x), 'appearance':[1.,0.]}
        for n in range(26):
            old=identity.update(n*.1,[car(1,0)],Plane())[0]['track_id']
        for n in range(1,6):
            identity.update(2.5+n*.1,[car(1,n*.1)],Plane())
        self.assertIsNotNone(identity.states[old]['anchor_point'])
        returned=identity.update(15.5,[car(2,5.4)],Plane())[0]
        self.assertEqual(returned['track_id'],old)

    def test_short_tracklet_recovery_requires_matching_arrival_motion(self):
        for velocity, expected in [([6.,1.5],True),([-6.,0.],False)]:
            identity=VehicleIdentity(moving_camera=True)
            old=identity.update(0,[{**track(1,0), 'appearance':[1.,0.]}],Plane())[0]['track_id']
            new={**track(2,15.6,4.), 'appearance':[1.,0.],
                 'identity_velocity_xy_m_s':velocity}
            self.assertEqual(identity.update(2.4,[new],Plane())[0]['track_id']==old,expected)

    def test_new_raw_without_motion_cannot_jump_to_adjacent_turn_lane(self):
        identity=VehicleIdentity(moving_camera=True)
        for n in range(31):
            old=identity.update(n*.1,[{**track(1,n*.5), 'appearance':[1.,0.]}],Plane())[0]['track_id']
        far={**track(2,8.,3.), 'appearance':[1.,0.]}
        self.assertNotEqual(identity.update(4.5,[far],Plane())[0]['track_id'],old)

    def test_fast_reappearance_near_prediction_after_two_seconds(self):
        identity=VehicleIdentity(moving_camera=True)
        for n in range(31):
            old=identity.update(n*.1,[{**track(1,n*.5), 'appearance':[1.,0.]}],Plane())[0]['track_id']
        new={**track(2,27.5), 'appearance':[1.,0.]}
        self.assertEqual(identity.update(5.5,[new],Plane())[0]['track_id'],old)

    def test_braking_after_occlusion_requires_predicted_position_and_colour(self):
        for x,appearance,expected in [(5.5,[1.,0.],True),(9.,[1.,0.],False),
                                      (5.5,[0.,1.],False)]:
            identity=VehicleIdentity(moving_camera=True)
            for n in range(31):
                old=identity.update(n*.1,[{**track(1,n*.1), 'appearance':[1.,0.]}],Plane())[0]['track_id']
            new={**track(2,x), 'appearance':appearance,
                 'identity_velocity_xy_m_s':[.1,0.]}
            self.assertEqual(identity.update(5.5,[new],Plane())[0]['track_id']==old,expected)

    def test_long_moving_recovery_uses_lane_corridor(self):
        for lateral,expected in [(1.,True),(4.,False)]:
            identity=VehicleIdentity(moving_camera=True)
            for n in range(31):
                old=identity.update(n*.1,[{**track(1,n*.1), 'appearance':[1.,0.]}],Plane())[0]['track_id']
            new={**track(2,10.,lateral), 'appearance':[1.,0.]}
            self.assertEqual(identity.update(15.,[new],Plane())[0]['track_id']==old,expected)

    def test_stopped_queue_return_after_appearance_shift(self):
        identity=VehicleIdentity(moving_camera=True)
        for n in range(31):
            old=identity.update(n*.1,[{**track(1,n*.03), 'appearance':[1.,0.]}],Plane())[0]['track_id']
        identity.states[old]['anchor_point']=None
        identity.states[old]['velocity']=np.asarray([.8,0.])
        returned={**track(2,1.6), 'appearance':[.9,.1]}
        self.assertEqual(identity.update(15.,[returned],Plane())[0]['track_id'],old)

    def test_fast_turn_return_with_strong_colour_and_forward_motion(self):
        identity=VehicleIdentity(moving_camera=True)
        for n in range(31):
            old=identity.update(n*.1,[{**track(1,0,-n*.23), 'appearance':[1.,0.]}],Plane())[0]['track_id']
        turned={**track(2,5.,-17.9), 'appearance':[.96,.04]}
        self.assertEqual(identity.update(5.,[turned],Plane())[0]['track_id'],old)

    def test_short_confirmed_tracklet_recovers_after_fast_turn_occlusion(self):
        identity=VehicleIdentity(moving_camera=True)
        for n in range(8):
            old=identity.update(n*.1,[{**track(1,-.02*n,.15*n), 'appearance':[1.,0.]}],Plane())[0]['track_id']
        returned={**track(2,-2.9,19.5), 'appearance':[.98,.02]}
        self.assertEqual(identity.update(3.3,[returned],Plane())[0]['track_id'],old)

    def test_long_same_raw_return_is_bounded_by_last_road_position(self):
        identity=VehicleIdentity(moving_camera=True)
        for n in range(31):
            old=identity.update(n*.1,[{**track(1,n*.18), 'appearance':[1.,0.]}],Plane())[0]['track_id']
        new={**track(1,25.4), 'appearance':[1.,0.]}
        self.assertEqual(identity.update(54.,[new],Plane())[0]['track_id'],old)

    def test_full_box_return_after_long_edge_occlusion(self):
        identity=VehicleIdentity(moving_camera=True)
        for n in range(31):
            old=identity.update(n*.1,[{**track(1,n*.18), 'appearance':[1.,0.]}],Plane())[0]['track_id']
        # The historical median was a clipped box; the most recent footprint
        # agrees with the returned full-car box.
        identity.states[old]['sizes']=[.4]*19+[1.13]
        identity.states[old]['extent']=np.asarray([.8,.8])
        returned={**track(1,25.4), 'bbox':[25.,-.4,25.8,.4], 'appearance':[1.,0.]}
        self.assertEqual(identity.update(54.,[returned],Plane())[0]['track_id'],old)

    def test_same_raw_near_position_after_stale_velocity(self):
        identity=VehicleIdentity(moving_camera=True)
        for n in range(31):
            old=identity.update(n*.1,[{**track(1,n*.18), 'appearance':[1.,0.]}],Plane())[0]['track_id']
        returned={**track(1,5.45), 'appearance':[1.,0.],
                  'identity_velocity_xy_m_s':[0.,0.]}
        self.assertEqual(identity.update(5.,[returned],Plane())[0]['track_id'],old)

    def test_parked_anchor_survives_last_box_velocity_jitter(self):
        identity=VehicleIdentity(moving_camera=True)
        for n in range(31):
            old=identity.update(n*.1,[{**track(1,0), 'appearance':[1.,0.]}],Plane())[0]['track_id']
        identity.states[old]['velocity']=np.asarray([1.2,0.])
        new={**track(2,.2), 'appearance':[1.,0.]}
        self.assertEqual(identity.update(5.1,[new],Plane())[0]['track_id'],old)

    def test_same_raw_forward_return_after_two_second_gap(self):
        identity=VehicleIdentity(moving_camera=True)
        for n in range(16):
            old=identity.update(n*.1,[{**track(1,-.05*n,.3*n), 'appearance':[1.,0.]}],Plane())[0]['track_id']
        returned={**track(1,-2.8,17.4), 'appearance':[.92,.08]}
        self.assertEqual(identity.update(3.5,[returned],Plane())[0]['track_id'],old)

    def test_border_entry_stays_tentative_for_first_six_observations(self):
        class BorderPlane(Plane):
            width=100
            height=100
        identity=VehicleIdentity(moving_camera=True,publish_after=2)
        for n in range(6):
            clipped={**track(1,50,91), 'appearance':[1.,0.]}
            self.assertEqual(identity.update(n*.1,[clipped],BorderPlane()),[])
        full={**track(1,50,89.7), 'appearance':[1.,0.]}
        self.assertEqual(len(identity.update(.6,[full],BorderPlane())),1)

    def test_new_stable_id_needs_second_real_observation(self):
        identity=VehicleIdentity(moving_camera=True,publish_after=2)
        self.assertEqual(identity.update(0,[{**track(1,0), 'appearance':[1.,0.]}],Plane()),[])
        visible=identity.update(.1,[{**track(1,.1), 'appearance':[1.,0.]}],Plane())
        self.assertEqual(len(visible),1)
        stable=visible[0]['track_id']
        identity.update(.2,[],Plane())
        returned=identity.update(.3,[{**track(2,.2), 'appearance':[1.,0.]}],Plane())
        self.assertEqual(returned[0]['track_id'],stable)

    def test_source_time_must_increase(self):
        identity=VehicleIdentity()
        identity.update(1,[],Plane())
        with self.assertRaises(ValueError):
            identity.update(1,[],Plane())


if __name__=='__main__':
    unittest.main()

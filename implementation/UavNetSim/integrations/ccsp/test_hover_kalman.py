"""Physical invariants and failure recovery for causal road-plane speed filtering."""
import unittest
import numpy as np
from hover_speed import KalmanSpeed, SpeedHistory, make_speed_estimator


class Plane:
    @staticmethod
    def pixel_to_world(uv):return np.asarray(uv,dtype=float)


def track(x,y=0,tid=1):
    return {'bbox':[x-.1,y-.1,x+.1,y+.1],'track_id':tid,'confidence':.9,'class_id':0}


class KalmanTests(unittest.TestCase):
    def test_actual_irregular_source_times_and_translation(self):
        times=np.cumsum([.07,.11,.09,.15]*15)
        filters=[KalmanSpeed(),KalmanSpeed()]
        for t in times:
            a=filters[0].update(float(t),[track(3*t,4*t)],Plane())[0]
            b=filters[1].update(float(t),[track(3*t+100000,4*t-100000)],Plane())[0]
        self.assertEqual(a['status'],'valid')
        self.assertAlmostEqual(a['speed_m_s'],5,places=3)
        self.assertAlmostEqual(a['speed_m_s'],b['speed_m_s'],places=6)
        self.assertEqual(a['estimate_sim_time_s'],times[-1])
        self.assertNotIn('history_times_s',a)

    def test_gap_restarts_warmup_and_missing_has_no_prediction(self):
        k=KalmanSpeed()
        for t in np.arange(0,.6,.1):row=k.update(float(t),[track(t)],Plane())[0]
        self.assertEqual(row['status'],'valid')
        self.assertEqual(k.update(.6,[],Plane()),[])
        row=k.update(.7,[track(.7)],Plane())[0]
        self.assertEqual(row['status'],'valid')
        row=k.update(1.1,[track(1.1)],Plane())[0]
        self.assertEqual(row['status'],'warming_up');self.assertIsNone(row['speed_m_s'])
        k.update(2,[],Plane());self.assertFalse(k.states)

    def test_outlier_is_not_published_as_speed(self):
        k=KalmanSpeed()
        for t in np.arange(0,2,.1):k.update(float(t),[track(t)],Plane())
        row=k.update(2.,[track(50)],Plane())[0]
        self.assertEqual(row['status'],'unreliable');self.assertIsNone(row['speed_m_s'])
        # Returning from the bad location may trigger one more reset. Never
        # publish the jump, and recover after a bounded warmup on good input.
        row=k.update(2.1,[track(2.1)],Plane())[0]
        self.assertIsNone(row['speed_m_s'])
        for t in np.arange(2.2,3.1,.1):
            row=k.update(float(t),[track(t)],Plane())[0]
            if row['speed_m_s'] is not None:self.assertLess(abs(row['speed_m_s']-1),.1)
        self.assertEqual(row['status'],'valid')

    def test_independent_vehicles_and_covariance(self):
        k=KalmanSpeed()
        for t in np.arange(0,10,.1):
            rows=k.update(float(t),[track(t,0,1),track(0,2*t,2)],Plane())
        self.assertAlmostEqual(rows[0]['speed_m_s'],1,places=3)
        self.assertAlmostEqual(rows[1]['speed_m_s'],2,places=3)
        for s in k.states.values():
            np.testing.assert_allclose(s['P'],s['P'].T,atol=1e-12)
            self.assertGreater(np.linalg.eigvalsh(s['P']).min(),0)

    def test_invalid_parameters_and_nonmonotonic_time(self):
        for value in (0,-1,float('nan'),float('inf')):
            with self.assertRaises(ValueError):KalmanSpeed(position_std_m=value)
        k=KalmanSpeed();k.update(1,[],Plane())
        for t in (1,.9,float('nan')):
            with self.assertRaises(ValueError):k.update(t,[],Plane())

    def test_switch_keeps_regression_default(self):
        self.assertIsInstance(make_speed_estimator(),SpeedHistory)
        self.assertIsInstance(make_speed_estimator('kalman'),KalmanSpeed)
        with self.assertRaises(ValueError):make_speed_estimator('invalid')


if __name__=='__main__':unittest.main()

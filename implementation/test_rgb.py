import unittest,cv2,numpy as np
from pathlib import Path
from perception_rgb_only import detect,world_xy
from geometry_identity import Identity
class TestRGB(unittest.TestCase):
 def test_recorded_split_roof(self):
  r=Path(__file__).resolve().parent.parent
  image=cv2.imread(str(r/'qualification_straight_01/rgb/rgb_007.png'))
  detections=detect(image);self.assertEqual(len(detections),2)
  calib=dict(camera_position_m=[300,300,450],hfov_deg=100,vfov_deg=75)
  centers=[world_xy(d['center_px'],calib) for d in detections]
  self.assertTrue(any(np.linalg.norm(np.array(p)-[304.8,77.96343])<1 for p in centers))
 def test_shaded_windshield(self):
  r=Path(__file__).resolve().parent.parent
  image=cv2.imread(str(r/'qualification_straight_02/rgb/rgb_083.png'))
  detections=detect(image)
  target=[d for d in detections if 1395<d['center_px'][0]<1415 and 525<d['center_px'][1]<540]
  self.assertEqual(len(target),1)
  self.assertGreaterEqual(target[0]['bbox_px'][2]-target[0]['bbox_px'][0],8)
 def test_queued_cars_stay_separate(self):
  im=np.zeros((30,30,3),dtype=np.uint8)
  for y in [2,15]:
   im[y:y+8,10:13]=[56,56,255];im[y+2:y+6,10:13]=[162,117,80]
  self.assertEqual(len(detect(im)),2)
 def test_identity_future_rejected(self):
  i=Identity()
  with self.assertRaises(ValueError):i.accept(dict(generated_s=2,sent_s=2,cav_id='x',seq=1),1,1)
if __name__=='__main__':unittest.main(verbosity=2)

"""Regression: map wall fitting must not move obstacles relative to the PF car."""
import unittest
import numpy as np
import rclpy
from sensor_msgs.msg import LaserScan
from lattice_planner_berlin.node import Planner
class FrameTest(unittest.TestCase):
 def test_registration_filters_walls_without_relocalizing_only_obstacles(self):
  rclpy.init();node=Planner()
  try:
   state=np.array([10.,20.,0.,.3]);node.state=state;node.poses.append((1.,state))
   class WallClassifier:
    def align(self,world,origin,prior):
     self.original=world.copy();self.fitted=world+[.5,-.2]
     return self.fitted,np.array([.5,-.2,0.]),.01,1.
    def clearance(self,points):
     np.testing.assert_allclose(points,self.fitted)
     return np.array([.3,0.,.3])
   classifier=WallClassifier();node.static=classifier
   scan=LaserScan();scan.header.stamp.sec=1;scan.header.frame_id='car_state/laser';scan.angle_min=-.1;scan.angle_increment=.1;scan.range_min=.01;scan.range_max=10.;scan.ranges=[2.,2.,2.]
   node.scan(scan)
   result=node.scans[-1][1];expected=classifier.original[[0,2]]
   self.assertEqual(len(result),2)
   self.assertLess(np.max(np.min(np.linalg.norm(result[:,None,:]-expected[None,:,:],axis=-1),axis=1)),1e-10)
   self.assertGreater(np.min(np.linalg.norm(result[:,None,:]-classifier.fitted[None,:,:],axis=-1)),.3)
  finally:node.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':unittest.main()

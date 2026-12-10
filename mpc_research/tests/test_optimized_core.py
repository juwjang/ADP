import importlib.util,unittest
from pathlib import Path
import numpy as np
R=Path(__file__).resolve().parents[1] / 'controller'

def load(path):
 spec=importlib.util.spec_from_file_location('core',path);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m.BicycleMPC
Original=load(R/'mpc_controller/mpc_controller/core.py');Improved=load(R/'optimized_mpc/core.py')
class CoreTests(unittest.TestCase):
 def reference(self,n,k=.12):
  t=np.arange(n+1)*.08*2.;return np.c_[np.sin(k*t)/k,(1-np.cos(k*t))/k,np.full(n+1,2.),k*t],np.full(n+1,k)
 def test_reuse_equivalent_with_changing_curvature(self):
  old,new=Original(),Improved();delta=0.
  for k in [.12,-.15,.03,.2,-.22]:
   ref,curv=self.reference(20,k);state=np.array([0.,.03,2.,.01]);u,_,_,_=old.solve(state,ref,curv,delta);v,_,_,_=new.solve(state,ref,curv,delta)
   self.assertIsNotNone(u);self.assertIsNotNone(v);np.testing.assert_allclose(v[0],u[0],atol=.005);delta=float(v[0,1])
 def test_constraints_and_control_horizon(self):
  c=Improved(control_horizon=8,max_accel=3.,max_decel=5.);ref,k=self.reference(20);u,p,_,_=c.solve(np.array([0.,.1,2.,.02]),ref,k,0.)
  self.assertIsNotNone(u);self.assertLessEqual(abs(u[0,1]),3.2*.025+1e-3);self.assertTrue(np.all(np.abs(u[:,1])<=.4189+1e-3));self.assertTrue(np.all(u[:,0]<=3.001));self.assertTrue(np.all(u[:,0]>=-5.001));np.testing.assert_allclose(u[8:,0],0,atol=.002);np.testing.assert_allclose(u[8:,1],u[7,1],atol=.002)
 def test_infeasible_initial_speed_is_failure(self):
  c=Improved();r,k=self.reference(20);u,_,status,_=c.solve(np.array([0.,0.,25.,0.]),r,k,0.);self.assertIsNone(u);self.assertIn('infeasible',status)
 def test_invalid_horizon_rejected(self):
  with self.assertRaises(ValueError):Improved(n=0)
class SpeedSafetyTests(unittest.TestCase):
 def test_obstacle_on_path_brakes_but_side_wall_does_not(self):
  spec=importlib.util.spec_from_file_location('safety',R/'optimized_mpc/speed_safety.py');m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
  arc=np.arange(0.,5.,.1);xy=np.c_[arc,np.zeros_like(arc)];limits=np.full(len(arc),5.)
  safe,d=m.obstacle_envelope(xy,arc,0.,np.array([[2.,0.],[1.,1.]]),limits,4.)
  self.assertAlmostEqual(d,1.55);self.assertAlmostEqual(safe[0],np.sqrt(2*4*1.55));self.assertEqual(safe[20],0)
  clear,d=m.obstacle_envelope(xy,arc,0.,np.array([[2.,1.]]),limits,4.);self.assertIsNone(d);np.testing.assert_equal(clear,limits)
if __name__=='__main__':unittest.main()

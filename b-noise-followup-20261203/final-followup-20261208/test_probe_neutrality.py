"""Diagnostic wrappers must preserve particle results and the NumPy RNG stream."""
import os,tempfile,unittest
from pathlib import Path
import numpy as np
from pf_probe import instrument,_close
class FakePF:
 def __init__(self):
  self.MAX_PARTICLES=1000;self.particles=np.random.normal(size=(1000,3));self.weights=np.ones(1000)/1000;self.inferred_pose=np.zeros(3)
 def _probe_event(self,name):pass
 def lidarCB(self,msg):pass
 def odomCB(self,msg):pass
 def sensor_model(self,proposal,obs,weights):weights[:]=np.exp(-np.sum(proposal*proposal,axis=1))
 def MCL(self,action,obs):
  indices=np.random.choice(np.arange(1000),1000,p=self.weights);self._probe_event('resample');proposal=self.particles[indices]+action+np.random.normal(scale=.02,size=(1000,3));self.sensor_model(proposal,obs,self.weights);self.weights/=self.weights.sum();self.particles=proposal
 def update(self):self.MCL(np.array([.02,0,.01]),None);self.inferred_pose=self.weights@self.particles
class Neutrality(unittest.TestCase):
 def test_seed_and_state_identical(self):
  with tempfile.TemporaryDirectory() as temp:
   os.environ['ADP_DIAG_DIR']=temp;os.environ['ADP_PF_SEED']='101';np.random.seed(101);reference=FakePF()
   for _ in range(20):reference.update()
   expected_rng=np.random.get_state()
   class Observed(FakePF):pass
   instrument(Observed);observed=Observed()
   for _ in range(20):observed.update()
   actual_rng=np.random.get_state();np.testing.assert_array_equal(reference.particles,observed.particles);np.testing.assert_array_equal(reference.weights,observed.weights);np.testing.assert_array_equal(expected_rng[1],actual_rng[1]);self.assertEqual(expected_rng[2:],actual_rng[2:]);_close();self.assertGreater((Path(temp)/'pf_internal.jsonl').stat().st_size,0)
if __name__=='__main__':unittest.main()
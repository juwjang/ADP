import unittest,math,statistics
from types import SimpleNamespace as S
from noise_relay import NoiseModel

def message():return S(header=S(stamp=S(sec=12,nanosec=3),frame_id='imu'),angular_velocity=S(x=.1,y=.2,z=.3),orientation=[1.,2.,3.,4.],covariance=[.01]*9,other=[1,2,3])
class RelayTests(unittest.TestCase):
 def test_zero_and_copy(self):
  m=message();o=NoiseModel().apply(m);self.assertEqual(vars(m),vars(o));self.assertIsNot(m,o);o.other.append(4);self.assertEqual(m.other,[1,2,3])
 def test_bias_and_other_fields(self):
  m=message();o=NoiseModel(constant_bias=.02).apply(m);self.assertEqual(o.angular_velocity.z,m.angular_velocity.z+.02)
  o.angular_velocity.z=m.angular_velocity.z;self.assertEqual(vars(m),vars(o))
 def test_reproducible(self):
  a=NoiseModel(.1,noise_seed=888);b=NoiseModel(.1,noise_seed=888);c=NoiseModel(.1,noise_seed=889)
  x=[a.apply(message()).angular_velocity.z for _ in range(1000)];self.assertEqual(x,[b.apply(message()).angular_velocity.z for _ in range(1000)]);self.assertNotEqual(x,[c.apply(message()).angular_velocity.z for _ in range(1000)])
 def test_statistics(self):
  a=NoiseModel(.05,noise_seed=1001);values=[a.apply(message()).angular_velocity.z-.3 for _ in range(100000)]
  self.assertLess(abs(statistics.mean(values)),.0005);self.assertLess(abs(statistics.stdev(values)-.05),.0005)
 def test_invalid(self):
  for value in [-1.,math.nan,math.inf,-math.inf]:
   with self.assertRaises(ValueError):NoiseModel(value)
  for value in [math.nan,math.inf,-math.inf]:
   with self.assertRaises(ValueError):NoiseModel(constant_bias=value)
  for seed in [-1,2**63,1.5,True]:
   with self.assertRaises(ValueError):NoiseModel(noise_seed=seed)
 def test_disabled(self):self.assertEqual(vars(message()),vars(NoiseModel(.2,.3,enabled=False).apply(message())))
if __name__=='__main__':unittest.main()

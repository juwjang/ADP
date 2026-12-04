import unittest,math
from analyze import align,stats
class AlignmentTests(unittest.TestCase):
 def test_linear_and_yaw_wrap(self):
  gt=[dict(stamp_ns=1_000_000_000,x=0.,yaw=math.pi-.1),dict(stamp_ns=1_020_000_000,x=2.,yaw=-math.pi+.1)]
  rows=[dict(stamp_ns=1_010_000_000,x=1.,yaw=math.pi)]
  e,t=align(rows,gt,['x','yaw'],1.,2.);self.assertEqual(len(e),1);self.assertAlmostEqual(e[0][0],0.);self.assertAlmostEqual(e[0][1],0.)
 def test_gap_no_extrapolation(self):
  gt=[dict(stamp_ns=1_000_000_000,v=1.),dict(stamp_ns=2_000_000_000,v=1.)]
  self.assertEqual(align([dict(stamp_ns=1_500_000_000,v=1.)],gt,['v'],1.,2.),([],[]))
 def test_missing_is_not_zero(self):self.assertEqual(stats([]),dict(n=0,rmse=None,p95_abs=None,max_abs=None))
if __name__=='__main__':unittest.main()

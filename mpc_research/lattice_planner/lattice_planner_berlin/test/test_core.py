import math
import unittest
import numpy as np
from lattice_planner_berlin.core import Config,Reference,StaticMap,Lattice,quintic

class SafetyTests(unittest.TestCase):
    def setUp(self):
        a=np.linspace(0,2*np.pi,641)
        xy=np.c_[10*np.cos(a),10*np.sin(a)]
        self.ref=Reference(np.c_[xy,np.full(len(a),3.),a+np.pi/2,np.full(len(a),.1),np.ones((len(a),2))*2])
        self.map=StaticMap(np.zeros((700,700),bool),.04,[-14,-14,0.])
        self.state=np.array([10.,0.,2.,np.pi/2]);self.planner=Lattice(self.ref)
    def test_quintic_C2_endpoints(self):
        start=(.3,-.2,.1);end=(.8,0.,0.)
        result=quintic(np.array([0.,3.]),3.,start,end)
        np.testing.assert_allclose(np.array(result)[:,0],start,atol=1e-12)
        np.testing.assert_allclose(np.array(result)[:,-1],end,atol=1e-12)
    def test_periodic_seam_and_projection(self):
        np.testing.assert_allclose(self.ref.frame([-.01])[0],self.ref.frame([self.ref.total-.01])[0])
        s,d=self.ref.project([[10.5,0.]])
        self.assertAlmostEqual(d[0],-.5,places=3)
        self.assertAlmostEqual(s[0],0.,places=3)
    def test_curvature_matches_geometry_and_initial_heading(self):
        p=Lattice(self.ref,Config(step_m=.02)).generate(0.,self.state,.6,3.,4.)
        ds=np.gradient(p.xy,axis=0);yaw=np.unwrap(np.arctan2(ds[:,1],ds[:,0]));k=np.gradient(yaw,p.arc)
        np.testing.assert_allclose(k[3:-3],p.curvature[3:-3],atol=.015)
        self.assertLess(np.linalg.norm(p.xy[0]-self.state[:2]),1e-9)
        self.assertAlmostEqual(p.yaw[0],self.state[3],places=5)
    def test_no_obstacle_no_side_change(self):
        p,c,status=self.planner.plan(self.state,self.map,np.empty((0,2)))
        self.assertEqual(status,'selected');self.assertAlmostEqual(p.offset,0.)
        self.assertLess(max(abs(p.d)),1e-8)
        for _ in range(3):
            p,_,_=self.planner.plan(self.state,self.map,np.empty((0,2)))
            self.assertAlmostEqual(p.offset,0.)
    def test_obstacle_avoidance_hard_constraints(self):
        ss,dd=np.meshgrid(np.linspace(3.,3.35,8),np.linspace(-.16,.16,8))
        p,_,_,_,n,_,_=self.ref.frame(ss.ravel());obs=p+dd.ravel()[:,None]*n
        best,candidates,status=self.planner.plan(self.state,self.map,obs)
        self.assertEqual(status,'selected');self.assertNotEqual(best.offset,0.)
        self.assertTrue(any(p.reason=='sensor_obstacle' for p in candidates))
        self.assertGreaterEqual(best.min_clearance,0.)
        self.assertLessEqual(max(abs(np.arctan(.3302*best.curvature))),.4189)
        self.assertTrue(np.all(np.diff(best.speed**2)<=2*Config().accel*np.diff(best.arc)+1e-7))
        self.assertTrue(np.all(-np.diff(best.speed**2)<=2*Config().decel*np.diff(best.arc)+1e-7))
    def test_safe_previous_suffix_is_revalidated(self):
        ss,dd=np.meshgrid(np.linspace(3.,3.35,8),np.linspace(-.16,.16,8))
        p,_,_,_,n,_,_=self.ref.frame(ss.ravel());obs=p+dd.ravel()[:,None]*n
        best,_,status=self.planner.plan(self.state,self.map,obs)
        i=8
        state=np.r_[best.xy[i],2.,best.yaw[i]]
        moved,candidates,status=self.planner.plan(state,self.map,obs)
        self.assertEqual(status,'selected');self.assertGreaterEqual(moved.min_clearance,0.)
        # Changed sensor data must invalidate a previously safe suffix.
        moved,candidates,status=self.planner.plan(state,self.map,np.vstack([obs,best.xy]))
        self.assertTrue(any(c.reason=='sensor_obstacle' for c in candidates))

    def test_blocked_never_selects_collision(self):
        blocked=StaticMap(np.ones((700,700),bool),.04,[-14,-14,0.])
        best,_,status=self.planner.plan(self.state,blocked,[])
        self.assertEqual(status,'all_blocked');self.assertTrue(np.all(best.speed==0))
    def test_map_unknown_and_rotation(self):
        m=StaticMap(np.zeros((5,8),bool),.1,[1.,2.,np.pi/2])
        self.assertLess(m.clearance([[5.,5.]])[0],0.)
        self.assertGreater(m.clearance([[.75,2.25]])[0],0.)
    def test_fast_rejection_matches_complete_collision_check(self):
        from scipy.spatial import cKDTree
        yy,xx=np.mgrid[:700,:700];radius=np.hypot((xx+.5)*.04-14,(yy+.5)*.04-14)
        corridor=StaticMap((radius<9.25)|(radius>10.75),.04,[-14,-14,0.])
        position,_,_,_,normal,_,_=self.ref.frame(np.array([3.,6.]))
        sensed=position+np.array([.25,-.25])[:,None]*normal
        tree=cKDTree(sensed[:1]);self.planner.boundary_tree=cKDTree(sensed)
        tested=0
        for offset in np.linspace(-1.2,1.2,41):
            path=self.planner.generate(0.,self.state,float(offset),3.,4.)
            if path.reason:continue
            wall,obstacle=self.planner.clearances(path,corridor,tree)
            expected=wall.min()<0 or obstacle.min()<0
            self.planner.check(path,corridor,tree)
            self.assertEqual(bool(path.reason),bool(expected));tested+=1
        self.assertGreater(tested,20)

    def test_unclassified_scan_return_still_blocks_a_candidate(self):
        position,_,_,_,_,_,_=self.ref.frame(np.array([3.]))
        best,paths,status=self.planner.plan(self.state,self.map,[],boundary_points=position)
        self.assertEqual(status,'selected')
        self.assertTrue(any(p.reason=='wall_or_scan' for p in paths))
        self.assertGreaterEqual(best.min_clearance,0.)
        self.assertNotEqual(best.offset,0.)

    def test_clearance_speed_is_local_and_braking_is_reachable(self):
        from scipy.spatial import cKDTree
        self.planner.current_speed=2.
        path=self.planner.generate(0.,self.state,0.,4.,0.)
        position,_,_,_,normal,_,_=self.ref.frame(np.array([2.]))
        sensed=position+.3*normal
        self.planner.check(path,self.map,cKDTree(sensed))
        self.assertFalse(path.reason)
        self.assertLess(path.speed.min(),2.)
        self.assertGreater(path.speed[-1],2.5)
        self.assertTrue(np.all(np.diff(path.speed**2)<=2*Config().accel*np.diff(path.arc)+1e-7))
        self.assertTrue(np.all(-np.diff(path.speed**2)<=2*Config().decel*np.diff(path.arc)+1e-7))

    def test_braking_reference_preserves_turning_and_zero_speed(self):
        stopped=self.planner.stopping_reference(self.state,self.map,None,current_curvature=.6)
        self.assertTrue(np.all(stopped.speed==0.))
        np.testing.assert_allclose(stopped.curvature,.6)
        self.assertGreater(stopped.yaw[-1],stopped.yaw[0])
        self.assertLess(np.linalg.norm(stopped.xy[0]-self.state[:2]),1e-9)
        # Collision evidence truncates the geometric prefix but never introduces
        # a nonzero speed reference when a path is blocked.
        from scipy.spatial import cKDTree
        obstacle=stopped.xy[len(stopped.xy)//2:]
        stopped=self.planner.stopping_reference(self.state,self.map,cKDTree(obstacle),current_curvature=.6)
        self.assertTrue(np.all(stopped.speed==0.))

    def test_precise_map_clearance_matches_closed_cell_geometry(self):
        rng=np.random.default_rng(17);occupied=rng.random((12,14))<.2
        static=StaticMap(occupied,.1,[1.,-2.,.37]);yy,xx=np.nonzero(occupied)
        centers=(np.c_[xx,yy]+.5)*.1
        local=rng.uniform([.05,.05],[1.35,1.15],size=(100,2))
        world=local@static.rotation.T+static.origin
        expected=np.linalg.norm(np.maximum(abs(local[:,None,:]-centers)-.05,0.),axis=-1).min(axis=1)
        result=static.clearance(world,precise=True)
        self.assertTrue(np.all(result<=expected+1e-10))
        # Far from occupied cells, EDT may remain conservative. Near the car-sized
        # collision boundary the exact square distances must agree.
        mask=(result>=0)&(result<.3)
        np.testing.assert_allclose(result[mask],expected[mask],atol=1e-10)

    def test_alternating_obstacles_inside_narrow_corridor(self):
        yy,xx=np.mgrid[:700,:700];radius=np.hypot((xx+.5)*.04-14,(yy+.5)*.04-14)
        corridor=StaticMap((radius<9.25)|(radius>10.75),.04,[-14,-14,0.])
        blocks=[]
        for station,lateral in [(3.,-.25),(6.,.25)]:
            ss,dd=np.meshgrid(np.linspace(station-.15,station+.15,5),np.linspace(lateral-.15,lateral+.15,5))
            p,_,_,_,n,_,_=self.ref.frame(ss.ravel());blocks.extend(p+dd.ravel()[:,None]*n)
        best,candidates,status=self.planner.plan(self.state,corridor,blocks)
        self.assertEqual(status,'selected')
        d1=np.interp(3.,best.s,best.d);d2=np.interp(6.,best.s,best.d)
        self.assertGreater(d1,0.);self.assertLess(d2,0.)
        self.assertGreaterEqual(best.min_clearance,0.)

    def test_map_registration_with_dynamic_outliers(self):
        occupied=np.zeros((201,201),bool);occupied[:2]=True;occupied[-2:]=True;occupied[:,:2]=True;occupied[:,-2:]=True
        static=StaticMap(occupied,.04,[-4.02,-4.02,0.])
        a=np.linspace(-3.7,3.7,120);surface=np.vstack([np.c_[a,a*0-3.96],np.c_[a,a*0+3.96],np.c_[a*0-3.96,a],np.c_[a*0+3.96,a]])
        c,s=np.cos(.07),np.sin(.07);wrong=surface@np.array([[c,s],[-s,c]])+[.25,-.18]
        dynamic=np.array([[.5,.5],[.6,.5],[.7,.5]])
        world,correction,residual,fraction=static.align(np.vstack([wrong,dynamic]),np.zeros(2))
        self.assertGreater(fraction,.9)
        self.assertLess(np.mean(np.linalg.norm(world[:len(surface)]-surface,axis=1)),.04)

    def test_footprint_covers_rectangle(self):
        c=self.planner.cfg
        for x in np.linspace(-c.length/2,c.length/2,50):
            self.assertLessEqual(np.min(np.hypot(x-self.planner.circle_offsets,c.width/2)),self.planner.radius-c.margin)

if __name__=='__main__':unittest.main()

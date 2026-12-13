"""Independent sensor-based Frenet lattice. No controller, ROS, GT or map-specific indices.

References and license review: experiments/lattice_mpc/ATTRIBUTION.md.
"""
from dataclasses import dataclass, field, replace
import itertools
import math
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.ndimage import distance_transform_edt, map_coordinates, binary_erosion
from scipy.spatial import cKDTree


@dataclass
class Config:
    horizon_m: float = 8.0
    horizon_s: float = 1.6
    step_m: float = .08
    max_offset: float = 1.2
    offsets: int = 13
    transitions: tuple = (1.8, 2.8, 4.0)
    return_length: float = 3.0
    wheelbase: float = .3302
    max_steer: float = .4189
    max_steer_rate: float = 3.2
    max_lateral_accel: float = 2.5
    max_speed: float = 5.0
    accel: float = 2.5
    decel: float = 3.5
    margin: float = .04
    length: float = .58
    width: float = .2032
    footprint_circles: int = 8
    obstacle_speed_floor: float = .7
    obstacle_speed_gain: float = 5.0
    reaction_time: float = .25
    w_deviation: float = 1.4
    w_clearance: float = .08
    w_curvature: float = .15
    w_steering: float = .08
    w_continuity: float = 3.0
    w_time: float = .5
    w_length: float = .1


class Reference:
    """Periodic arc parameter; duplicate closing waypoint is handled explicitly."""
    def __init__(self, waypoints):
        w = np.asarray(waypoints, dtype=float)  # x,y,v,psi,kappa,left,right
        if np.linalg.norm(w[0,:2]-w[-1,:2]) < 1e-4:
            w = w[:-1]
        if len(w)<5 or not np.isfinite(w).all():
            raise ValueError('Invalid global reference')
        self.w = np.vstack([w,w[0]])
        self.s = np.r_[0,np.cumsum(np.linalg.norm(np.diff(self.w[:,:2],axis=0),axis=1))]
        if np.any(np.diff(self.s)<1e-5):
            raise ValueError('Duplicate global points')
        self.total = self.s[-1]
        self.spline = CubicSpline(self.s,self.w[:,:2],bc_type='periodic')

    def frame(self, s):
        s=np.asarray(s)%self.total
        p=self.spline(s);u=self.spline(s,1);v=self.spline(s,2);j=self.spline(s,3)
        g=np.linalg.norm(u,axis=-1);t=u/g[...,None];n=np.stack([-t[...,1],t[...,0]],axis=-1)
        cross=u[...,0]*v[...,1]-u[...,1]*v[...,0]
        theta_s=cross/g**2
        theta_ss=(u[...,0]*j[...,1]-u[...,1]*j[...,0])/g**2-2*cross*np.sum(u*v,axis=-1)/g**4
        return p,u,v,t,n,theta_s,theta_ss

    def project(self, points):
        p=np.atleast_2d(points);a=self.w[:-1,:2];v=np.diff(self.w[:,:2],axis=0)
        # Segment projection rather than nearest vertex; no waypoint index special cases.
        uv=np.clip(np.sum((p[:,None,:]-a)*v,axis=-1)/np.sum(v*v,axis=-1),0,1)
        proj=a+uv[...,None]*v
        i=np.argmin(np.sum((proj-p[:,None,:])**2,axis=-1),axis=1)
        s=self.s[i]+uv[np.arange(len(p)),i]*np.diff(self.s)[i]
        pp,_,_,_,n,_,_=self.frame(s)
        d=np.sum((p-pp)*n,axis=-1)
        return s,d

    def speeds(self,s):
        return np.interp(np.asarray(s)%self.total,self.s,self.w[:,2])


class StaticMap:
    def __init__(self, occupied, resolution, origin):
        self.resolution=resolution;self.origin=np.asarray(origin[:2]);self.yaw=origin[2]
        self.rotation=np.array([[math.cos(self.yaw),-math.sin(self.yaw)],[math.sin(self.yaw),math.cos(self.yaw)]])
        # Occupied/unknown cells are closed squares; subtract half diagonal.
        boundary=np.asarray(occupied,dtype=bool)&~binary_erosion(np.asarray(occupied,dtype=bool))
        yy,xx=np.nonzero(boundary)
        self.wall_tree=cKDTree((np.c_[xx,yy]+.5)*resolution@self.rotation.T+self.origin) if len(xx) else None
        self.edt=distance_transform_edt(~np.asarray(occupied,dtype=bool))*resolution-resolution/math.sqrt(2)
        self.sdf=(distance_transform_edt(~np.asarray(occupied,dtype=bool))-distance_transform_edt(np.asarray(occupied,dtype=bool)))*resolution
        self.gy,self.gx=np.gradient(self.sdf,resolution)

    def signed(self,points):
        p=(np.asarray(points)-self.origin)@self.rotation/self.resolution-.5
        coords=[p[...,1].ravel(),p[...,0].ravel()]
        d=map_coordinates(self.sdf,coords,order=1,mode='constant',cval=1.)
        gx=map_coordinates(self.gx,coords,order=1,mode='constant',cval=0.)
        gy=map_coordinates(self.gy,coords,order=1,mode='constant',cval=0.)
        return d,np.c_[gx,gy]@self.rotation.T

    def align(self,points,origin,prior=None):
        """Robust map registration; dynamic returns are truncated outliers."""
        points=np.asarray(points);source=points[::6]-origin
        guesses=[np.zeros(3)];costs=[]
        if prior is not None and np.linalg.norm(prior[:2])<1. and abs(prior[2])<.4:guesses.append(prior.copy())
        for guess in guesses:
            c,s=math.cos(guess[2]),math.sin(guess[2]);trial=source@np.array([[c,s],[-s,c]])+origin+guess[:2]
            d,_=self.signed(trial);costs.append(float(np.mean(np.minimum(abs(d),.12))))
        # Normal motion only needs a local refinement. Reserve the grid recovery
        # for a poor PF/prior registration instead of running it on every scan.
        if min(costs)>.045:
            translations=np.array(list(itertools.product([-.4,-.2,0.,.2,.4],repeat=2)))
            for angle in [-.16,-.08,0.,.08,.16]:
                c,s=math.cos(angle),math.sin(angle);rotated=source@np.array([[c,s],[-s,c]])
                trial=rotated[None,:,:]+origin+translations[:,None,:]
                d,_=self.signed(trial.reshape(-1,2));score=np.mean(np.minimum(abs(d.reshape(len(translations),-1)),.12),axis=1)
                j=int(np.argmin(score));guesses.append(np.r_[translations[j],angle]);costs.append(score[j])
        correction=guesses[int(np.argmin(costs))]
        source=points[::3]-origin
        for _ in range(12):
            angle=correction[2];c,s=math.cos(angle),math.sin(angle);rotated=source@np.array([[c,s],[-s,c]])
            transformed=rotated+origin+correction[:2];distance,normal=self.signed(transformed)
            mask=(abs(distance)<.22)&(np.linalg.norm(normal,axis=1)>.2)
            if mask.sum()<30:break
            J=np.c_[normal[:,0],normal[:,1],-normal[:,0]*rotated[:,1]+normal[:,1]*rotated[:,0]][mask];error=distance[mask]
            weight=np.minimum(1.,.035/np.maximum(abs(error),1e-5))
            step=np.linalg.solve(J.T@(weight[:,None]*J)+np.diag([.02,.02,.1]),-J.T@(weight*error))
            proposal=correction+step
            if np.linalg.norm(proposal[:2])>1. or abs(proposal[2])>.4:break
            correction=proposal
            if np.linalg.norm(step)<1e-4:break
        c,s=math.cos(correction[2]),math.sin(correction[2]);world=(points-origin)@np.array([[c,s],[-s,c]])+origin+correction[:2]
        distance,_=self.signed(world[::3]);fraction=float(np.mean(abs(distance)<.08));residual=float(np.sqrt(np.mean(np.minimum(distance**2,.22**2))))
        return world,correction,residual,fraction

    def clearance(self,points,precise=False):
        world=np.asarray(points);p=(world-self.origin)@self.rotation/self.resolution-.5
        result=map_coordinates(self.edt,[p[...,1].ravel(),p[...,0].ravel()],order=1,mode='constant',cval=-1).reshape(p.shape[:-1])
        if not precise or self.wall_tree is None:return result
        # EDT minus a cell half-diagonal is a conservative lower bound. Close to
        # a wall, compute distance to the actual closed occupied cell squares so
        # this approximation does not consume an extra 1--3cm of a narrow gap.
        flat=result.ravel();cells=p.reshape(-1,2);xy=world.reshape(-1,2)
        indices=np.flatnonzero((flat>=0)&(flat<.35))
        if not len(indices):return result
        distance,nearest=self.wall_tree.query(xy[indices],k=min(8,len(self.wall_tree.data)))
        if distance.ndim==1:distance=distance[:,None];nearest=nearest[:,None]
        delta=(xy[indices,None,:]-self.wall_tree.data[nearest])@self.rotation
        exact=np.linalg.norm(np.maximum(abs(delta)-self.resolution/2,0.),axis=-1).min(axis=1)
        diagonal=self.resolution/math.sqrt(2)
        # Certify that every unqueried cell is too far away. If not, search all
        # centers that could have a closer corner; never overestimate clearance.
        uncertain=np.flatnonzero(distance[:,-1]-diagonal<exact-1e-12)
        for j in uncertain:
            nearby=self.wall_tree.query_ball_point(xy[indices[j]],exact[j]+diagonal+1e-10)
            delta=(xy[indices[j]]-self.wall_tree.data[nearby])@self.rotation
            exact[j]=np.linalg.norm(np.maximum(abs(delta)-self.resolution/2,0.),axis=1).min()
        # Negative EDT values remain blocked, including occupied cells and unknown.
        flat[indices]=exact
        return result


def quintic(x, length, start, finish):
    """Position and first/second s derivatives with C2 endpoint constraints."""
    a0,a1,a2=start[0],start[1]*length,start[2]*length**2/2
    rhs=np.array([finish[0]-a0-a1-a2,finish[1]*length-a1-2*a2,finish[2]*length**2-2*a2])
    a3,a4,a5=np.array([[10,-4,.5],[-15,7,-1],[6,-3,.5]])@rhs
    z=np.clip(np.asarray(x)/length,0,1)
    d=a0+z*(a1+z*(a2+z*(a3+z*(a4+z*a5))))
    dp=(a1+z*(2*a2+z*(3*a3+z*(4*a4+z*5*a5))))/length
    dd=(2*a2+z*(6*a3+z*(12*a4+z*20*a5)))/length**2
    return d,dp,dd


@dataclass
class Candidate:
    s: np.ndarray
    d: np.ndarray
    xy: np.ndarray
    yaw: np.ndarray
    curvature: np.ndarray
    speed: np.ndarray
    offset: float
    arc: np.ndarray
    reason: str = ''
    cost: float = math.inf
    min_clearance: float = math.inf
    components: dict = field(default_factory=dict)


class Lattice:
    def __init__(self,reference,config=None):
        self.ref=reference;self.cfg=config or Config();self.previous=None;self.reuse_ticks=0;self.current_speed=0.;self.boundary_tree=None
        count=self.cfg.footprint_circles
        if count<2:raise ValueError('footprint_circles must be at least 2')
        self.circle_offsets=(np.arange(count)+.5)*self.cfg.length/count-self.cfg.length/2
        # Every longitudinal slice of the rectangle fits in one of these circles.
        self.body_radius=math.hypot(self.cfg.width/2,self.cfg.length/(2*count))+self.cfg.margin
        self.corner_radius=math.hypot(self.cfg.width/2,self.cfg.length/2)
        max_k=math.tan(self.cfg.max_steer)/self.cfg.wheelbase
        self.radius=self.body_radius+self.cfg.step_m/2*(1+self.corner_radius*max_k)

    def generate(self,s0,state,offset,transition,hold_until,knots=None):
        c=self.cfg;h=max(c.horizon_m,state[2]*c.horizon_s+2)
        ss=np.linspace(0,h,math.ceil(h/c.step_m)+1);s=s0+ss
        p,u,v,t,n,ts,tss=self.ref.frame(s)
        d0=float((state[:2]-p[0])@n[0]);error=math.atan2(math.sin(state[3]-math.atan2(t[0,1],t[0,0])),math.cos(state[3]-math.atan2(t[0,1],t[0,0])))
        dp0=float(np.clip(np.tan(error)*(np.linalg.norm(u[0])-ts[0]*d0),-1.2,1.2))
        dd0=0.
        # Keep curvature at the splice close to the last feasible selected curve.
        if self.previous is not None:
            j=int(np.argmin(np.linalg.norm(self.previous.xy-state[:2],axis=1)))
            k0=self.previous.curvature[j];a=np.linalg.norm(u[0])-ts[0]*d0
            dd0=float(np.clip((k0*(a*a+dp0*dp0)**1.5-a*(ts[0]*a)-dp0*(tss[0]*d0+2*ts[0]*dp0))/max(a,.2),-1.2,1.2))
        d,dp,dd=quintic(ss,transition,(d0,dp0,dd0),(offset,0,0))
        end=max(transition,hold_until)
        after=ss>transition;d[after]=offset;dp[after]=0;dd[after]=0
        ret=ss>end
        if ret.any():
            d[ret],dp[ret],dd[ret]=quintic(ss[ret]-end,c.return_length,(offset,0,0),(0,0,0))
        if knots:
            # Multi-obstacle lattice: independent lateral goals with a C2 plateau
            # spanning each sensed surface, rather than one offset for the horizon.
            nodes=[(0.,d0,dp0,dd0)]+[(float(a),float(b),0.,0.) for a,b in knots]
            d[:]=nodes[-1][1];dp[:]=0.;dd[:]=0.
            for left,right in zip(nodes,nodes[1:]):
                a,b=left[0],right[0]
                mask=(ss>=a)&(ss<=b)
                if b-a>1e-4 and mask.any():
                    d[mask],dp[mask],dd[mask]=quintic(ss[mask]-a,b-a,left[1:],right[1:])
        xy=p+d[:,None]*n
        n1=-ts[:,None]*t;n2=-tss[:,None]*t-ts[:,None]**2*n
        first=u+dp[:,None]*n+d[:,None]*n1
        second=v+dd[:,None]*n+2*dp[:,None]*n1+d[:,None]*n2
        norm=np.linalg.norm(first,axis=1)
        k=(first[:,0]*second[:,1]-first[:,1]*second[:,0])/np.maximum(norm,.01)**3
        yaw=np.unwrap(np.arctan2(first[:,1],first[:,0]));arc=np.r_[0,np.cumsum(np.linalg.norm(np.diff(xy,axis=0),axis=1))]
        speed=np.minimum(self.ref.speeds(s),np.minimum(c.max_speed,np.sqrt(c.max_lateral_accel/np.maximum(abs(k),.001))))
        steering=np.arctan(c.wheelbase*k)
        rate_per_m=np.abs(np.gradient(steering,arc))
        speed=np.minimum(speed,c.max_steer_rate/np.maximum(rate_per_m,.001))
        # Closed-form cumulative minima are equivalent to the backward/forward
        # reachability recurrences, avoiding two Python loops for every candidate.
        speed=np.sqrt(np.maximum(0.,np.minimum.accumulate((speed**2+2*c.decel*arc)[::-1])[::-1]-2*c.decel*arc))
        # This is a reference profile, not the vehicle's predicted speed state.
        # Pinning its first sample to measured speed erased the MPC's acceleration
        # error at every replan and caused unnecessary slow laps. The unchanged
        # MPC constrains actual acceleration from its measured initial state.
        speed=np.sqrt(np.maximum(0.,np.minimum.accumulate(speed**2-2*c.accel*arc)+2*c.accel*arc))
        out=Candidate(s,d,xy,yaw,k,speed,offset,arc)
        if np.any(norm<.2) or np.max(abs(steering))>c.max_steer:out.reason='curvature'
        return out

    def footprints(self,path):
        tangent=np.c_[np.cos(path.yaw),np.sin(path.yaw)]
        return path.xy[:,None,:]+self.circle_offsets[None,:,None]*tangent[:,None,:]

    def footprint_radii(self,path):
        ds=np.diff(path.arc)
        spacing=np.maximum(np.r_[ds[0],ds],np.r_[ds,ds[-1]])
        k=np.abs(path.curvature)
        local_k=np.maximum(k,np.maximum(np.r_[k[0],k[:-1]],np.r_[k[1:],k[-1]]))
        return self.body_radius+.5*spacing*(1+self.corner_radius*local_k)

    def clearances(self,path,static_map,tree,circles=None,radius=None):
        if circles is None:circles=self.footprints(path)
        if radius is None:radius=self.footprint_radii(path)
        wall=static_map.clearance(circles,precise=True)-radius[:,None]
        if self.boundary_tree is not None:
            sensed=self.boundary_tree.query(circles.reshape(-1,2))[0].reshape(wall.shape)-radius[:,None]
            wall=np.minimum(wall,sensed)
        obs=np.full(wall.shape,math.inf) if tree is None else tree.query(circles.reshape(-1,2))[0].reshape(wall.shape)-radius[:,None]
        return wall,obs

    def check(self,path,static_map,tree):
        if path.reason:return
        circles=self.footprints(path);radius=self.footprint_radii(path)
        # Reject proven collisions on a sparse subset before the expensive full
        # swept check. Every surviving path still gets the complete dense check.
        probe=circles[::4].reshape(-1,2);r=np.repeat(radius[::4],len(self.circle_offsets))
        for obstacle_tree,reason in [(tree,'sensor_obstacle'),(self.boundary_tree,'wall_or_scan')]:
            if obstacle_tree is not None:
                gap=obstacle_tree.query(probe)[0]-r
                if gap.min()<0:
                    path.reason=reason;path.min_clearance=float(gap.min());return
        if static_map.wall_tree is not None:
            # A square cell contains its inscribed circle. Intersection with
            # that circle proves intersection with the cell (rotation invariant).
            upper=static_map.wall_tree.query(probe)[0]-static_map.resolution/2-r
            if upper.min()<0:
                path.reason='wall';path.min_clearance=float(upper.min());return
        wall,obs=self.clearances(path,static_map,tree,circles,radius)
        path.min_clearance=float(min(wall.min(),obs.min()))
        if obs.min()<0:path.reason='sensor_obstacle'
        elif wall.min()<0:path.reason='wall_or_scan' if self.boundary_tree is not None else 'wall'
        near_boundary=np.where(wall.min(axis=1)<self.cfg.margin,wall.min(axis=1),np.inf)
        proximity=np.minimum(obs.min(axis=1),near_boundary)
        if not path.reason and np.isfinite(proximity).any():
            # Tight passes need smaller tracking error than fast open-track
            # driving. An unclassified scan return still limits very tight gaps.
            limit=self.cfg.obstacle_speed_floor+self.cfg.obstacle_speed_gain*proximity
            preview=path.arc+self.current_speed*self.cfg.reaction_time
            limit=np.interp(preview,path.arc,limit)
            speed=np.minimum(path.speed,limit)
            speed=np.sqrt(np.maximum(0.,np.minimum.accumulate((speed**2+2*self.cfg.decel*path.arc)[::-1])[::-1]-2*self.cfg.decel*path.arc))
            path.speed=np.sqrt(np.maximum(0.,np.minimum.accumulate(speed**2-2*self.cfg.accel*path.arc)+2*self.cfg.accel*path.arc))

    def stopping_reference(self,state,static_map,tree,current_curvature=None):
        # A zero-speed straight reference unwound steering while the car was
        # still moving in a corner. Preserve measured turning during braking;
        # the existing MPC remains the only source of steering/speed commands.
        k=0.
        if current_curvature is not None and np.isfinite(current_curvature):k=float(current_curvature)
        elif self.previous is not None:
            i=int(np.argmin(np.linalg.norm(self.previous.xy-state[:2],axis=1)));k=float(self.previous.curvature[i])
        k=float(np.clip(k,-math.tan(self.cfg.max_steer)/self.cfg.wheelbase,math.tan(self.cfg.max_steer)/self.cfg.wheelbase))
        length=max(.3,min(self.cfg.horizon_m,state[2]**2/(2*self.cfg.decel)+state[2]*.25))
        h=np.linspace(0,length,max(4,math.ceil(length/self.cfg.step_m)+1));yaw=state[3]+k*h
        if abs(k)<1e-6:xy=state[:2]+h[:,None]*[math.cos(state[3]),math.sin(state[3])]
        else:xy=state[:2]+np.c_[(np.sin(yaw)-math.sin(state[3]))/k,(-np.cos(yaw)+math.cos(state[3]))/k]
        s0,d0=self.ref.project(state[:2]);zeros=np.zeros(len(h))
        stop=Candidate(float(s0[0])+h,np.full(len(h),d0[0]),xy,yaw,np.full(len(h),k),zeros,0.,h)
        wall,obs=self.clearances(stop,static_map,tree);valid=np.minimum(wall.min(axis=1),obs.min(axis=1))>=0
        bad=np.flatnonzero(~valid);end=int(bad[0]) if len(bad) else len(h)
        if end>=3:
            stop=replace(stop,s=stop.s[:end],d=stop.d[:end],xy=stop.xy[:end],yaw=stop.yaw[:end],curvature=stop.curvature[:end],speed=stop.speed[:end],arc=stop.arc[:end])
            stop.min_clearance=float(min(wall[:end].min(),obs[:end].min()))
        else:
            # Already at an unsafe boundary: never send a moving command through
            # it. Keep a tiny curved zero-speed reference for the MPC stop.
            tiny=np.linspace(0,min(.03,length),4);tiny_yaw=state[3]+k*tiny
            if abs(k)<1e-6:tiny_xy=state[:2]+tiny[:,None]*[math.cos(state[3]),math.sin(state[3])]
            else:tiny_xy=state[:2]+np.c_[(np.sin(tiny_yaw)-math.sin(state[3]))/k,(-np.cos(tiny_yaw)+math.cos(state[3]))/k]
            stop=Candidate(float(s0[0])+tiny,np.full(4,d0[0]),tiny_xy,tiny_yaw,np.full(4,k),np.zeros(4),0.,tiny,min_clearance=float(min(wall.min(),obs.min())))
        stop.reason='stop'
        return stop

    def cost(self,path,previous_tree):
        c=self.cfg
        continuity=0. if previous_tree is None else float(np.mean(previous_tree.query(path.xy[:min(50,len(path.xy))])[0]**2))
        steer=np.arctan(c.wheelbase*path.curvature)
        components=dict(deviation=c.w_deviation*float(np.mean(path.d**2)),clearance=c.w_clearance/max(path.min_clearance+.12,.01),curvature=c.w_curvature*float(np.mean(path.curvature**2)),steering=c.w_steering*float(np.mean(np.gradient(steer,path.arc)**2)),continuity=c.w_continuity*continuity,time=c.w_time*float(np.sum(np.diff(path.arc)/np.maximum((path.speed[1:]+path.speed[:-1])/2,.3))),length=c.w_length*float(path.arc[-1]))
        path.components=components;path.cost=sum(components.values())

    def plan(self,state,static_map,obstacle_points,current_curvature=None,boundary_points=None):
        boundaries=np.asarray(boundary_points).reshape(-1,2) if boundary_points is not None else np.empty((0,2))
        self.boundary_tree=cKDTree(boundaries) if len(boundaries) else None
        self.current_speed=float(state[2])
        s0,d0=self.ref.project(state[:2]);s0=float(s0[0]);points=np.asarray(obstacle_points).reshape(-1,2)
        tree=cKDTree(points) if len(points) else None
        old_tree=cKDTree(self.previous.xy) if self.previous is not None else None
        # Obstacles are sensed surface points, not spawned object centers.
        hold=0.;first=math.inf
        if len(points):
            nearby=points[np.linalg.norm(points-state[:2],axis=1)<self.cfg.horizon_m+2]
            if len(nearby):
                sp,dp=self.ref.project(nearby);forward=(sp-s0+self.ref.total/2)%self.ref.total-self.ref.total/2
                mask=(forward>-.6)&(forward<self.cfg.horizon_m)&(abs(dp)<self.radius+.3)
                if mask.any():hold=float(np.max(forward[mask]))+.7;first=float(np.min(forward[mask]))
        candidates=[]
        # A suffix of the previous path is a candidate, never an unchecked fallback.
        # It prevents a newly shortened transition from making a still-safe pass
        # look impossible when the obstacle is already beside the car.
        retained=None
        if self.previous is not None:
            old=self.previous;i=int(np.argmin(np.linalg.norm(old.xy-state[:2],axis=1)));i=max(0,i-1)
            if old.arc[-1]-old.arc[i]>max(2.,state[2]*self.cfg.horizon_s+.5) and np.linalg.norm(old.xy[i]-state[:2])<.4:
                retained=replace(old,s=old.s[i:].copy(),d=old.d[i:].copy(),xy=old.xy[i:].copy(),yaw=old.yaw[i:].copy(),curvature=old.curvature[i:].copy(),speed=old.speed[i:].copy(),arc=old.arc[i:]-old.arc[i],reason='',components={})
                self.check(retained,static_map,tree)
                if not retained.reason:self.cost(retained,old_tree)
                candidates.append(retained)
        # When the raceline recovery is safe, use it directly. This both avoids
        # lateral wandering and reserves the full lattice computation for avoidance.
        nominal=self.generate(s0,state,0.,max(self.cfg.transitions),0.)
        self.check(nominal,static_map,tree)
        candidates.append(nominal)
        if not nominal.reason:
            self.cost(nominal,old_tree)
            # Nominal length is longer than a retained suffix; compare costs per
            # metre so shortening the old path does not make it artificially cheap.
            options=[nominal]+([retained] if retained is not None and not retained.reason else [])
            best=min(options,key=lambda p:p.cost/max(p.arc[-1],.1))
            self.previous=best;self.reuse_ticks=0
            return best,candidates,'selected'
        if retained is not None and not retained.reason and self.reuse_ticks<3:
            # Recheck a safe suffix every tick, but regenerate the full lattice at
            # least every fourth tick. This keeps sensor callbacks responsive.
            self.reuse_ticks+=1;self.previous=retained
            return retained,candidates,'selected'
        self.reuse_ticks=0
        # Include raceline recovery even with no obstacle; avoid arbitrary sideways shifts.
        offsets=np.unique(np.r_[np.linspace(-self.cfg.max_offset,self.cfg.max_offset,self.cfg.offsets),float(d0[0]),self.previous.offset if self.previous is not None else 0.])
        transitions=list(self.cfg.transitions)
        if np.isfinite(first):transitions=sorted(set(transitions+[max(1.,first-.65)]))
        for offset in offsets:
            for transition in transitions:
                # Complete lateral motion before the blocking surface where possible.
                tr=transition
                if abs(offset)<1e-6:tr=max(transition,2.)
                path=self.generate(s0,state,float(offset),tr,hold)
                self.check(path,static_map,tree)
                if not path.reason:self.cost(path,old_tree)
                candidates.append(path)
        # Generate alternating lateral goals only from sensor-derived s,d groups.
        # No object placement, seed, waypoint ID or Berlin coordinate is consulted.
        if len(points):
            near=points[np.linalg.norm(points-state[:2],axis=1)<self.cfg.horizon_m+1]
            if len(near):
                sp,dp=self.ref.project(near);fwd=(sp-s0+self.ref.total/2)%self.ref.total-self.ref.total/2
                mask=(fwd>.5)&(fwd<self.cfg.horizon_m-1)&(abs(dp)<self.cfg.max_offset+self.radius)
                fwd,dp=fwd[mask],dp[mask];order=np.argsort(fwd);fwd,dp=fwd[order],dp[order]
                groups=[]
                if len(fwd):
                    for indices in np.split(np.arange(len(fwd)),np.flatnonzero(np.diff(fwd)>.65)+1):
                        if len(indices):groups.append((float(fwd[indices[0]]),float(fwd[indices[-1]]),float(min(dp[indices])),float(max(dp[indices]))))
                groups=groups[:3]
                if groups and not any(not p.reason for p in candidates):
                    # A uniform 20cm grid can miss a valid 3--5cm lateral band.
                    # Seed additional goals from sensed obstacle edges, keeping
                    # the vehicle inflation and all final hard checks unchanged.
                    adaptive=[]
                    for begin,end,right,left in groups:
                        for extra in (0.,.04,.08):
                            adaptive.extend([right-self.radius-extra,left+self.radius+extra])
                    for offset in np.unique(np.round(adaptive,2)):
                        if abs(offset)>self.cfg.max_offset:continue
                        for transition in self.cfg.transitions:
                            path=self.generate(s0,state,float(offset),float(transition),hold)
                            self.check(path,static_map,tree)
                            if not path.reason:self.cost(path,old_tree)
                            candidates.append(path)
                if len(groups)>=2 and not any(not p.reason for p in candidates):
                    options=[]
                    for begin,end,right,left in groups:
                        offsets=np.unique(np.clip([right-self.radius-.08,right-self.radius-.23,left+self.radius+.08,left+self.radius+.23],-self.cfg.max_offset,self.cfg.max_offset))
                        options.append(offsets)
                    combinations=list(itertools.product(*options))
                    combinations.sort(key=lambda values:sum(v*v for v in values)+sum((b-a)**2/max(groups[i+1][0]-groups[i][1],.2) for i,(a,b) in enumerate(zip(values,values[1:]))))
                    for values in combinations[:24]:
                        knots=[];valid=True
                        for group,offset in zip(groups,values):
                            begin,end,_,_=group;entry=max(.5,begin-self.cfg.length/2-.12);exit=end+self.cfg.length/2+.12
                            if knots and entry<=knots[-1][0]+.05:valid=False;break
                            knots.extend([(entry,float(offset)),(exit,float(offset))])
                        if not valid:continue
                        knots.append((knots[-1][0]+self.cfg.return_length,0.))
                        path=self.generate(s0,state,float(values[0]),self.cfg.transitions[0],hold,knots=knots)
                        self.check(path,static_map,tree)
                        if not path.reason:self.cost(path,old_tree)
                        candidates.append(path)
        feasible=[p for p in candidates if not p.reason]
        if feasible:
            best=min(feasible,key=lambda p:p.cost/max(p.arc[-1],.1));self.previous=best
            return best,candidates,'selected'
        stop=self.stopping_reference(state,static_map,tree,current_curvature)
        return stop,candidates,'all_blocked'

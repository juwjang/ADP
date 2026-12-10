"""Frenet LTV bicycle MPC: states [lateral error,heading error,steering,speed].
Inputs [steering rate,acceleration]. No ground-truth or obstacle input.
"""
import math
import numpy as np
from scipy import sparse
import osqp
from .fast_qp import solve_fast

class BicycleMPC:
    solve_fast=solve_fast
    def __init__(self,n=20,dt=.08,L=.3302,max_steer=.4189,max_rate=3.2,max_accel=9.51,max_speed=20.,q_xy=20.,q_speed=4.,q_yaw=10.,r_accel=.02,r_steer=.2,rd_steer=4.,max_lateral_accel=2.5,reuse_solver=False,fast_matrix=False):
        self.reuse_solver=reuse_solver;self.fast_matrix=fast_matrix;self.solver=None
        self.n=n;self.dt=dt;self.L=L;self.ms=max_steer;self.mr=max_rate;self.ma=max_accel;self.mv=max_speed;self.lat=max_lateral_accel;self.previous=None;self.ns=4*(n+1);self.nz=self.ns+2*n
        self.Q=np.tile([q_xy,q_yaw,r_steer,q_speed],n+1);self.Q[-4:]*=3
        self.P=sparse.diags(2*np.r_[self.Q,np.tile([rd_steer,r_accel],n)],format='csc')
        self.eye=sparse.eye(self.nz,format='csc')
    def solve(self,state,ref,curvature,previous_steer,period=.025):
        if self.fast_matrix:return self.solve_fast(state,ref,curvature,previous_steer,period)
        n=self.n;dt=self.dt;nx=self.ns
        heading=ref[0,3];normal=np.array([-math.sin(heading),math.cos(heading)])
        ey=float((state[:2]-ref[0,:2])@normal);eps=math.atan2(math.sin(state[3]-heading),math.cos(state[3]-heading));initial=[ey,eps,previous_steer,state[2]]
        rr=list(range(4));cc=list(range(4));values=[1.]*4;rhs=list(initial);target=[]
        for k in range(n+1):target.extend([0,0,np.clip(math.atan(self.L*curvature[k]),-self.ms,self.ms),ref[k,2]])
        for k in range(n):
            v=max(ref[k,2],.1);ff=np.clip(math.atan(self.L*curvature[k]),-self.ms,self.ms);gain=v/(self.L*math.cos(ff)**2)
            A=np.eye(4);A[0,1]=v*dt;A[1,2]=gain*dt
            B=np.zeros((4,2));B[2,0]=dt;B[3,1]=dt;C=np.array([0,-gain*ff*dt,0,0]);row=4*(k+1)
            for j in range(4):
                for i in range(4):rr.append(row+j);cc.append(4*k+i);values.append(-A[j,i])
            for j in range(4):rr.append(row+j);cc.append(row+j);values.append(1.)
            for j in range(4):
                for i in range(2):rr.append(row+j);cc.append(nx+2*k+i);values.append(-B[j,i])
            rhs.extend(C)
        eq=sparse.csc_matrix((values,(rr,cc)),shape=(4*(n+1),self.nz));lower=np.full(self.nz,-np.inf);upper=np.full(self.nz,np.inf)
        lower[2:nx:4]=-self.ms;upper[2:nx:4]=self.ms;lower[3:nx:4]=0;upper[3:nx:4]=self.mv
        # Advance the first input for the actual 40 Hz control period, not model_dt.
        # A tighter first rate bound makes the first dt-sized prediction advance by <= rate*period.
        lower[nx::2]=-self.mr;upper[nx::2]=self.mr;lower[nx]=-self.mr*period/dt;upper[nx]=self.mr*period/dt
        lower[nx+1::2]=-self.ma;upper[nx+1::2]=self.ma
        for k in range(1,n+1):upper[4*k+3]=min(self.mv,max(math.sqrt(self.lat/max(abs(curvature[k]),.001)),state[2]-self.ma*dt*k+.01))
        A=sparse.vstack([eq,self.eye],format='csc');q=np.r_[-2*self.Q*np.array(target),np.zeros(2*n)];lb=np.r_[rhs,lower];ub=np.r_[rhs,upper]
        if self.reuse_solver and self.solver is not None:
            solver=self.solver;solver.update(q=q,Ax=A.data,l=lb,u=ub)
        else:
            solver=osqp.OSQP();solver.setup(P=self.P,q=q,A=A,l=lb,u=ub,verbose=False,eps_abs=1e-4,eps_rel=1e-4,max_iter=3000,polishing=False)
            if self.reuse_solver:self.solver=solver
        if self.previous is not None:solver.warm_start(x=self.previous)
        out=solver.solve();ok=out.info.status_val in (1,2) and out.x is not None and np.isfinite(out.x).all()
        if not ok:return None,None,out.info.status,out.info.iter
        self.previous=out.x;states=out.x[:nx].reshape(n+1,4);inputs=out.x[nx:].reshape(n,2)
        controls=np.c_[inputs[:,1],states[1:,2]];pred=np.zeros((n+1,4));pred[:,0]=ref[:,0]-np.sin(ref[:,3])*states[:,0];pred[:,1]=ref[:,1]+np.cos(ref[:,3])*states[:,0];pred[:,2]=states[:,3];pred[:,3]=ref[:,3]+states[:,1]
        return controls,pred,out.info.status,out.info.iter

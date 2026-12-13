"""Same Frenet LTV QP, with invariant CSC sparsity assembled once."""
import math
import numpy as np
from scipy import sparse
import osqp


def solve_fast(self,state,ref,curvature,previous_steer,period=.025):
    n=self.n;nx=self.ns;dt=self.dt;neq=4*(n+1)
    if not hasattr(self,'_fast_A'):
        rr=list(range(4));cc=list(range(4));vv=[1.]*4
        for k in range(n):
            row=4*(k+1)
            for j in range(4):
                rr.extend([row+j,row+j]);cc.extend([4*k+j,row+j]);vv.extend([-1.,1.])
            rr.extend([row,row+1,row+2,row+3]);cc.extend([4*k+1,4*k+2,nx+2*k,nx+2*k+1]);vv.extend([-dt,-dt,-dt,-dt])
        for j in range(self.nz):rr.append(neq+j);cc.append(j);vv.append(1.)
        A=sparse.csc_matrix((vv,(rr,cc)),shape=(neq+self.nz,self.nz));A.sort_indices()
        positions={(int(A.indices[i]),j):i for j in range(A.shape[1]) for i in range(A.indptr[j],A.indptr[j+1])}
        self._fast_v=np.array([positions[(4*(k+1),4*k+1)] for k in range(n)])
        self._fast_gain=np.array([positions[(4*(k+1)+1,4*k+2)] for k in range(n)])
        self._fast_A=A
    kappa=np.asarray(curvature);ff=np.clip(np.arctan(self.L*kappa),-self.ms,self.ms)
    velocity=np.maximum(ref[:n,2],.1);gain=velocity/(self.L*np.cos(ff[:n])**2)
    A=self._fast_A;A.data[self._fast_v]=-velocity*dt;A.data[self._fast_gain]=-gain*dt
    heading=ref[0,3];ey=float((state[:2]-ref[0,:2])@[-math.sin(heading),math.cos(heading)])
    error=math.atan2(math.sin(state[3]-heading),math.cos(state[3]-heading))
    rhs=np.zeros(neq);rhs[:4]=[ey,error,previous_steer,state[2]];rhs[5::4]=-gain*ff[:n]*dt
    target=np.zeros((n+1,4));target[:,2]=ff;target[:,3]=ref[:,2]
    lower=np.full(self.nz,-np.inf);upper=np.full(self.nz,np.inf)
    lower[2:nx:4]=-self.ms;upper[2:nx:4]=self.ms;lower[3:nx:4]=0;upper[3:nx:4]=self.mv
    lower[nx::2]=-self.mr;upper[nx::2]=self.mr;lower[nx]=-self.mr*period/dt;upper[nx]=self.mr*period/dt
    lower[nx+1::2]=-self.ma;upper[nx+1::2]=self.ma
    upper[7:nx:4]=np.minimum(self.mv,np.maximum(np.sqrt(self.lat/np.maximum(np.abs(kappa[1:]),.001)),state[2]-self.ma*dt*np.arange(1,n+1)+.01))
    q=np.r_[-2*self.Q*target.ravel(),np.zeros(2*n)];lb=np.r_[rhs,lower];ub=np.r_[rhs,upper]
    if self.reuse_solver and self.solver is not None:
        solver=self.solver;solver.update(q=q,Ax=A.data,l=lb,u=ub)
    else:
        solver=osqp.OSQP();solver.setup(P=self.P,q=q,A=A,l=lb,u=ub,verbose=False,eps_abs=1e-4,eps_rel=1e-4,max_iter=3000,polishing=False)
        if self.reuse_solver:self.solver=solver
    if self.previous is not None:solver.warm_start(x=self.previous)
    out=solver.solve()
    if out.info.status_val not in (1,2) or out.x is None or not np.isfinite(out.x).all():return None,None,out.info.status,out.info.iter
    self.previous=out.x;states=out.x[:nx].reshape(n+1,4);inputs=out.x[nx:].reshape(n,2)
    controls=np.c_[inputs[:,1],states[1:,2]];pred=np.zeros((n+1,4))
    pred[:,0]=ref[:,0]-np.sin(ref[:,3])*states[:,0];pred[:,1]=ref[:,1]+np.cos(ref[:,3])*states[:,0];pred[:,2]=states[:,3];pred[:,3]=ref[:,3]+states[:,1]
    return controls,pred,out.info.status,out.info.iter

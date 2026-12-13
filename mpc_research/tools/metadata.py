"""Pure XY-derived tangent/curvature. Coordinates and speed are never changed."""
import numpy as np
from scipy.interpolate import CubicSpline


def geometry(xy):
    xy=np.asarray(xy,dtype=float)
    if len(xy)<3 or not np.isfinite(xy).all():raise ValueError('invalid XY path')
    ds=np.linalg.norm(np.diff(xy,axis=0),axis=1);arc=np.r_[0.,np.cumsum(ds)]
    keep=np.r_[True,ds>1e-6];unique=xy[keep];ss=arc[keep]
    if len(unique)<3:raise ValueError('degenerate path')
    closed=np.linalg.norm(unique[0]-unique[-1])<1e-8 and len(unique)>4
    if closed:
        fit=unique.copy();fit[-1]=fit[0]
        spline=CubicSpline(ss,fit,bc_type='periodic')
    else:spline=CubicSpline(ss,unique)
    first=spline(arc,1);second=spline(arc,2);norm=np.linalg.norm(first,axis=1)
    if np.min(norm)<1e-3:raise ValueError('undefined path tangent')
    psi=np.unwrap(np.arctan2(first[:,1],first[:,0]))
    curvature=(first[:,0]*second[:,1]-first[:,1]*second[:,0])/norm**3
    return psi,curvature

"""Scalar speed envelope on the existing path; never generates a path."""
import numpy as np
from scipy.spatial import cKDTree

def obstacle_envelope(xy,arc,progress,scan_world,limits,decel,corridor=.235,stand_off=.45):
 if len(scan_world)==0:return limits.copy(),None
 distances,indices=cKDTree(xy).query(scan_world)
 eligible=(distances<corridor)&(arc[indices]>progress+.1)
 if not np.any(eligible):return limits.copy(),None
 stop_arc=float(np.min(arc[indices[eligible]]))-stand_off
 cap=np.sqrt(2*decel*np.maximum(stop_arc-arc,0.))
 return np.minimum(limits,cap),stop_arc-progress

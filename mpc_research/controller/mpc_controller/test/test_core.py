import numpy as np
from mpc_controller.core import BicycleMPC

def test_constraints_and_straight_tracking():
    c=BicycleMPC(n=12);ref=np.array([[k*.16,0,2,0] for k in range(13)]);u,x,status,_=c.solve(np.array([0.,0.,2.,0.]),ref,[0]*13,0)
    assert status.startswith('solved')
    assert np.max(np.abs(u[:,1]))<.001
    assert np.max(np.abs(u[:,0]))<=9.52
    assert np.max(np.abs(np.diff(u[:,1])))<=3.2*.08+.002

def test_turn_and_first_steering_rate():
    c=BicycleMPC(n=12);ref=np.array([[k*.16,.03*k*k,2,.05*k] for k in range(13)]);u,x,_,_=c.solve(np.array([0.,0.,2.,0.]),ref,[.3]*13,0)
    assert u is not None and u[0,1]>0
    assert abs(u[0,1])<=3.2*.025+.002
    assert np.max(np.abs(u[:,1]))<=.421

def test_curve_speed_envelope_and_initial_anchor():
    c=BicycleMPC(n=12,rd_steer=4.)
    ref=np.array([[k*.12,.01*k*k,2,.03*k] for k in range(13)])
    u,x,status,_=c.solve(np.array([0.,0.,2.,0.]),ref,[1.]*13,0)
    assert status.startswith('solved')
    assert np.max(x[1:,2])<=np.sqrt(2.5)+.01
    assert np.max(np.abs(u[:,1]))<=.421

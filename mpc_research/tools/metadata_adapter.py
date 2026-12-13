"""Independent metadata-only WpntArray adapter. No pose, scan, GT or drive input."""
import copy
import json
import time
import numpy as np
import rclpy
from rclpy.node import Node
from f110_msgs.msg import WpntArray
from std_msgs.msg import String
from metadata import geometry


class MetadataAdapter(Node):
    def __init__(self):
        super().__init__('mpc_metadata_adapter')
        self.pub=self.create_publisher(WpntArray,'/local_waypoints',10)
        self.diag=self.create_publisher(String,'/recovery/metadata',100)
        self.create_subscription(WpntArray,'/recovery/raw_waypoints',self.receive,10)

    def receive(self,message):
        start=time.perf_counter();accepted=False;error=None;heading_delta=None;curvature_delta=None
        if len(message.wpnts)<3:
            self.pub.publish(message)
        else:
            try:
                original=np.array([[w.x_m,w.y_m,w.vx_mps] for w in message.wpnts])
                psi,kappa=geometry(original[:,:2]);out=copy.deepcopy(message)
                oldpsi=np.array([w.psi_rad for w in message.wpnts]);oldk=np.array([w.kappa_radpm for w in message.wpnts])
                for w,heading,k in zip(out.wpnts,psi,kappa):w.psi_rad=float(heading);w.kappa_radpm=float(k)
                assert np.array_equal(original,np.array([[w.x_m,w.y_m,w.vx_mps] for w in out.wpnts]))
                heading_delta=float(np.max(np.abs(np.arctan2(np.sin(psi-oldpsi),np.cos(psi-oldpsi)))))
                curvature_delta=float(np.max(np.abs(kappa-oldk)))
                self.pub.publish(out);accepted=True
            except (ValueError,AssertionError) as exc:error=str(exc)
        self.diag.publish(String(data=json.dumps(dict(accepted=accepted,error=error,points=len(message.wpnts),
                              computation_ms=(time.perf_counter()-start)*1000,max_heading_change_rad=heading_delta,
                              max_curvature_change_radpm=curvature_delta,xy_and_speed_unchanged=accepted))))


def main():
    rclpy.init();node=MetadataAdapter()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.try_shutdown()


if __name__=='__main__':main()

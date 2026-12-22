import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from geometry_msgs.msg import Point
from rclpy.executors import MultiThreadedExecutor
from cone_interfaces.srv import RetrieveCones
from cone_interfaces.msg import ConeEntryArray, Segment
import numpy as np
import threading

BLUE = 0
YELLOW = 1


class ConeDB(Node):
    def __init__(self, empty=True, test=True):
        super().__init__('database')
        
        qos = QoSProfile(depth=10)
        self._lock = threading.Lock()
        self.th = 0.5
        self.cone_per_lane = 10
        self.srv = self.create_service(RetrieveCones, "retrieve_cones", self.retrieve_cones)
        self.sub = self.create_subscription(ConeEntryArray, "stereo/cone_coords", self.update_cones, qos, callback_group=self.default_callback_group)
        self.pub = self.create_publisher(Segment, "track/local", qos)

        self.test = test 
        if empty:
            self.color = np.zeros(200, dtype=np.uint8)
            self.cones = np.empty((200,3), dtype=np.float64)
            self.size = 200
            self.index = 0


    def retrieve_cones(self, car_pose):
        #pose supposed to be wrt to global frame
        point, quat = car_pose.pose.point, car_pose.pose.orientation
        w, x, y, z = quat.w, quat.x, quat.y, quat.z

        s = 2.0 * (w * z + x * y)
        c = 1.0 - 2.0 * (y * y + z * z)
        
        with self._lock:
            index = self.index
            cones, color = self.cones[:index].copy(), self.color[:index].copy()

        dx = (cones[:,0]-point.x)
        dy = (cones[:,1]-point.y)

        dist = np.square(dx)+np.square(dy)
        cos_angle = (dx * c + dy * s)/dist
        cost = dist/(cos_angle+1.05)

        blue_m, yellow_m = color==BLUE, color==YELLOW
        b_d, b_c, y_d, y_c = cost[blue_m], cones[blue_m], cost[yellow_m], cones[yellow_m]

        top_k_b = b_c[np.argsort(b_d)[:min(len(b_d), self.cone_per_lane)]]
        top_k_y = y_c[np.argsort(y_d)[:min(len(y_d), self.cone_per_lane)]]

        msg = Segment()
        msg.blue = [ Point(x=e[0], y=e[1], z=0.) for e in top_k_b ]
        msg.yellow = [ Point(x=e[0], y=e[1], z=0.) for e in top_k_y ]
        self.pub.publish(msg)

        return msg 



    def update_cones(self, cones):
        coords = np.asarray(cones.data, dtype=np.float64).reshape((cones.rows, cones.cols))
        color = np.asarray(cones.colors, dtype=np.uint8)
        in_weights = 1./np.square(np.asarray(cones.distances, dtype=np.float64))[:, None]
    
        with self._lock:
            if self.index==0:
                self.index = len(coords)
                self.cones[:self.index] = np.concatenate((coords, in_weights), axis=1)
                self.color[:self.index] = color
                self.get_logger().info(f"{self.index} new cones were inserted")
                return

            db_cones = self.cones[:self.index, :-1]
            db_color = self.color[:self.index]
            db_weight= self.cones[:self.index, -1:]

            color_diff = db_color[:, None] - color[None, :]


            diff = db_cones[:, None, :] - coords[None, :, :]
            distances = np.linalg.norm(diff, axis=-1)

            self.get_logger().info(f"distances computed! c_diff: {color_diff.shape}, dist: {distances.shape}, dets: {len(coords)}")
            db_idx, det_idx = np.nonzero((distances <= self.th) & (color_diff==0))
            if self.test:
                try:
                    assert np.unique(db_idx).size == db_idx.size #check that at most one detected cone is updating given db cone
                    assert np.unique(det_idx).size == det_idx.size #check that detected cone is updating at most one db cone
                except:
                    self.get_logger().error(f"bijective condition not satisfied:\ndb_idx: {db_idx}\ndet_idx: {det_idx}")

            weight_sum = db_weight[db_idx]+in_weights[det_idx]
            updated_coords = ((db_cones[db_idx]*db_weight[db_idx]) + (coords[det_idx]*in_weights[det_idx]))/weight_sum
            
            self.cones[db_idx] = np.concatenate((updated_coords, weight_sum), axis=1)
            self.get_logger().info(f"cones updated!")

            n_dets = len(coords)
            remaining = n_dets-len(det_idx)
            if remaining == 0:
                return
            
            if self.index+remaining>=self.size:
                self.size = min(self.size*2, 600) 
                new = np.empty((self.size, *self.cones.shape[1:]), dtype=self.cones.dtype)
                new_c = np.empty((self.size, *self.color.shape[1:]), dtype=self.color.dtype)
                new[:self.index] = self.cones[:self.index]
                new_c[:self.index] = self.color[:self.index]
                self.cones = new
                self.color = new_c  

            rem_dets = np.ones(n_dets, dtype=bool)
            rem_dets[det_idx] = False

            self.cones[self.index:self.index+remaining] = np.concatenate((coords[rem_dets], in_weights[rem_dets]), axis=1)
            self.color[self.index:self.index+remaining] = color[rem_dets]
            self.index += remaining
        
        self.get_logger().info(f"updated {len(det_idx)} cones, while {remaining} new cones were inserted")


def main(args=None):
    rclpy.init(args=args)
    database = ConeDB()

    executor = MultiThreadedExecutor()
    executor.add_node(database)
    try:
        executor.spin()
    except Exception as e:
        database.get_logger().error(f'Errore nodo: {str(e)}')

    finally:
        database.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

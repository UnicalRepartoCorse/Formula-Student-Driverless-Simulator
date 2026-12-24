"""
TF fsds/map -> fsds/FSCar dalla posa del global EKF (/odometry/global), e la stessa posa come
nav_msgs/Odometry (/odometry/global_fscar) per planner e Pure Pursuit.

L'odometria spostata su fsds/FSCar serve perche' rrt_node e pure_pursuit assumono una posa nel
baricentro e arretrano di lr: e' cosi' con il ground truth di FSDS. Con /odometry/global (base_link,
asse posteriore) l'arretramento verrebbe fatto due volte e il punto di riferimento del Pure Pursuit
finirebbe dietro l'auto. Con /odometry/global_fscar ricevono lo stesso punto del ground truth.

image_stereo porta i coni in fsds/map con questa TF, quindi il database coni riceve
le posizioni corrette dal GPS. In simulazione sostituisce la TF che pure_pursuit
pubblica dalla sua odometria (in sim.launch.py la sua /tf viene deviata).

Il global EKF stima base_link (centro dell'asse posteriore, static_tf.launch.py),
mentre fsds/FSCar e' l'origine dell'auto in FSDS. Il parametro base_link_to_fscar_x
e' la distanza in avanti tra i due, lungo l'asse dell'auto.
"""
import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


class GlobalPoseTf(Node):
    def __init__(self):
        super().__init__('global_pose_tf')
        self.declare_parameter('odom_topic', '/odometry/global')
        self.declare_parameter('parent_frame', 'fsds/map')
        self.declare_parameter('child_frame', 'fsds/FSCar')
        # Distanza tra base_link (stimato dal global EKF) e l'origine dell'auto FSDS. sim.launch.py usa 0:
        # in simulazione base_link coincide con l'origine dell'auto (gps_link a 0, sensori ricavati da li').
        self.declare_parameter('base_link_to_fscar_x', 0.0)
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('fscar_odom_topic', '/odometry/global_fscar')

        self.parent = self.get_parameter('parent_frame').value
        self.child = self.get_parameter('child_frame').value
        self.dx = float(self.get_parameter('base_link_to_fscar_x').value)
        self.publish_tf = bool(self.get_parameter('publish_tf').value)
        self.br = TransformBroadcaster(self) if self.publish_tf else None
        self.odom_pub = self.create_publisher(Odometry, self.get_parameter('fscar_odom_topic').value, 10)
        topic = self.get_parameter('odom_topic').value
        self.create_subscription(Odometry, topic, self.cb, 10)
        self.get_logger().info(f'TF {self.parent} -> {self.child} da {topic} (offset {self.dx} m)')

    def cb(self, msg: Odometry):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        x = p.x + self.dx * math.cos(yaw)
        y = p.y + self.dx * math.sin(yaw)

        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.parent
        out.child_frame_id = self.child
        out.pose = msg.pose
        out.pose.pose.position.x, out.pose.pose.position.y = x, y
        out.twist = msg.twist
        # velocita' del punto spostato in avanti di dx: v = v_base + w x r (componente laterale)
        out.twist.twist.linear.y = msg.twist.twist.linear.y + msg.twist.twist.angular.z * self.dx
        self.odom_pub.publish(out)

        if self.br is not None:
            t = TransformStamped()
            t.header.stamp = msg.header.stamp
            t.header.frame_id = self.parent
            t.child_frame_id = self.child
            t.transform.translation.x = x
            t.transform.translation.y = y
            t.transform.translation.z = p.z
            t.transform.rotation = q
            self.br.sendTransform(t)


def main():
    rclpy.init()
    node = GlobalPoseTf()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

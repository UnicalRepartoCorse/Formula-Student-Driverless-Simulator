import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped
from .msg import ConeEntryArray
from cv_bridge import CvBridge
import cv2
import sys
from message_filters import Subscriber, ApproximateTimeSynchronizer
import tf2_ros
import numpy as np
from rclpy.executors import MultiThreadedExecutor
from scipy.spatial.transform import Rotation as R
from visualization_msgs.msg import Marker, MarkerArray

#venv_path = "/home/lenovo/Formula-Student-Driverless-Simulator/ros_env/lib/python3.12/site-packages"
#if venv_path in sys.path:
#    sys.path.remove(venv_path)
#sys.path.insert(0, venv_path)

#from . import inject
from ultralytics import YOLO
#import ultralytics.nn.modules as modules
#import ultralytics.nn.tasks as tasks

#modules.DW = inject.DW
#tasks.DW = inject.DW

#modules.CDW = inject.CDW
#tasks.CDW = inject.CDW

color_mapping= { 4: 0, 2: 1, 0: 2, 1: 3 }


class CoordinateCone(Node):
    def __init__(self, test=True):
        super().__init__('image_stereo')

        self.fx = None
        self.fy = None
        self.cx = None
        self.cy = None
        self.baseline = 0.32 #from settings.json

        self.tf_buffer = tf2_ros.Buffer(rclpy.duration.Duration(seconds=30))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self, spin_thread=True)

        self.test = test

        model_path = "/home/lenovo/Formula-Student-Driverless-Simulator/ros2/src/nodes/nodes/custom_b_openvino_model"
        try:
            self.model = YOLO(model_path, task='detect')
            #self.model.to("cuda")
            self.get_logger().info(f'Modello caricato correttamente da {model_path}')
        except Exception as e:
            self.get_logger().error(f'Errore caricamento modello: {str(e)}')
            self.destroy_node()
            raise SystemExit("Model failed to load, shutting down node.")


        self.bridge = CvBridge()
        # 1. Define block size (must be odd, usually 5-11)
        block_size = 5
        num_channels = 3  # Set to 1 if images are grayscale

        # 2. Instantiate StereoSGBM
        self.stereo = cv2.StereoSGBM_create(
            minDisparity=1,          # Set to 0 if left/right images are strictly rectified
            numDisparities=16 * 12,   # Must be divisible by 16. Covers range of expected cone depths
            blockSize=block_size,
            
            # Smoothness penalties (crucial for smooth cone surfaces)
            P1=8 * num_channels * (block_size ** 2),
            P2=32 * num_channels * (block_size ** 2),
            
            # Left-Right consistency check (filters out invalid occluded pixels)
            disp12MaxDiff=1,
            
            # Filtering ratio for ambiguous regions
            uniquenessRatio=10,      # 5 to 15 is standard
            
            # Noise/speckle removal (cleans up textureless asphalt and background)
            speckleWindowSize=100,   # Set 50-200 to remove small invalid disparity clusters
            speckleRange=2,          # Max allowed difference within a speckle blob
            
            # SGBM mode (MODE_SGBM_3WAY is faster and produces fewer artifacts)
            mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY
        )

        sub_left = Subscriber(
            self,
            Image,
            '/fsds/left/image_rect',
            callback_group=self.default_callback_group
        )
        sub_right = Subscriber(
            self,
            Image,
            '/fsds/right/image_rect',
            callback_group=self.default_callback_group,
        )

        qos = QoSProfile(depth=10)

        self.create_subscription(CameraInfo, '/fsds/right/camera_info', self.right_info_call, qos, callback_group=self.default_callback_group)

        #self.odom_sub = self.create_subscription(
        #    Odometry,
        #    '/fsds/testing_only/odom',
        #    self.processing_callback,
        #    10
        #)

        queue_size = 10
        max_delay = 0.3

        self.time_sync = ApproximateTimeSynchronizer([sub_left, sub_right], queue_size, max_delay)
        self.time_sync.registerCallback(self.cone_coords)

        self.publisher = self.create_publisher(ConeEntryArray, 'stereo/cone_coords', qos)

        if self.test:
            self.rviz_disp = self.create_publisher(Image, 'stereo/disparity_image', 10)
            self.rviz_points = self.create_publisher(MarkerArray, 'stereo/rviz_cones', qos)
            self.rviz_img = self.create_publisher(Image, 'stereo/predicted_image', qos)

    def right_info_call(self, info):
        if self.fx is not None:
            return
        self.fx = info.k[0]
        self.fy = info.k[4]
        self.cx = info.k[2]
        self.cy = info.k[5]

    def cone_coords(self, img_left, img_right):
        #self.get_logger().info("syncro left right!")
        if self.fx is None:
            self.get_logger().warn("Camera calibration parameters not received yet. Skipping frame.", throttle_duration_sec=2.0)
            return
        try:
            cv_left_inf = self.bridge.imgmsg_to_cv2(img_left, desired_encoding='bgr8')

            cv_left = cv2.cvtColor(cv_left_inf, cv2.COLOR_BGR2GRAY)

            cv_right = cv2.cvtColor(self.bridge.imgmsg_to_cv2(img_right, desired_encoding='bgr8'), cv2.COLOR_BGR2GRAY)

            raw_disparity = self.stereo.compute(cv_left, cv_right).astype(np.float32) / 16.0
            num_nans = np.isnan(raw_disparity).sum()
            num_infs = np.isinf(raw_disparity).sum()
            num_zeros = (raw_disparity <= 0).sum()

            valid_disparity = np.maximum(raw_disparity, 0)

            # 2. Normalize to 0-255 uint8 range for display
            disp_vis = cv2.normalize(
                valid_disparity, 
                None, 
                alpha=0, 
                beta=255, 
                norm_type=cv2.NORM_MINMAX, 
                dtype=cv2.CV_8U
            )

            # 3. Apply a colormap (COLORMAP_JET: warm colors = close, cool colors = far)
            disp_color = cv2.applyColorMap(disp_vis, cv2.COLORMAP_JET)

            if self.test:


            self.get_logger().info(f"Disparity stats - NaNs: {num_nans}, Infs: {num_infs}, Zero/Invalid: {num_zeros}")
            #self.get_logger().info("disparity calculated!")'''

            
            conf = 0.3
            # Ultralytics gestisce internamente la normalizzazione e il formato
            result = self.model.predict(cv_left_inf, conf=conf, verbose=False)[0]

            #self.get_logger().info(f"prediction successful!")
            #all_detections = []
            
            dets = result.boxes.data.cpu().numpy()
            x = (dets[:, 0]+dets[:, 2])/2.
            y = dets[:, 3]+0.03
            
            x_idx = np.rint(x).astype(int)
            y_idx = np.rint(y).astype(int)

            disparities = valid_disparity[y_idx, x_idx]

            header = img_left.header

            camera_frame = header.frame_id  
            transform = self.tf_buffer.lookup_transform(
                'fsds/map', 
                camera_frame[1:], 
                header.stamp,
                rclpy.duration.Duration(seconds=0.2)
            )


            Z = (self.fx * self.baseline) / (disparities+1e-8)
            X = ((x - self.cx) * Z) / self.fx
            Y = ((y - self.cy) * Z) / self.fy
            euclidean_dist = np.sqrt(X**2 + Y**2 + Z**2)

            points_N3 = np.stack([X,Y,Z], axis=1)
            self.get_logger().info(f"{Z}")

            # 2. Extract Translation vector (3,)
            t_msg = transform.transform.translation
            translation = np.array([t_msg.x, t_msg.y, t_msg.z])
            
            # 3. Extract Rotation matrix (3, 3) from Quaternion
            r_msg = transform.transform.rotation
            quat = [r_msg.x, r_msg.y, r_msg.z, r_msg.w]
            rotation_matrix = R.from_quat(quat).as_matrix()
            
            # 4. Apply vector transformation: P_target = (P_source @ R^T) + T
            # Using matrix multiplication (@) batch transforms thousands of points instantly
            points_transformed = (points_N3 @ rotation_matrix.T) + translation
            #self.get_logger().info(points_N3)
            
            class_ids = dets[:, -1]
            cone_arr = ConeEntryArray()
            cone_arr.data = points_transformed[:, :-1].unravel().tolist() #excluding z direction
            cone_arr.rows, cone_arr.cols = points_transformed.shape
            cone_arr.header.stamp = header.stamp
            cone_arr.header.frame_id = "fsds/map"
            cone_arr.colors = list(map(color_mapping.__getitem__, class_ids)
            cone_arr.distances = euclidean_dist.tolist()

            self.publisher.publish(cone_arr)

            '''
            for i, p in enumerate(points_transformed):
                #msg = PointStamped()
                #msg.header.stamp = header.stamp
                #msg.header.frame_id = "fsds/map"

                msg = ConeEntry()
                msg.distance = euclidean_dist[i]
                msg.point.x, msg.point.y, msg.point.z = p[0], p[1], p[2]
                msg.color = np.uint8(color_mapping[class_ids[i]])

                #self.get_logger().info(f"x: {msg.point.x}, y: {msg.point.y}, z: {msg.point.z}")
                self.publisher.publish(msg)

                #if self.test and msg.point.z>0.1:
                #    self.get_logger().warning(f"valore alto per altezza cono: {msg.point.z}")
            '''

            if self.test:
                color = {
                    0: (0,0,255), #large orange
                    1: (0,165,255), #orange
                    2: (0,255,255), #yellow
                    3: (0,0,0),  #unknown
                    4: (255,0,0) #blue
                }

                ############points
                detection = MarkerArray()
                clear = Marker()
                clear.action = Marker.DELETEALL
                detection.markers.append(clear)
                for i, p in enumerate(points_transformed):
                    msg = Marker()
                    msg.ns = "cones"
                    msg.id = i
                    msg.type = Marker.SPHERE
                    msg.header.stamp = header.stamp
                    msg.header.frame_id = "fsds/map"
                    msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = p[0], p[1], p[2]
                    msg.pose.orientation.w = 1.0
                    r, g, b = color[class_ids[i]]
                    msg.color.r, msg.color.g, msg.color.b, msg.color.a = r/255., g/255., b/255., 1.0
                    detection.markers.append(msg)

                #self.get_logger().info(f"x: {msg.point.x}, y: {msg.point.y}, z: {msg.point.z}")
                self.rviz_points.publish(detection)


                ############predicted image
                display_frame = cv_left_inf
                boxes = dets[:, :4]
                
                for (x1, y1, x2, y2), class_id in zip(boxes, class_ids):
                    cv2.circle(display_frame, center=(round((x1+x2)/2.), round((y1+y2)/2.)), radius=1, color=color[class_id], thickness=-1)
                    cv2.rectangle(display_frame, (round(x1), round(y1)), (round(x2), round(y2)), color[class_id], 1)

                msg = self.bridge.cv2_to_imgmsg(display_frame, encoding="bgr8")
                msg.header = img_left.header                
                self.rviz_img.publish(msg)

                ###########disparity
                img_msg = self.bridge.cv2_to_imgmsg(disp_color, encoding="bgr8")
                img_msg.header = img_left.header  # Preserve timestamp and frame_id
                self.rviz_disp.publish(img_msg)


        except Exception as e:
            self.get_logger().error(f'Errore callback: {str(e)}')



def main(args=None):
    rclpy.init(args=args)
    image_listener = CoordinateCone()

    executor = MultiThreadedExecutor()
    executor.add_node(image_listener)
    try:
        executor.spin()
    except Exception as e:
        image_listener.get_logger().error(f'Errore nodo: {str(e)}')

    finally:
        image_listener.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

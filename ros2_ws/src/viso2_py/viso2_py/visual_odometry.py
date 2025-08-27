import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from nav_msgs.msg import Odometry
from cv_bridge import CvBridge
import cv2
import numpy as np

class VisualOdometryNode(Node):
    def __init__(self):
        super().__init__('visual_odometry')
        # Suscripción a la cámara RGB del TurtleBot3
        self.subscription = self.create_subscription(
            Image, '/camera/rgb/image_raw', self.image_callback, 10)
        self.odom_pub = self.create_publisher(Odometry, '/viso2/odom', 10)

        self.bridge = CvBridge()
        self.prev_gray = None
        self.prev_pts = None
        self.feature_params = dict(maxCorners=100, qualityLevel=0.3, minDistance=7, blockSize=7)
        self.lk_params = dict(winSize=(15, 15), maxLevel=2,
                              criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 10, 0.03))
        self.cur_pose = np.zeros((3, 1))

    def image_callback(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        if self.prev_gray is None:
            self.prev_pts = cv2.goodFeaturesToTrack(gray, mask=None, **self.feature_params)
            self.prev_gray = gray
            return

        next_pts, status, _ = cv2.calcOpticalFlowPyrLK(self.prev_gray, gray, self.prev_pts, None, **self.lk_params)
        good_new = next_pts[status == 1]
        good_old = self.prev_pts[status == 1]

        E, mask = cv2.findEssentialMat(good_new, good_old, focal=554.25469, pp=(320.5, 240.5), method=cv2.RANSAC, prob=0.999, threshold=1.0)
        if E is not None:
            _, R, t, mask = cv2.recoverPose(E, good_new, good_old, focal=554.25469, pp=(320.5, 240.5))
            self.cur_pose += t

            odom = Odometry()
            odom.header.stamp = self.get_clock().now().to_msg()
            odom.header.frame_id = "odom"
            odom.pose.pose.position.x = float(self.cur_pose[0])
            odom.pose.pose.position.y = float(self.cur_pose[1])
            odom.pose.pose.position.z = float(self.cur_pose[2])
            self.odom_pub.publish(odom)

        # Preparar para el siguiente frame
        self.prev_gray = gray
        self.prev_pts = cv2.goodFeaturesToTrack(gray, mask=None, **self.feature_params)


def main(args=None):
    rclpy.init(args=args)
    node = VisualOdometryNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()


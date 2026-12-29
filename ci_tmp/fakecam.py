"""Shows a still picture as the camera, where the machine cannot make a video device."""
import sys, cv2, numpy as np, rclpy
from rclpy.qos import qos_profile_sensor_data as Q
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
rclpy.init(); n = rclpy.create_node('wrist_camera'); im = cv2.resize(cv2.imread(sys.argv[1]), (640, 480)); k = [0]
c = n.create_publisher(CompressedImage, '/camera/image_raw/compressed', Q); i = n.create_publisher(CameraInfo, '/camera/camera_info', Q); r = n.create_publisher(Image, '/camera/image_raw', Q)
def tick():
    k[0] += 1; t = n.get_clock().now().to_msg(); f = np.roll(im, k[0] % 5, 1); m = CompressedImage(format='jpeg', data=cv2.imencode('.jpg', f)[1].tobytes()); m.header.stamp = t; m.header.frame_id = 'camera_optical_frame'; c.publish(m)
    o = Image(height=480, width=640, encoding='rgb8', step=1920, data=f[:, :, ::-1].tobytes()); o.header = m.header; r.publish(o)
    q = CameraInfo(height=480, width=640, distortion_model='plumb_bob', d=[0.] * 5, k=[764.2, 0., 319.5, 0., 764.2, 239.5, 0., 0., 1.]); q.header = m.header; i.publish(q)
print("Timer triggering", flush=True); n.create_timer(1 / 30, tick); rclpy.spin(n)

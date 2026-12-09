import rclpy
from rclpy.node import Node
import time
from time import sleep
import numpy as np
from rclpy.executors import SingleThreadedExecutor

from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from rosbot_msgs.msg import BlockDetection
from rosbot_msgs.action import ArmAction
from geometry_msgs.msg import Point


##  Joint Links ##

class BlockPubSub(Node):
    def __init__(self):
        super().__init__('block_pubsub')
        self.get_logger().info('block pubsub running')
        self.detection_sub = self.create_subscription(
            BlockDetection,
            '/block_detector/block_detections',
            self.detection_callback,
            10
        )
        self.block_pub = self.create_publisher(
            Point,
            '/block_position',
            10
        )
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.target_frame = 'base_link'
        self.base_frame = 'depth_cam_color_optical_frame'

        self.timer = self.create_timer(1.0, self.on_timer)

        self.block_pos = np.array([
            [0.0],
            [0.0],
            [0.0],
            [1.0]
        ])
    
    def on_timer(self):
        from_frame_rel = self.base_frame
        to_frame_rel = self.target_frame
        try:
            t = self.tf_buffer.lookup_transform(
                to_frame_rel,
                from_frame_rel,
                rclpy.time.Time()
            )
        except TransformException as ex:
            self.get_logger().info(
                f'Could not transform {to_frame_rel} to {from_frame_rel}: {ex}'
            )
            return
        self.translation = t.transform.translation
        self.rotation = t.transform.rotation
        self.transformCamToBase = self.quat_to_T(self.rotation, self.translation)
        self.block_pos_base = self.transformCamToBase @ self.block_pos
        msg = Point()
        msg.x = float(self.block_pos_base[0]) -0.04
        msg.y = float(self.block_pos_base[1]) + 0.057
        msg.z = float(self.block_pos_base[2]) * 0 + 0.02
        self.block_pub.publish(msg)
    
    def quat_to_T(self, q, t):
        """Convert a quaternion (x, y, z, w) and translation (x, y, z) to a 4x4 transformation matrix."""
        n = np.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
        qx, qy, qz, qw = q.x/n, q.y/n, q.z/n, q.w/n
        return np.array([
            [1 - 2*(qy*qy + qz*qz), 2*(qx*qy - qz*qw),     2*(qx*qz + qy*qw), t.x],
            [2*(qx*qy + qz*qw),     1 - 2*(qx*qx + qz*qz), 2*(qy*qz - qx*qw), t.y],
            [2*(qx*qz - qy*qw),     2*(qy*qz + qx*qw),     1 - 2*(qx*qx + qy*qy), t.z],
            [0, 0, 0, 1]
        ])
        
    def detection_callback(self, msg):
        self.block_pos = np.array([
            [msg.position.x],
            [msg.position.y],
            [msg.position.z],
            [1.0]
        ])
        
    # TODO: Write inverse kinematics node
    

def main():
    rclpy.init()
    Block_node = BlockPubSub()
    rclpy.spin(Block_node)
    ik_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

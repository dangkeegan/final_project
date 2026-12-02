
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus

from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from rosbot_msgs.msg import BlockDetection, InverseMessage
from rosbot_msgs.action import ArmAction


class FinalSequencer(Node):

    def __init__(self):
        super().__init__('final_sequencer')

        self.target_frame = self.declare_parameter(
            'target_frame',
            'depth_cam_color_optical_frame'
        ).value

        # Coordinate correction from BlockPubSub
        self.x_offset = self.declare_parameter(
            'x_offset', -0.10
        ).value

        # Legal pickup position limits
        self.min_x = 0.20
        self.min_radius = 0.20
        self.max_radius = 0.35

        # Z interpolation limits
        self.min_z = 0.03
        self.max_z = 0.05

        # Initial and reset position
        self.home_xyz = [0.15, 0.0, 0.25]
        self.home_roll = 0.0
        self.home_pitch = -50.0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.latest_detection = None
        self.detection_event = threading.Event()
        self.detection_lock = threading.Lock()

        self.detection_sub = self.create_subscription(
            BlockDetection,
            '/block_detector/block_detections',
            self.detection_callback,
            10
        )

        # Publisher used ONLY for initial/reset position
        self.inverse_pub = self.create_publisher(
            InverseMessage,
            'inverse_kinematics_topic',
            10
        )

        # Action client used for block pickup
        self.arm_action_client = ActionClient(
            self,
            ArmAction,
            'arm_action_topic'
        )

        self.get_logger().info('Final Sequencer Running')

    def detection_callback(self, msg):
        with self.detection_lock:
            self.latest_detection = msg
            self.detection_event.set()

    def wait_for_detection(self, timeout_sec=5.0):
        """Wait for the next detection message or return None."""

        with self.detection_lock:
            self.detection_event.clear()
            self.latest_detection = None

        if not self.detection_event.wait(timeout=timeout_sec):
            self.get_logger().warning(
                'Timed out waiting for block detection'
            )
            return None

        with self.detection_lock:
            msg = self.latest_detection

        return msg

    def wait_for_blue_detection(self, timeout_sec=10.0):
        """Ignore other colors until a blue block is detected."""

        deadline = time.monotonic() + timeout_sec

        while rclpy.ok() and time.monotonic() < deadline:

            remaining = deadline - time.monotonic()
            detection = self.wait_for_detection(remaining)

            if detection is None:
                return None

            if str(detection.color).strip().lower() == 'blue':

                self.get_logger().info(
                    f'Detected blue block: '
                    f'x={detection.position.x:.3f}, '
                    f'y={detection.position.y:.3f}, '
                    f'z={detection.position.z:.3f}'
                )

                return detection

        return None

    def get_camera_transform(self, base_frame='base_footprint'):
        """Get the camera transform once, when needed."""

        try:
            t = self.tf_buffer.lookup_transform(
                base_frame,
                self.target_frame,
                rclpy.time.Time()
            )

        except TransformException as ex:
            self.get_logger().warning(
                f'Could not get camera transform: {ex}'
            )
            return None

        T = quat_to_T(
            t.transform.rotation,
            t.transform.translation
        )

        return T

    def detection_to_arm_coordinates(self, detection):
        """Convert camera coordinates into base_link coordinates."""

        T = self.get_camera_transform(base_frame='base_link')

        if T is None:
            return None

        # Homogeneous camera coordinates
        camera_point = np.array([
            detection.position.x,
            detection.position.y,
            detection.position.z,
            1.0
        ])

        # Transform camera coordinates into base_link
        arm_point = T @ camera_point
        xyz = arm_point[:3].copy()

        self.get_logger().info(
            f'Raw block coordinates: '
            f'x={xyz[0]:.3f}, '
            f'y={xyz[1]:.3f}, '
            f'z={xyz[2]:.3f}'
        )

        # Apply correction from working BlockPubSub node
        xyz[0] += self.x_offset

        self.get_logger().info(
            f'Corrected block coordinates: '
            f'x={xyz[0]:.3f}, '
            f'y={xyz[1]:.3f}, '
            f'z={xyz[2]:.3f}'
        )

        return xyz

    def prepare_pickup_position(self, xyz):
        """Check position limits and interpolate z."""

        if xyz is None or not np.all(np.isfinite(xyz)):
            self.get_logger().warning('Invalid block coordinates')
            return None

        xyz = np.array(xyz, dtype=float).copy()

        x = xyz[0]
        y = xyz[1]

        radius = np.hypot(x, y)

        # Rule 1: Reject positions with x < 20 cm
        if x < self.min_x:

            self.get_logger().warning(
                f'Illegal position: x={x:.3f} m < '
                f'{self.min_x:.3f} m'
            )

            return None

        # Rule 2: Reject positions with radius > 35 cm
        if radius > self.max_radius:

            self.get_logger().warning(
                f'Illegal position: radius={radius:.3f} m > '
                f'{self.max_radius:.3f} m'
            )

            return None

        # Calculate interpolation factor
        alpha = (
            (radius - self.min_radius)
            / (self.max_radius - self.min_radius)
        )

        alpha = np.clip(alpha, 0.0, 1.0)

        # Rule 3: Interpolate z between 0.03 and 0.05 m
        xyz[2] = (
            self.min_z
            + alpha * (self.max_z - self.min_z)
        )

        self.get_logger().info(
            f'Valid pickup position: '
            f'x={xyz[0]:.3f}, '
            f'y={xyz[1]:.3f}, '
            f'z={xyz[2]:.3f}, '
            f'radius={radius:.3f}'
        )

        return xyz

    # Original move_arm function retained for initial/reset pose
    def move_arm(self, xyz, roll=0.0, pitch=-50.0, wait_sec=3.0):
        """Publish an inverse kinematics position command."""

        msg = InverseMessage()

        msg.x = float(xyz[0])
        msg.y = float(xyz[1])
        msg.z = float(xyz[2])
        msg.roll = float(roll)
        msg.pitch = float(pitch)

        # Wait for inverse kinematics subscriber
        timeout = time.monotonic() + 3.0

        while self.inverse_pub.get_subscription_count() < 1:

            if not rclpy.ok():
                return False

            if time.monotonic() >= timeout:

                self.get_logger().warning(
                    'No inverse kinematics subscriber found'
                )

                return False

            time.sleep(0.05)

        self.inverse_pub.publish(msg)

        self.get_logger().info(
            f'Commanding arm to: xyz={xyz}, '
            f'roll={roll}, pitch={pitch}'
        )

        # Allow time for the arm to move
        time.sleep(wait_sec)

        return rclpy.ok()

    def reset_arm(self):
        """Return the arm to its home position."""

        self.get_logger().info(
            'Moving arm to initial/reset position'
        )

        return self.move_arm(
            xyz=self.home_xyz,
            roll=self.home_roll,
            pitch=self.home_pitch,
            wait_sec=3.0
        )

    def wait_for_future(self, future, timeout_sec):
        """Wait for a future while the executor spins separately."""

        deadline = time.monotonic() + timeout_sec

        while rclpy.ok():

            if future.done():
                return future.result()

            if time.monotonic() >= deadline:
                raise TimeoutError(
                    'Timed out waiting for action response'
                )

            time.sleep(0.05)

        raise RuntimeError('ROS2 has shut down')

    def move_arm_action(self, xyz, pick=True, timeout_sec=60.0):
        """
        Send an arm action goal and wait for the result.

        Returns:
            None: Illegal pickup position
            False: Action failed
            True: Action succeeded
        """

        # Check position limits and calculate z for pickup
        if pick:
            xyz = self.prepare_pickup_position(xyz)

            if xyz is None:
                return None

        elif xyz is None or not np.all(np.isfinite(xyz)):
            self.get_logger().error('Invalid placement coordinates')
            return False

        # Construct the same goal used by NavManager
        goal_msg = ArmAction.Goal()

        goal_msg.x = float(xyz[0])
        goal_msg.y = float(xyz[1])
        goal_msg.z = float(xyz[2])
        goal_msg.pick = bool(pick)

        self.get_logger().info('Waiting for arm action server')

        if not self.arm_action_client.wait_for_server(
            timeout_sec=5.0
        ):

            self.get_logger().error(
                'Arm action server not available'
            )

            return False

        self.get_logger().info(
            f'Sending goal: '
            f'x={goal_msg.x:.3f}, '
            f'y={goal_msg.y:.3f}, '
            f'z={goal_msg.z:.3f}, '
            f'pick={goal_msg.pick}'
        )

        # Send action goal
        try:

            goal_future = self.arm_action_client.send_goal_async(
                goal_msg,
                feedback_callback=self.feedback_callback
            )

            goal_handle = self.wait_for_future(
                goal_future,
                timeout_sec=5.0
            )

        except Exception as ex:

            self.get_logger().error(
                f'Goal response failed: {ex}'
            )

            return False

        # Check whether the server accepted the goal
        if not goal_handle.accepted:

            self.get_logger().error(
                'Arm action goal rejected by server'
            )

            return False

        self.get_logger().info('Arm action goal accepted')

        # Wait for action completion
        result_future = goal_handle.get_result_async()

        try:

            response = self.wait_for_future(
                result_future,
                timeout_sec=timeout_sec
            )

        except TimeoutError:

            self.get_logger().error(
                'Arm action timed out. Requesting cancellation.'
            )

            try:

                cancel_response = self.wait_for_future(
                    goal_handle.cancel_goal_async(),
                    timeout_sec=3.0
                )

                if cancel_response.goals_canceling:

                    self.get_logger().warning(
                        'Cancellation accepted. '
                        'Motion may not have stopped yet.'
                    )

                else:

                    self.get_logger().warning(
                        'Cancellation rejected by server'
                    )

            except Exception as ex:

                self.get_logger().warning(
                    f'Could not confirm cancellation: {ex}'
                )

            return False

        except Exception as ex:

            self.get_logger().error(
                f'Arm action failed: {ex}'
            )

            return False

        # Print results regardless of success or failure
        self.get_logger().info(
            f'Action status: {response.status}'
        )

        self.get_logger().info(
            f'Action result: {response.result}'
        )

        if response.status == GoalStatus.STATUS_SUCCEEDED:

            if not getattr(response.result, 'success', True):

                self.get_logger().error(
                    'Arm reported unsuccessful operation'
                )

                return False

            self.get_logger().info('Arm action succeeded')

            return True

        elif response.status == GoalStatus.STATUS_ABORTED:

            self.get_logger().error(
                'Arm action aborted by server'
            )

            self.get_logger().error(
                f'Aborted goal: '
                f'x={goal_msg.x:.3f}, '
                f'y={goal_msg.y:.3f}, '
                f'z={goal_msg.z:.3f}'
            )

        elif response.status == GoalStatus.STATUS_CANCELED:

            self.get_logger().warning('Arm action canceled')

        else:

            self.get_logger().error(
                f'Unexpected action status: {response.status}'
            )

        return False

    def feedback_callback(self, msg):

        self.get_logger().info(
            f'Arm feedback: {msg.feedback}'
        )


def quat_to_T(q, t):
    """Convert quaternion and translation to a 4x4 transform."""

    n = np.sqrt(q.x**2 + q.y**2 + q.z**2 + q.w**2)

    if n == 0:
        raise ValueError('Invalid zero-length quaternion')

    qx, qy, qz, qw = q.x/n, q.y/n, q.z/n, q.w/n

    return np.array([
        [1 - 2*(qy*qy + qz*qz), 2*(qx*qy - qz*qw),
         2*(qx*qz + qy*qw), t.x],

        [2*(qx*qy + qz*qw), 1 - 2*(qx*qx + qz*qz),
         2*(qy*qz - qx*qw), t.y],

        [2*(qx*qz - qy*qw), 2*(qy*qz + qx*qw),
         1 - 2*(qx*qx + qy*qy), t.z],

        [0, 0, 0, 1]
    ])


def main():

    rclpy.init()
    node = FinalSequencer()

    executor = SingleThreadedExecutor()
    executor.add_node(node)

    spin_thread = threading.Thread(
        target=executor.spin,
        daemon=True
    )

    spin_thread.start()

    try:

        time.sleep(2)

        # Action 1: Move to initial position
        print('Action 1: Moving to initial position')

        if not node.reset_arm():
            return

        while rclpy.ok():

            # Action 2: Detect a blue block
            print('Action 2: Waiting for blue block')

            detection = node.wait_for_blue_detection(
                timeout_sec=10.0
            )

            if detection is None:
                continue

            # Action 3: Convert block coordinates
            print('Action 3: Converting block coordinates')

            block_xyz = node.detection_to_arm_coordinates(
                detection
            )

            if block_xyz is None:
                time.sleep(0.5)
                continue

            # Action 4: Validate and attempt pickup
            print('Action 4: Attempting block pickup')

            result = node.move_arm_action(
                xyz=block_xyz,
                pick=True
            )

            # Illegal position: Ignore and continue detecting
            if result is None:

                print('Illegal block position. Searching again.')

                time.sleep(0.5)
                continue

            # Action failure: Stop to avoid conflicting commands
            if result is False:

                print('Block pickup failed')
                return

            print('Block pickup completed successfully')

            # Action 5: Return to reset position
            print('Action 5: Resetting arm position')

            if not node.reset_arm():
                return

            print('Final sequencer finished')

            # Stop after one successful pickup
            break

    except KeyboardInterrupt:
        pass

    finally:

        executor.shutdown()
        spin_thread.join(timeout=1.0)
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

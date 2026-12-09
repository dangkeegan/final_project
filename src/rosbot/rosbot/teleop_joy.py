

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy
from rclpy.action import ActionClient
from rosbot_msgs.action import ArmAction
from geometry_msgs.msg import Point

class teleopJoy(Node):
    def __init__(self):
        super().__init__('joystick_node')
        self.pub = self.create_publisher(Twist,'cmd_vel',10)
        self.sub = self.create_subscription(Joy,'ros_robot_controller/joy',self.update,10)
        self.arm_action_client = ActionClient(self, ArmAction, 'arm_action_topic')
        self.block_sub = self.create_subscription(
            Point,
            '/block_position',
            self.block_callback,
            10
        )
        self.prev_pick = False
        self.prev_place = False
        self.declare_parameter('block_position', [0.2, 0.0, 0.02])
        self.declare_parameter('block_place_position', [0.2, 0.0, 0.02])

        self.block_pos = self.get_parameter('block_position').value
        self.block_place_pos = self.get_parameter('block_place_position').value
        self.BUSY = False

    def block_callback(self, msg):
        self.block_pos[0] = msg.x
        self.block_pos[1] = msg.y
        self.block_pos[2] = msg.z
        
    def update(self, joystick):
        twist = Twist()
        twist.linear.x = joystick.axes[1] * 0.5
        twist.angular.z = joystick.axes[0] * 1.0
        button_pick = joystick.buttons[0]
        button_place = joystick.buttons[1]
        
        
        if self.BUSY == False:
            self.get_logger().info(f'Hi')
            if button_pick and button_pick != self.prev_pick:
                self.get_logger().info('Pick')
                
                self.send_arm_goal(True)
            if button_place and button_place != self.prev_place:

                self.send_arm_goal(False)
        self.prev_pick = button_pick
        self.prev_place = button_place


        self.pub.publish(twist)
    
    def send_arm_goal(self, pick):

        goal_msg = ArmAction.Goal()
        if pick:
            goal_msg.x = self.block_pos[0]
            goal_msg.y = self.block_pos[1]
            goal_msg.z = self.block_pos[2] 
        else:
            goal_msg.x = self.block_place_pos[0]
            goal_msg.y = self.block_place_pos[1]
            goal_msg.z = self.block_place_pos[2]
        
        self.get_logger().info(
            f'Sending goal: x={goal_msg.x:.3f}, y={goal_msg.y:.3f}, z={goal_msg.z:.3f}'
        )
        goal_msg.pick = pick
        self.get_logger().info('Waiting for Server')
        self.arm_action_client.wait_for_server()
        future = self.arm_action_client.send_goal_async(goal_msg, feedback_callback=self.feedback_callback)
        self.BUSY = True
        future.add_done_callback(self.goal_response_callback)

        self.get_logger().info(f'Sent Pick {goal_msg.pick} request')
        
        return future
        
    def feedback_callback(self, msg):
        return None

    def result_callback(self,result):
        self.BUSY = False
        return

    
    def goal_response_callback(self, future):
        goal_handle = future.result() # Accepted or rejected?
        # If rejected, the whole thing fails
        if not goal_handle.accepted:
            self.get_logger().error('Goal rejected by server, stopping')
            self.done_future.set_result(False)
            return

        # Set up future to wait for the results
        result_future = goal_handle.get_result_async()
        # What do we do when we get the results? result_callback 
        result_future.add_done_callback(self.result_callback)

def main():
    print('Hi from Joystick bot')
    rclpy.init()
    teleop_Joy = teleopJoy()
    rclpy.spin(teleop_Joy)
    rclpy.shutdown()
    


if __name__ == '__main__':
    main()

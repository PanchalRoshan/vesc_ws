#!/usr/bin/env python3
# Copyright 2026 Muhammad Muhammad Idris (SabbyRobby Project)

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64
from typing import Final, Tuple

TOPIC_CMD_VEL: Final = "/cmd_vel"
TOPIC_VESC_LEFT: Final = "/commands/motor/duty_cycle/left"
TOPIC_VESC_RIGHT: Final = "/commands/motor/duty_cycle/right"

def diamond_steer(x: float, y: float) -> Tuple[float, float]:
    """Implements diamond steering mixing logic to balance vectors smoothly."""
    r = math.hypot(x, y)
    t = math.atan2(y, x)
    t += math.pi / 4

    left = r * math.cos(t) * math.sqrt(2)
    right = r * math.sin(t) * math.sqrt(2)

    # Clamp safely to driver norms [-1.0, 1.0]
    left = max(-1.0, min(left, 1.0))
    right = max(-1.0, min(right, 1.0))

    return float(left), float(right)

class CmdVelMapper(Node):
    def __init__(self):
        super().__init__("cmd_vel_to_dutycycle")
        self.subs_cmdv = self.create_subscription(Twist, TOPIC_CMD_VEL, self.remap_cmd_vel, 10)
        self.pub_vesc_l = self.create_publisher(Float64, TOPIC_VESC_LEFT, 10)
        self.pub_vesc_r = self.create_publisher(Float64, TOPIC_VESC_RIGHT, 10)
        self.get_logger().info("SabbyRobby Dual-USB Dynamic Isolation Mapper Active.")

    def remap_cmd_vel(self, msg: Twist):
        # Calculate target duty cycles via diamond logic
        left_duty, right_duty = diamond_steer(msg.linear.x, msg.angular.z)

        # No inversion: on this robot both motors drive forward with a positive duty
        # (direction test 2026-11-14), so the right motor is NOT flipped.

        l_msg = Float64()
        l_msg.data = left_duty
        self.pub_vesc_l.publish(l_msg)

        r_msg = Float64()
        r_msg.data = right_duty
        self.pub_vesc_r.publish(r_msg)

def main(args=None):
    rclpy.init(args=args)
    node = CmdVelMapper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()


# # Copyright 2026 Muhammad Muhammad Idris (SabbyRobby Project)
# # Clean 2WD Differential Drive Twist-to-Duty-Cycle Mapper

# import math
# from typing import Final, Tuple
# import rclpy
# from rclpy.node import Node
# from geometry_msgs.msg import Twist
# from std_msgs.msg import Float64

# # Clean Global Topic String Declarations
# TOPIC_CMD_VEL: Final = "/cmd_vel"
# TOPIC_VESC_LEFT: Final = "/commands/motor/duty_cycle/left"
# TOPIC_VESC_RIGHT: Final = "/commands/motor/duty_cycle/right"

# # Kinematic Conversion Coefficients
# # A scaling factor to map target linear/angular velocities to a VESC duty cycle percentage [-1.0 to 1.0]
# SCALE_LINEAR: Final = 0.5   
# SCALE_ANGULAR: Final = 0.3  

# class BasicRemapper(Node):
#     def __init__(self):
#         super().__init__("cmd_vel_to_dutycycle")
        
#         # Subscribes to the joystick twist topic
#         self.subs_cmdv = self.create_subscription(
#             Twist, TOPIC_CMD_VEL, self.remap_cmd_vel, 10
#         )
        
#         # FIXED: Swapped data primitive type to Float64 to match your VESC driver configuration layout
#         self.pub_vesc_l = self.create_publisher(Float64, TOPIC_VESC_LEFT, 10)
#         self.pub_vesc_r = self.create_publisher(Float64, TOPIC_VESC_RIGHT, 10)

#     def remap_cmd_vel(self, msg: Twist):
#         linear_vel = msg.linear.x
#         angular_vel = msg.angular.z

#         # Standard Differential Drive Kinematics split
#         left_motor_vel = (linear_vel * SCALE_LINEAR) - (angular_vel * SCALE_ANGULAR)
#         right_motor_vel = (linear_vel * SCALE_LINEAR) + (angular_vel * SCALE_ANGULAR)

#         # Ensure the final calculations never saturate past VESC safe operational boundaries [-1.0, 1.0]
#         left_duty = max(-1.0, min(left_motor_vel, 1.0))
#         right_duty = max(-1.0, min(right_motor_vel, 1.0))

#         # Build and dispatch the Left channel command profile
#         msg_left = Float64()
#         msg_left.data = float(left_duty)
        
#         # Build and dispatch the Right channel command profile
#         msg_right = Float64()
#         msg_right.data = float(right_duty)

#         # Publish down the isolated 2WD pipe channels
#         self.pub_vesc_l.publish(msg_left)
#         self.pub_vesc_r.publish(msg_right)


# def main(args=None):
#     rclpy.init(args=args)
#     remapper = BasicRemapper()
#     rclpy.spin(remapper)
#     remapper.destroy_node()
#     rclpy.shutdown()


# if __name__ == "__main__":
#     main()
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64

class DiffDriveBridge(Node):
    def __init__(self):
        super().__init__('diff_drive_bridge')
        
        # --- ROBOT PARAMETERS (Update these!) ---
        self.wheel_separation = 0.534  # Distance between wheels in meters (L)
        self.wheel_radius = 0.15      # Radius of your wheel in meters (R)
        self.gear_ratio = 10.0         # 1.0 if direct drive
        self.pole_pairs = 1           # Number of motor pole pairs
        
        # Subscriber to Joy/Teleop commands
        self.subscription = self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        
        # Publishers to VESC drivers
        self.left_pub = self.create_publisher(Float64, '/left/commands/motor/speed', 10)
        self.right_pub = self.create_publisher(Float64, '/right/commands/motor/speed', 10)

    def cmd_vel_callback(self, msg):
        v = msg.linear.x    # Forward velocity (m/s)
        w = msg.angular.z   # Rotation velocity (rad/s)

        # ADD THIS: A multiplier to make steering more aggressive
        steering_gain = 2.5

        # 1. Calculate Wheel Velocities (m/s)
        v_left = v - (w * steering_gain * self.wheel_separation / 2.0)
        v_right = v + (w * steering_gain * self.wheel_separation / 2.0)

        # 2. Convert Linear Velocity to ERPM
        # Formula: ERPM = (v / (2 * pi * R)) * 60 * pole_pairs
        def mps_to_erpm(mps):
            # 1. Linear velocity to Wheel RPM
            wheel_rpm = (mps / (2 * 3.14159 * self.wheel_radius)) * 60.0

            # 2. Wheel RPM to Motor RPM (Account for Gearbox)
            motor_rpm = wheel_rpm * self.gear_ratio
            
            # 3. Motor RPM to ERPM (What the VESC understands)
            erpm = motor_rpm * self.pole_pairs
            return erpm

        # 3. Publish to VESCs
        left_msg = Float64()
        left_msg.data = mps_to_erpm(v_left)
        
        right_msg = Float64()
        right_msg.data = mps_to_erpm(v_right)

        self.left_pub.publish(left_msg)
        self.right_pub.publish(right_msg)
        

def main(args=None):
    rclpy.init(args=args)
    node = DiffDriveBridge()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
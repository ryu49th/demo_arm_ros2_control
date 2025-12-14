import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import serial
import math

# --- CONFIGURATION ---
SERIAL_PORT = '/dev/ttyACM0'
BAUD_RATE = 115200

# Hardware Offsets (Order: J1, J2, J3, J4, J5, J6, Gripper)
THETA_OFFSET_ANGLE = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -14.0]

class JointStateBridgeNode(Node):
    def __init__(self):
        super().__init__('joint_state_bridge_node')

        # 1. Serial Setup
        self.ser = None
        try:
            self.ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1)
            self.get_logger().info(f'Serial Connected: {SERIAL_PORT}')
        except Exception as e:
            self.get_logger().error(f'Serial Error: {e}')

        # 2. Subscribe to the COMMAND topic (Which you found is JointState)
        # Note: I used the plural 'joint_commands' based on your console output
        self.subscription = self.create_subscription(
            JointState,
            '/MyArmControl/joint_commands', 
            self.command_callback,
            10
        )

        # 3. Publish to the standard STATE topic (for RViz)
        self.publisher_ = self.create_publisher(
            JointState,
            '/MyArmControl/joint_states',
            10
        )
        
        self.get_logger().info('Node Started: JointState Input -> Serial + /joint_states')

    def command_callback(self, msg: JointState):
        """
        Input: sensor_msgs/msg/JointState
        Action 1: Forward to /joint_states
        Action 2: Send angles to Serial
        """

        # --- ACTION 1: Forward to RViz ---
        # We assume the input message is correct, but we update the timestamp
        # so RViz/RobotStatePublisher accepts it as "current"
        msg.header.stamp = self.get_clock().now().to_msg()
        self.publisher_.publish(msg)

        # --- ACTION 2: Send to Serial ---
        if self.ser and self.ser.is_open:
            values_str = []
            
            # The message contains positions in Radians. 
            # We assume the order in msg.position matches your hardware order (J1...J6, Grip)
            for i, rad_val in enumerate(msg.position):
                
                # Check if we have an offset for this joint
                offset = 0.0
                if i < len(THETA_OFFSET_ANGLE):
                    offset = THETA_OFFSET_ANGLE[i]

                # Convert Radians -> Degrees - Offset
                degree_val = math.degrees(rad_val) - offset
                values_str.append(f"{degree_val:.4f}")

            # Create string: "v1,v2,v3,v4,v5,v6,grip\n"
            output_string = ",".join(values_str) + "\n"

            try:
                self.ser.write(output_string.encode("UTF-8"))
            except Exception as e:
                self.get_logger().error(f'Serial Write Failed: {e}')

def main(args=None):
    rclpy.init(args=args)
    node = JointStateBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
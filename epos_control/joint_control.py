import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, Bool
from epos_lib.epos_controller import EPOSController
import signal
import sys
import threading


def my_map(value: float, in_min: float, in_max,out_min: float, out_max: float) -> float:

    targetPos: float = (value - in_min) * (out_max - out_min) / (in_max - in_min) + out_min
    return targetPos

class JointControlNode(Node):
    def __init__(self):
        super().__init__('joint_control_node')

        self.declare_parameter('node_id', 1)
        self.declare_parameter('eds_file', 'path_to_eds_file.eds')
        self.declare_parameter('control_mode', 'position')  # 'position', 'velocity', or 'torque'
        self.declare_parameter('topic_name', '/arm_teleop/joint1')

        node_id = self.get_parameter('node_id').get_parameter_value().integer_value
        eds_file = self.get_parameter('eds_file').get_parameter_value().string_value
        control_mode = self.get_parameter('control_mode').get_parameter_value().string_value
        topic_name = self.get_parameter('topic_name').get_parameter_value().string_value

        self.angle_joint1 = 0.0

        self.epos = EPOSController(node_id, eds_file)
        self.epos.set_state('OPERATIONAL')

        if control_mode == 'position':
            self.epos.set_position_mode()
        elif control_mode == 'velocity':
            self.epos.set_velocity_mode()
        elif control_mode == 'torque':
            self.epos.set_torque_mode()
        else:
            self.get_logger().error(f"Invalid control mode: {control_mode}")
            sys.exit(1)

        self.create_subscription(Float64, topic_name, self.callback_joint1,10)
        self.create_subscription(Bool, '/do_homing', self.callback_homing, 10)

        signal.signal(signal.SIGINT, self.signal_handler)

    def callback_joint1(self, msg):
        self.angle_joint1 = msg.data
        self.joint1_control()

    def callback_homing(self, msg: Bool):
        if msg.data:
            self.get_logger().info("🔄 Iniciando homing en hilo aparte...")
            thread = threading.Thread(target=self.run_homing)
            thread.start()

    def run_homing(self):
        ok = self.epos.do_homing(homing_speed=500, home_offset=0, homing_method=17, move_distance=2000)
        if ok:
            self.get_logger().info("Homing completado")
        else:
            self.get_logger().warn("Error en homing")

    def joint1_control(self):

        target_pos = my_map(self.angle_joint1, -180.0, 180.0, -1036800.0, 1036800.0)

        if self.epos.mode == 'position':
            self.epos.set_position_mode()
            self.epos.set_position(target_pos)



    def signal_handler(self, sig, frame):
        self.get_logger().info('Shutting down...')
        self.epos.disconnect()
        if rclpy.ok(): 
            rclpy.shutdown()
        sys.exit(0)


def main(args=None):
    rclpy.init(args=args)
    node = JointControlNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
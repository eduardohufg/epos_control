"""
ROS2 Node: EPOS4 Dual Joint Controller (Joint 2 & Joint 3)
Profile Position Mode with trapezoidal profiles.
Shared CAN bus. Synchronized velocities from coordinator.
Publishes joint feedback in DEGREES for the cartesian interpolator.
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64, Bool
from epos_lib.epos_controller import EPOSController
import canopen
import signal
import sys
import time
import threading


def my_map(value: float, in_min: float, in_max: float,
           out_min: float, out_max: float) -> float:
    return (value - in_min) * (out_max - out_min) / (in_max - in_min) + out_min


class DualEPOSNode(Node):
    def __init__(self):
        super().__init__('dual_epos_node')

        # ---------------------------------------------------------------
        # Parameters
        # ---------------------------------------------------------------
        self.declare_parameter('can_channel', 'can0')

        self.declare_parameter('eds_file_j2', '/path/to/epos4.eds')
        self.declare_parameter('j2_node_id', 4)
        self.declare_parameter('j2_angle_min', 0.0)
        self.declare_parameter('j2_angle_max', 150.0)
        self.declare_parameter('j2_counts_min', 0.0)
        self.declare_parameter('j2_counts_max', 864000.0)
        self.declare_parameter('j2_profile_velocity', 500)
        self.declare_parameter('j2_profile_acceleration', 1000)
        self.declare_parameter('j2_profile_deceleration', 1000)
        self.declare_parameter('j2_initial_angle', 0.0)
        self.declare_parameter('j2_topic', '/arm_teleop/joint2')

        self.declare_parameter('eds_file_j3', '/path/to/epos4.eds')
        self.declare_parameter('j3_node_id', 5)
        self.declare_parameter('j3_angle_min', 0.0)
        self.declare_parameter('j3_angle_max', 150.0)
        self.declare_parameter('j3_counts_min', 0.0)
        self.declare_parameter('j3_counts_max', 864000.0)
        self.declare_parameter('j3_profile_velocity', 500)
        self.declare_parameter('j3_profile_acceleration', 1000)
        self.declare_parameter('j3_profile_deceleration', 1000)
        self.declare_parameter('j3_initial_angle', 0.0)
        self.declare_parameter('j3_topic', '/arm_teleop/joint3')

        eds_file_j2 = self.get_parameter('eds_file_j2').get_parameter_value().string_value
        eds_file_j3 = self.get_parameter('eds_file_j3').get_parameter_value().string_value
        can_channel = self.get_parameter('can_channel').get_parameter_value().string_value

        self.j2_cfg = {
            'node_id':       self.get_parameter('j2_node_id').get_parameter_value().integer_value,
            'angle_min':     self.get_parameter('j2_angle_min').get_parameter_value().double_value,
            'angle_max':     self.get_parameter('j2_angle_max').get_parameter_value().double_value,
            'counts_min':    self.get_parameter('j2_counts_min').get_parameter_value().double_value,
            'counts_max':    self.get_parameter('j2_counts_max').get_parameter_value().double_value,
            'velocity':      self.get_parameter('j2_profile_velocity').get_parameter_value().integer_value,
            'accel':         self.get_parameter('j2_profile_acceleration').get_parameter_value().integer_value,
            'decel':         self.get_parameter('j2_profile_deceleration').get_parameter_value().integer_value,
            'initial_angle': self.get_parameter('j2_initial_angle').get_parameter_value().double_value,
        }
        self.j3_cfg = {
            'node_id':       self.get_parameter('j3_node_id').get_parameter_value().integer_value,
            'angle_min':     self.get_parameter('j3_angle_min').get_parameter_value().double_value,
            'angle_max':     self.get_parameter('j3_angle_max').get_parameter_value().double_value,
            'counts_min':    self.get_parameter('j3_counts_min').get_parameter_value().double_value,
            'counts_max':    self.get_parameter('j3_counts_max').get_parameter_value().double_value,
            'velocity':      self.get_parameter('j3_profile_velocity').get_parameter_value().integer_value,
            'accel':         self.get_parameter('j3_profile_acceleration').get_parameter_value().integer_value,
            'decel':         self.get_parameter('j3_profile_deceleration').get_parameter_value().integer_value,
            'initial_angle': self.get_parameter('j3_initial_angle').get_parameter_value().double_value,
        }

        j2_topic = self.get_parameter('j2_topic').get_parameter_value().string_value
        j3_topic = self.get_parameter('j3_topic').get_parameter_value().string_value

        # Synchronized velocities
        self.j2_sync_vel = self.j2_cfg['velocity']
        self.j3_sync_vel = self.j3_cfg['velocity']

        # ---------------------------------------------------------------
        # CAN network
        # ---------------------------------------------------------------
        self.network = canopen.Network()
        self.network.connect(channel=can_channel, bustype='socketcan')
        self.get_logger().info(f'Connected to CAN bus: {can_channel}')

        # ---------------------------------------------------------------
        # EPOS init — cada junta de forma independiente
        # Si una falla, la otra sigue funcionando
        # ---------------------------------------------------------------
        self.epos_j2 = self._init_epos('Joint2', self.j2_cfg, eds_file_j2)
        self.epos_j3 = self._init_epos('Joint3', self.j3_cfg, eds_file_j3)

        if self.epos_j2 is None and self.epos_j3 is None:
            self.get_logger().fatal('Ningún controlador EPOS inicializado — cerrando nodo.')
            rclpy.shutdown()
            sys.exit(1)

        # Fault state tracking (evita spam de logs repetidos)
        self._j2_faulted = False
        self._j3_faulted = False

        # State
        self.is_homing = False

        # ---------------------------------------------------------------
        # Subscriptions
        # ---------------------------------------------------------------
        self.create_subscription(Float64, j2_topic, self.cb_joint2, 10)
        self.create_subscription(Float64, j3_topic, self.cb_joint3, 10)
        self.create_subscription(Float64, '/arm_sync/joint2_velocity', self.cb_j2_vel, 10)
        self.create_subscription(Float64, '/arm_sync/joint3_velocity', self.cb_j3_vel, 10)
        self.create_subscription(Bool, '/do_homing', self.cb_homing, 10)

        # ---------------------------------------------------------------
        # Feedback publishers
        # ---------------------------------------------------------------
        self.pub_j2_deg    = self.create_publisher(Float64, '/arm_feedback/joint2_deg', 10)
        self.pub_j3_deg    = self.create_publisher(Float64, '/arm_feedback/joint3_deg', 10)
        self.pub_j2_counts = self.create_publisher(Float64, '/arm_feedback/joint2_counts', 10)
        self.pub_j3_counts = self.create_publisher(Float64, '/arm_feedback/joint3_counts', 10)

        # Feedback at 20 Hz
        self.create_timer(0.05, self.publish_feedback)
        # Fault monitor at 1 Hz
        self.create_timer(1.0, self._check_faults)

        signal.signal(signal.SIGINT, self.signal_handler)
        self.get_logger().info('Dual EPOS node initialized — feedback enabled.')

    # -------------------------------------------------------------------
    # Init helper — construye y configura una junta, retorna None si falla
    # -------------------------------------------------------------------
    def _init_epos(self, name, cfg, eds_file):
        """Inicializa un EPOSController completo.
        Retorna None si cualquier paso crítico falla, sin matar el nodo."""

        # 1. Construcción del controlador
        try:
            epos = EPOSController(cfg['node_id'], eds_file, network=self.network)
        except Exception as e:
            self.get_logger().error(
                f'{name} (ID {cfg["node_id"]}): fallo al crear EPOSController — {e}')
            return None

        # 2. NMT operational
        try:
            epos.set_state('OPERATIONAL')
        except Exception as e:
            self.get_logger().error(f'{name}: fallo set_state OPERATIONAL — {e}')
            return None

        # 3. Home virtual — no es fatal si falla, solo se advierte
        initial_counts = int(my_map(
            cfg['initial_angle'],
            cfg['angle_min'], cfg['angle_max'],
            cfg['counts_min'], cfg['counts_max'],
        ))
        try:
            ok = epos.set_home_to_current(home_position=initial_counts)
            if ok:
                self.get_logger().info(
                    f'{name}: home establecido en {cfg["initial_angle"]}° '
                    f'({initial_counts} counts)')
            else:
                self.get_logger().warn(
                    f'{name}: set_home_to_current timeout — continuando con home en 0')
        except Exception as e:
            self.get_logger().warn(f'{name}: set_home_to_current excepción — {e}')

        # 4. PPM config — es fatal si falla (sin esto el motor no puede moverse)
        try:
            epos.configure_ppm(
                max_vel=cfg['velocity'] * 2,
                max_accel=cfg['accel'] * 2,
                pos_min=int(min(cfg['counts_min'], cfg['counts_max'])) - 1000,
                pos_max=int(max(cfg['counts_min'], cfg['counts_max'])) + 1000,
            )
            self.get_logger().info(f'{name} (ID {cfg["node_id"]}): PPM trapezoidal ready')
        except Exception as e:
            self.get_logger().error(f'{name}: fallo configure_ppm — {e}')
            return None

        return epos

    # -------------------------------------------------------------------
    # Counts ↔ Degrees conversion
    # -------------------------------------------------------------------
    def _counts_to_deg_j2(self, counts: float) -> float:
        return my_map(counts,
                      self.j2_cfg['counts_min'], self.j2_cfg['counts_max'],
                      self.j2_cfg['angle_min'],  self.j2_cfg['angle_max'])

    def _counts_to_deg_j3(self, counts: float) -> float:
        return my_map(counts,
                      self.j3_cfg['counts_min'], self.j3_cfg['counts_max'],
                      self.j3_cfg['angle_min'],  self.j3_cfg['angle_max'])

    # -------------------------------------------------------------------
    # Velocity sync callbacks
    # -------------------------------------------------------------------
    def cb_j2_vel(self, msg: Float64):
        self.j2_sync_vel = max(1, int(msg.data))

    def cb_j3_vel(self, msg: Float64):
        self.j3_sync_vel = max(1, int(msg.data))

    # -------------------------------------------------------------------
    # Joint callbacks — idénticos a la versión original + guard None
    # -------------------------------------------------------------------
    def cb_joint2(self, msg: Float64):
        if self.is_homing or self.epos_j2 is None:
            return
        angle  = self._clamp(msg.data, self.j2_cfg['angle_min'], self.j2_cfg['angle_max'])
        target = my_map(angle,
                        self.j2_cfg['angle_min'], self.j2_cfg['angle_max'],
                        self.j2_cfg['counts_min'], self.j2_cfg['counts_max'])
        try:
            self.epos_j2.set_position(
                int(target), velocity=self.j2_sync_vel,
                acceleration=self.j2_cfg['accel'], deceleration=self.j2_cfg['decel'])
        except Exception as e:
            self._handle_motion_error('Joint2', self.epos_j2, e)

    def cb_joint3(self, msg: Float64):
        if self.is_homing or self.epos_j3 is None:
            return
        angle  = self._clamp(msg.data, self.j3_cfg['angle_min'], self.j3_cfg['angle_max'])
        target = my_map(angle,
                        self.j3_cfg['angle_min'], self.j3_cfg['angle_max'],
                        self.j3_cfg['counts_min'], self.j3_cfg['counts_max'])
        try:
            self.epos_j3.set_position(
                int(target), velocity=self.j3_sync_vel,
                acceleration=self.j3_cfg['accel'], deceleration=self.j3_cfg['decel'])
        except Exception as e:
            self._handle_motion_error('Joint3', self.epos_j3, e)

    # -------------------------------------------------------------------
    # Homing
    # -------------------------------------------------------------------
    def cb_homing(self, msg: Bool):
        if msg.data and not self.is_homing:
            self.get_logger().info('Starting homing...')
            self.is_homing = True
            threading.Thread(target=self._run_homing, daemon=True).start()

    def _run_homing(self):
        for epos, name in [(self.epos_j2, 'Joint2'), (self.epos_j3, 'Joint3')]:
            if epos is None:
                self.get_logger().warn(f'{name}: skipping homing (no inicializado)')
                continue
            ok = epos.do_homing(homing_speed=500, home_offset=0,
                                homing_method=17, move_distance=2000)
            status = '✅' if ok else '⚠️'
            self.get_logger().info(
                f'{status} {name} homing {"completo" if ok else "fallido"}')

        for epos, cfg in [(self.epos_j2, self.j2_cfg), (self.epos_j3, self.j3_cfg)]:
            if epos is None:
                continue
            try:
                epos.configure_ppm(
                    max_vel=cfg['velocity'] * 2,
                    max_accel=cfg['accel'] * 2,
                    pos_min=int(min(cfg['counts_min'], cfg['counts_max'])) - 1000,
                    pos_max=int(max(cfg['counts_min'], cfg['counts_max'])) + 1000)
            except Exception as e:
                self.get_logger().error(f'Post-homing PPM config fallido: {e}')
        self.is_homing = False

    # -------------------------------------------------------------------
    # Feedback — igual a la versión original + guard None por junta
    # -------------------------------------------------------------------
    def publish_feedback(self):
        msg = Float64()
        if self.epos_j2 is not None:
            try:
                j2_counts = float(self.epos_j2.get_position())
                msg.data = j2_counts
                self.pub_j2_counts.publish(msg)
                msg.data = self._counts_to_deg_j2(j2_counts)
                self.pub_j2_deg.publish(msg)
            except Exception:
                pass
        if self.epos_j3 is not None:
            try:
                j3_counts = float(self.epos_j3.get_position())
                msg.data = j3_counts
                self.pub_j3_counts.publish(msg)
                msg.data = self._counts_to_deg_j3(j3_counts)
                self.pub_j3_deg.publish(msg)
            except Exception:
                pass

    # -------------------------------------------------------------------
    # Fault monitoring — 1 Hz
    # Detecta transición no-fault → fault y fault → resuelto
    # -------------------------------------------------------------------
    def _check_faults(self):
        for epos, name, attr in [
            (self.epos_j2, 'Joint2', '_j2_faulted'),
            (self.epos_j3, 'Joint3', '_j3_faulted'),
        ]:
            if epos is None:
                continue
            try:
                sw = epos.get_statusword()
                in_fault = bool(sw & (1 << 3))
            except Exception:
                continue

            was_faulted = getattr(self, attr)
            if in_fault and not was_faulted:
                self._log_fault(name, epos)
                setattr(self, attr, True)
            elif not in_fault and was_faulted:
                self.get_logger().info(f'{name}: falla resuelta, drive operativo')
                setattr(self, attr, False)

    def _log_fault(self, name, epos):
        """Log detallado usando get_fault_info() del epos_controller."""
        info = epos.get_fault_info()
        if info['read_error']:
            self.get_logger().error(
                f'{name} FAULT — no se pudo leer el drive: {info["read_error"]}')
            return
        self.get_logger().error(
            f'{name} FAULT | '
            f'codigo: 0x{info["error_code"]:04X} — {info["error_name"]} | '
            f'registro: {info["error_register_flags"]} | '
            f'historial: {[e["name"] for e in info["error_history"]]}')

    def _handle_motion_error(self, name, epos, exc):
        """Diferencia fault del drive vs error de comunicación/software."""
        try:
            sw = epos.get_statusword()
        except Exception:
            sw = 0
        if sw & (1 << 3):
            self._log_fault(name, epos)
        else:
            self.get_logger().warn(f'{name} set_position error: {exc}')

    # -------------------------------------------------------------------
    # Utilities
    # -------------------------------------------------------------------
    @staticmethod
    def _clamp(value, min_val, max_val):
        return max(min_val, min(max_val, value))

    def signal_handler(self, sig, frame):
        self.get_logger().info('Shutting down EPOS drives...')
        for epos in [self.epos_j2, self.epos_j3]:
            if epos is not None:
                try:
                    epos.stop()
                except Exception:
                    pass
        self.network.disconnect()
        if rclpy.ok():
            rclpy.shutdown()
        sys.exit(0)


def main(args=None):
    rclpy.init(args=args)
    node = DualEPOSNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
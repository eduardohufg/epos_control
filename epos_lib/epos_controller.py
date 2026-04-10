import canopen
import time

_ERROR_CODES = {
    0x0000: 'No error',
    0x1000: 'Generic error',
    0x1080: 'Generic initialization error',
    0x1083: 'Generic initialization error',
    0x1090: 'Firmware incompatibility error',
    0x2310: 'Overcurrent / Overvoltage error',
    0x2320: 'Power stage protection error',
    0x3220: 'Undervoltage error',
    0x4210: 'Thermal overload error (power stage)',
    0x4380: 'Thermal motor overload error',
    0x5113: 'Logic supply voltage too low',
    0x5280: 'Hardware defect error',
    0x5281: 'Hardware incompatibility error',
    0x6080: 'Sign of life error',
    0x6081: 'Extension 1 watchdog error',
    0x6180: 'Internal software error',
    0x6320: 'Software parameter error',
    0x6380: 'Persistent parameter corrupt error',
    0x7320: 'Position sensor error',
    0x7380: 'Position sensor breach error',
    0x7381: 'Position sensor resolution error',
    0x7382: 'Position sensor index error',
    0x7388: 'Hall sensor error',
    0x7389: 'Hall sensor not found error',
    0x738A: 'Hall angle detection error',
    0x738C: 'SSI sensor error',
    0x7390: 'Missing main sensor error',
    0x7391: 'Missing commutation sensor error',
    0x7392: 'Main sensor direction error',
    0x8110: 'CAN overrun error (object lost)',
    0x8111: 'CAN overrun error',
    0x8120: 'CAN passive mode error',
    0x8130: 'CAN heartbeat error',
    0x8150: 'CAN PDO COB-ID collision',
    0x8180: 'EtherCAT communication error',
    0x8181: 'EtherCAT initialization error',
    0x8182: 'EtherCAT Rx queue overflow',
    0x8183: 'EtherCAT communication error (internal)',
    0x81FD: 'CAN bus turned off',
    0x81FE: 'CAN Rx queue overflow',
    0x81FF: 'CAN Tx queue overflow',
    0x8210: 'CAN PDO length error',
    0x8250: 'RPDO timeout',
    0x8280: 'EtherCAT PDO communication error',
    0x8281: 'EtherCAT SDO communication error',
    0x8611: 'Following error',
    0x8A80: 'Negative limit switch error',
    0x8A81: 'Positive limit switch error',
    0x8A82: 'Software position limit error',
    0x0A88: 'STO error',
    0xFF01: 'System overloaded error',
    0xFF02: 'Watchdog error',
    0xFF0B: 'System peak overloaded error',
    0xFF10: 'Controller gain error',
}

_ERROR_REGISTER_FLAGS = {
    0: 'Generic error',
    1: 'Current error',
    2: 'Voltage error',
    3: 'Temperature error',
    4: 'Communication error',
    5: 'Device profile-specific error',
    7: 'Motion error',
}

class EPOSController:
    """Controller for maxon EPOS4 drives via CANopen using Profile Position Mode (PPM)."""

    def __init__(self, node_id, eds_file, network=None, channel='can0', bustype='socketcan'):
        """
        Initialize EPOS controller.
        
        Args:
            node_id: CAN node ID of the EPOS drive.
            eds_file: Path to the EDS file.
            network: Existing canopen.Network (shared bus). If None, creates a new one.
            channel: CAN interface name.
            bustype: CAN bus type.
        """
        self.node_id = node_id
        self._owns_network = network is None

        if network is None:
            self.network = canopen.Network()
            self.network.connect(channel=channel, bustype=bustype)
        else:
            self.network = network

        self.node = canopen.RemoteNode(node_id, eds_file)
        self.network.add_node(self.node)
        self.mode = None

        self._initialize_motor()

    # -------------------------------------------------------------------------
    # Initialization
    # -------------------------------------------------------------------------
    def _initialize_motor(self):
        self.node.nmt.state = 'PRE-OPERATIONAL'
        time.sleep(0.5)
        self.node.sdo[0x6040].raw = 0x06   # Shutdown
        time.sleep(0.1)
        self.node.sdo[0x6040].raw = 0x0F   # Switch on + Enable
        time.sleep(0.1)

    def configure_ppm(self, max_vel=5000, max_accel=10000,
                      pos_min=-1036800, pos_max=1036800,
                      quick_stop_decel=10000):
        """
        Configure Profile Position Mode with trapezoidal profile.

        Args:
            max_vel: Maximum profile velocity (0x607F).
            max_accel: Maximum acceleration (0x60C5).
            pos_min: Software position limit min (0x607D sub1).
            pos_max: Software position limit max (0x607D sub2).
            quick_stop_decel: Quick stop deceleration (0x6085).
        """
        self.node.sdo[0x6060].raw = 1       # Profile Position Mode
        self.node.sdo[0x6086].raw = 0       # Trapezoidal profile
        self.node.sdo[0x607F].raw = max_vel
        self.node.sdo[0x60C5].raw = max_accel
        self.node.sdo[0x607D][1].raw = pos_min
        self.node.sdo[0x607D][2].raw = pos_max
        
        self.mode = 'position'
        time.sleep(0.1)

    # -------------------------------------------------------------------------
    # Error handling
    # -------------------------------------------------------------------------
    def clear_errors(self):
        self.node.sdo[0x6040].raw = 0x80  # Fault Reset
        time.sleep(0.1)
        self.node.sdo[0x6040].raw = 0x06  # Shutdown
        time.sleep(0.1)
        self.node.sdo[0x6040].raw = 0x0F  # Switch on + Enable
        time.sleep(0.1)

    # -------------------------------------------------------------------------
    # NMT state
    # -------------------------------------------------------------------------
    def set_state(self, state):
        self.node.nmt.state = state

    def get_state(self):
        return self.node.nmt.state

    # -------------------------------------------------------------------------
    # Mode selection
    # -------------------------------------------------------------------------
    def _set_mode(self, mode):
        self.node.sdo[0x6060].raw = mode
        time.sleep(0.1)

    def set_position_mode(self):
        self._set_mode(1)
        self.mode = 'position'

    def set_velocity_mode(self):
        self._set_mode(3)
        self.mode = 'velocity'

    def set_torque_mode(self):
        self._set_mode(4)
        self.mode = 'torque'

    # -------------------------------------------------------------------------
    # Homing
    # -------------------------------------------------------------------------
    def do_homing(self, homing_speed=500, home_offset=0, homing_method=17, move_distance=10000):
        try:
            self.node.sdo[0x6098].raw = homing_method
            self.node.sdo[0x6099][1].raw = homing_speed
            self.node.sdo[0x6099][2].raw = homing_speed
            self.node.sdo[0x607C].raw = home_offset
            self.node.sdo[0x30B1].raw = move_distance

            self.node.sdo[0x6060].raw = 6  # Homing mode
            time.sleep(0.1)

            self.node.sdo[0x6040].raw = 0x1F  # Start homing
            time.sleep(0.1)

            while True:
                statusword = self.node.sdo[0x6041].raw
                if statusword & 0x1000:
                    return True
                if statusword & 0x2000:
                    return False
                time.sleep(0.1)

        except Exception:
            return False

    def set_home_to_current(self, home_position=0):
        self.node.sdo[0x6060].raw = 6
        self.node.sdo[0x6098].raw = 37
        self.node.sdo[0x30B0].raw = home_position
        self.node.sdo[0x6040].raw = 0x1F

        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            status = self.node.sdo[0x6041].raw
            if status & 0x1000:   # bit 12: homing attained
                return True
            if status & 0x2000:   # bit 13: homing error
                return False
            time.sleep(0.05)
        return False  # timeout

    # -------------------------------------------------------------------------
    # Motion commands
    # -------------------------------------------------------------------------
    def set_position(self, position, velocity=500, acceleration=1000, deceleration=1000):
        """
        Send a profiled position command (trapezoidal).
        The EPOS generates the smooth trajectory internally.
        """
        if self.mode != 'position':
            raise Exception("Motor not in position mode")

        #self.node.sdo[0x6086].raw = 0      # Trapezoidal profile
        self.node.sdo[0x6081].raw = int(velocity)
        self.node.sdo[0x6083].raw = int(acceleration)
        self.node.sdo[0x6084].raw = int(deceleration)
        self.node.sdo[0x607A].raw = int(position)

        # Bit 4 = new setpoint, Bit 5 = change immediately
        self.node.sdo[0x6040].raw = 0x001F   #003f
        time.sleep(0.01)
        self.node.sdo[0x6040].raw = 0x000F   #001f

    def set_velocity(self, velocity, acceleration=1000, deceleration=1000):
        if self.mode != 'velocity':
            raise Exception("Motor not in velocity mode")

        max_vel = self.node.sdo[0x607F].raw
        if abs(velocity) > max_vel:
            raise Exception(f"Velocity {velocity} exceeds max {max_vel}")

        self.node.sdo[0x6083].raw = int(acceleration)
        self.node.sdo[0x6084].raw = int(deceleration)
        self.node.sdo[0x60FF].raw = int(velocity)
        self.node.sdo[0x6040].raw = 0x0F

    def set_torque(self, torque):
        if self.mode != 'torque':
            raise Exception("Motor not in torque mode")

        self.node.sdo[0x6071].raw = int(torque)
        self.node.sdo[0x6040].raw = 0x0F

    def stop(self):
        """Halt the motor using the controlword halt bit."""
        self.node.sdo[0x6040].raw = 0x010F  # Bit 8 = halt

    # -------------------------------------------------------------------------
    # Feedback
    # -------------------------------------------------------------------------
    def get_feedback(self):
        try:
            pos = self.node.sdo[0x6064].raw
            vel = self.node.sdo[0x606C].raw
            return {"position": pos, "velocity": vel}
        except Exception:
            return {"position": 0, "velocity": 0}

    def get_position(self):
        return self.get_feedback()["position"]

    def get_velocity(self):
        return self.get_feedback()["velocity"]

    def get_statusword(self):
        return self.node.sdo[0x6041].raw
    
    # ------------------------------------------------------------------------
    # Fault info
    # ------------------------------------------------------------------------

    def get_fault_info(self):
        """
        Read the drive's error objects and return a dict describing the fault state.

        Returns a dict with keys:
            fault (bool): True if the drive is in fault state (Statusword bit 3).
            warning (bool): True if a warning is active (Statusword bit 7).
            statusword (int): Raw value of object 0x6041.
            error_code (int): Last error code from object 0x603F.
            error_name (str): Human-readable name for error_code.
            error_register (int): Raw value of object 0x1001 (error category flags).
            error_register_flags (list[str]): Active category names from error_register.
            error_history (list[dict]): Up to 5 past errors, newest first.
                Each entry: {'code': int, 'name': str}.
            read_error (str | None): Set to exception message if SDO reads failed.
        """
        result = {
            'fault': False,
            'warning': False,
            'statusword': 0,
            'error_code': 0,
            'error_name': 'Unknown',
            'error_register': 0,
            'error_register_flags': [],
            'error_history': [],
            'read_error': None,
        }
        try:
            statusword = self.node.sdo[0x6041].raw
            result['statusword'] = statusword
            result['fault'] = bool(statusword & (1 << 3))
            result['warning'] = bool(statusword & (1 << 7))

            error_code = self.node.sdo[0x603F].raw
            result['error_code'] = error_code
            result['error_name'] = _ERROR_CODES.get(
                error_code, f'Unknown (0x{error_code:04X})')

            error_reg = self.node.sdo[0x1001].raw
            result['error_register'] = error_reg
            result['error_register_flags'] = [
                name for bit, name in _ERROR_REGISTER_FLAGS.items()
                if error_reg & (1 << bit)
            ]

            num_errors = self.node.sdo[0x1003][0].raw
            history = []
            for i in range(1, min(num_errors + 1, 6)):
                raw = self.node.sdo[0x1003][i].raw
                code = raw & 0xFFFF  # lower 16 bits = error code
                history.append({
                    'code': code,
                    'name': _ERROR_CODES.get(code, f'Unknown (0x{code:04X})'),
                })
            result['error_history'] = history

        except Exception as e:
            result['read_error'] = str(e)

        return result

    # -------------------------------------------------------------------------
    # Cleanup
    # -------------------------------------------------------------------------
    def disconnect(self):
        try:
            self.stop()
        except Exception:
            pass
        if self._owns_network:
            self.network.disconnect()
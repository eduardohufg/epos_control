import canopen
import time

class EPOSController:
    def __init__(self, node_id, eds_file, channel='can0', bustype='socketcan'):
        
        self.node_id = node_id
        self.network = canopen.Network()

        self.network.connect(channel=channel, bustype=bustype)

        self.node = canopen.RemoteNode(node_id, eds_file)
        self.network.add_node(self.node)
        self.mode = None
        self.max_vel = self.node.sdo[0x607F].raw

        self._initialize_motor()

    def _initialize_motor(self):

        self.node.nmt.state = 'PRE-OPERATIONAL'
        time.sleep(0.5)
        self.node.sdo[0x6040].raw = 0x06   # Shutdown
        time.sleep(0.1)
        self.node.sdo[0x6040].raw = 0x0F   # Switch on + Enable
        time.sleep(0.1)

    def clear_errors(self):
        self.node.sdo[0x6040].raw = 0x80  # Fault Reset
        time.sleep(0.1)
        self.node.sdo[0x6040].raw = 0x06  # Shutdown
        time.sleep(0.1)
        self.node.sdo[0x6040].raw = 0x0F  # Switch on + Enable
        time.sleep(0.1)

    def set_state(self, state):

        self.node.nmt.state = state

    def get_state(self):

        return self.node.nmt.state
    def _set_mode(self, mode):

        self.node.sdo[0x6060].raw = mode
        time.sleep(0.1)

    def set_position_mode(self):

        self._set_mode(1)  # Position Mode
        self.mode = 'position'

    def set_velocity_mode(self):

        self._set_mode(3)  # Velocity Mode
        self.mode = 'velocity'

    def set_torque_mode(self):
        
        self._set_mode(4)  # Torque Mode
        self.mode = 'torque'

    def do_homing(self, homing_speed=500, home_offset=0, homing_method=17, move_distance=10000):
        
        try:
            self.node.sdo[0x6098].raw = homing_method     # Método de homing
            self.node.sdo[0x6099][1].raw = homing_speed   # Homing speed (approach)
            self.node.sdo[0x6099][2].raw = homing_speed   # Homing speed (search)
            self.node.sdo[0x607C].raw = home_offset       # Offset después del homing
            self.node.sdo[0x30B1].raw = move_distance  

            # Cambiar a modo homing
            self.node.sdo[0x6060].raw = 6  # Homing mode
            time.sleep(0.1)

            # Iniciar homing
            self.node.sdo[0x6040].raw = 0x1F   # Start homing
            time.sleep(0.1)

            # Esperar a que el homing termine
            while True:
                statusword = self.node.sdo[0x6041].raw
                # Bit 12 (0x1000) = Homing attained
                # Bit 13 (0x2000) = Homing error
                if statusword & 0x1000:
                    return True
                
                if statusword & 0x2000:
                    return False
                time.sleep(0.1)

        except Exception as e:
            return False
        
    def set_home_to_current(self, home_position=0):
        """
        Define la posición actual como la nueva referencia (Home).
        """
        # Seleccionar modo Homing
        self.node.sdo[0x6060].raw = 6   # Homing mode

        # Configurar método 37 = Actual Position
        self.node.sdo[0x6098].raw = 37  

        # Posición donde quieres fijar el Home (ej. 0 o 20000)
        self.node.sdo[0x607C].raw = home_position  

        # Iniciar homing
        self.node.sdo[0x6040].raw = 0x1F  # Start homing operation

        # Esperar hasta que el drive confirme homing done (bit en Statusword)
        while True:
            status = self.node.sdo[0x6041].raw
            if status & 0x1000:  # Bit 12 = Homing attained
                print(f"Homing completado. Nueva posición = {home_position}")
                return True
            time.sleep(0.05)

        
    def set_position(self, position, velocity=500, acceleration=1000, deceleration=1000):

        if self.mode != 'position':
            raise Exception("Motor not in position mode")

        self.node.sdo[0x6081].raw = int(velocity)       # Velocity
        self.node.sdo[0x6083].raw = int(acceleration)   # Acceleration
        self.node.sdo[0x6084].raw = int(deceleration)   # Deceleration
        self.node.sdo[0x607A].raw = int(position)       # Target Position

        # Start movement
        self.node.sdo[0x6040].raw = 0x003F
        time.sleep(0.1)
        self.node.sdo[0x6040].raw = 0x001F

    def set_velocity(self, velocity, acceleration=1000, deceleration=1000):
        
        if self.mode != 'velocity':
            raise Exception("Motor not in velocity mode")

        if abs(velocity) > self.max_vel:
            raise Exception(f"Velocity {velocity} exceeds max velocity {self.max_vel}")
        
        self.node.sdo[0x6083].raw = int(acceleration)   # Acceleration
        self.node.sdo[0x6084].raw = int(deceleration)
        self.node.sdo[0x60FF].raw = int(velocity)  # Target Velocity

        # Start movement
        self.node.sdo[0x6040].raw = 0x0F
    
    def set_torque(self, torque):
        
        if self.mode != 'torque':
            raise Exception("Motor not in torque mode")

        self.node.sdo[0x6071].raw = int(torque)  # Target Torque

        # Start movement
        self.node.sdo[0x6040].raw = 0x0F

    def getFeedback(self):
        """Devuelve posición y velocidad actual."""
        try:
            pos = self.node.sdo[0x6064].raw  # Position Actual Value
            vel = self.node.sdo[0x606C].raw  # Velocity Actual Value
            return {"position": pos, "velocity": vel}
        except Exception:
            return {"position": 0.0, "velocity": 0.0}

    def getPosition(self):
        return self.getFeedback()["position"]

    def getVelocity(self):
        return self.getFeedback()["velocity"]
    
    def disconnect(self):
        self.network.disconnect()




# epos_control — Dual EPOS4 Joint Controller

Nodo ROS 2 para controlar dos juntas independientes con drives **maxon EPOS4** vía CANopen.  
Usa **Profile Position Mode (PPM)** con perfil trapezoidal. Bus CAN compartido.

---

## Requisitos

- ROS 2 Humble
- Python 3.10+
- [`python-canopen`](https://python-canopen.readthedocs.io/)
- SocketCAN activo en el sistema (`can0` u otro)
- Archivo `.eds` de cada drive EPOS4
- Paquete `epos_lib` con `EPOSController` en el mismo workspace

```bash
pip install python-canopen
```

---

## Estructura del paquete

```
epos_control/
├── epos_control/
│   └── dual_epos_node.py       # Nodo principal
├── epos_lib/
│   └── epos_controller.py      # Librería CANopen EPOS4
├── eds_files/
│   ├── flat90.eds              # EDS del drive J2
│   └── joint3.eds              # EDS del drive J3
├── launch/
│   └── joint_control.launch.py
└── package.xml / setup.py
```

---

## Configurar el bus CAN antes de lanzar

```bash
sudo ip link set can0 up type can bitrate 1000000
```

Para que persista en cada arranque, agrega esa línea a `/etc/rc.local` o crea un servicio systemd.

---

## Launch

```bash
ros2 launch epos_control joint_control.launch.py
```

Ejemplo del launch con los parámetros reales:

```python
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    controller_node = Node(
        name='dual_epos_node',
        package='epos_control',
        executable='joint_control',
        output='screen',
        parameters=[{
            'can_channel': 'can0',

            # Joint 2 (EPOS node ID 5)
            'eds_file_j2':             '/home/jesusgj/ros2_ws/src/epos_control/eds_files/flat90.eds',
            'j2_node_id':              5,
            'j2_angle_min':            -5.0,
            'j2_angle_max':            170.0,
            'j2_counts_min':           -28800.0,
            'j2_counts_max':           979200.0,
            'j2_profile_velocity':     350,
            'j2_profile_acceleration': 1000,
            'j2_profile_deceleration': 1000,
            'j2_initial_angle':        0.0,
            'j2_topic':                '/arm_teleop/joint2',

            # Joint 3 (EPOS node ID 4)
            'eds_file_j3':             '/home/jesusgj/ros2_ws/src/epos_control/eds_files/joint3.eds',
            'j3_node_id':              4,
            'j3_angle_min':            -160.0,
            'j3_angle_max':            170.0,
            'j3_counts_min':           -728178.0,
            'j3_counts_max':           773689.0,
            'j3_profile_velocity':     500,
            'j3_profile_acceleration': 1000,
            'j3_profile_deceleration': 1000,
            'j3_initial_angle':        -146.0,
            'j3_topic':                '/arm_teleop/joint3',
        }],
    )
    return LaunchDescription([controller_node])
```

---

## Parámetros

Todos los parámetros son declarados con valores por defecto y pueden sobreescribirse desde el launch file.

| Parámetro | Tipo | Descripción |
|---|---|---|
| `can_channel` | string | Interfaz CAN del sistema (ej. `can0`) |
| `eds_file_j2` / `eds_file_j3` | string | Ruta absoluta al archivo `.eds` del drive |
| `j2_node_id` / `j3_node_id` | int | ID CANopen del nodo EPOS4 |
| `j2_angle_min` / `j3_angle_min` | float | Límite angular mínimo en grados |
| `j2_angle_max` / `j3_angle_max` | float | Límite angular máximo en grados |
| `j2_counts_min` / `j3_counts_min` | float | Counts del encoder correspondientes al ángulo mínimo |
| `j2_counts_max` / `j3_counts_max` | float | Counts del encoder correspondientes al ángulo máximo |
| `j2_profile_velocity` / `j3_profile_velocity` | int | Velocidad del perfil trapezoidal (counts/s) |
| `j2_profile_acceleration` / `j3_profile_acceleration` | int | Aceleración del perfil (counts/s²) |
| `j2_profile_deceleration` / `j3_profile_deceleration` | int | Deceleración del perfil (counts/s²) |
| `j2_initial_angle` / `j3_initial_angle` | float | Ángulo físico real al momento de arrancar el nodo (grados) |
| `j2_topic` / `j3_topic` | string | Tópico de entrada de comandos de posición |

### Nota sobre `initial_angle`

Este parámetro le indica al drive cuál es la posición física actual del eje al arrancar.  
Si el eje se encuentra a `-146°` cuando se inicia el nodo, se debe declarar `j3_initial_angle: -146.0`.  
Internamente se llama `set_home_to_current` antes de configurar PPM, estableciendo el home virtual en el count correspondiente.

### Calcular `counts_min` / `counts_max`

La relación entre ángulo y counts es lineal. Para calcularlos a partir de los límites físicos del encoder:

```
counts = (angulo / 180.0) * 1036800
```

O bien, mover el eje manualmente a cada extremo y leer:

```bash
ros2 topic echo /arm_feedback/joint3_counts
```

---

## Tópicos

### Entradas (subscripciones)

| Tópico | Tipo | Descripción |
|---|---|---|
| `/arm_teleop/joint2` | `std_msgs/Float64` | Posición objetivo J2 en **grados** |
| `/arm_teleop/joint3` | `std_msgs/Float64` | Posición objetivo J3 en **grados** |
| `/arm_sync/joint2_velocity` | `std_msgs/Float64` | Velocidad de perfil dinámica para J2 (counts/s) |
| `/arm_sync/joint3_velocity` | `std_msgs/Float64` | Velocidad de perfil dinámica para J3 (counts/s) |
| `/do_homing` | `std_msgs/Bool` | `true` dispara la secuencia de homing físico |

Los tópicos de comando (`/arm_teleop/...`) son configurables vía parámetros `j2_topic` / `j3_topic`.

### Salidas (publicaciones)

| Tópico | Tipo | Frecuencia | Descripción |
|---|---|---|---|
| `/arm_feedback/joint2_deg` | `std_msgs/Float64` | 20 Hz | Posición actual J2 en grados |
| `/arm_feedback/joint3_deg` | `std_msgs/Float64` | 20 Hz | Posición actual J3 en grados |
| `/arm_feedback/joint2_counts` | `std_msgs/Float64` | 20 Hz | Posición actual J2 en counts (debug) |
| `/arm_feedback/joint3_counts` | `std_msgs/Float64` | 20 Hz | Posición actual J3 en counts (debug) |

---

## Enviar comandos manualmente

```bash
# Mover Joint 2 a 45°
ros2 topic pub --once /arm_teleop/joint2 std_msgs/Float64 "data: 45.0"

# Mover Joint 3 a -90°
ros2 topic pub --once /arm_teleop/joint3 std_msgs/Float64 "data: -90.0"

# Cambiar velocidad de perfil de J2 a 200 counts/s
ros2 topic pub --once /arm_sync/joint2_velocity std_msgs/Float64 "data: 200.0"

# Leer posición actual de J3 en grados
ros2 topic echo /arm_feedback/joint3_deg

# Disparar homing
ros2 topic pub --once /do_homing std_msgs/Bool "data: true"
```

---

## Comportamiento de inicialización

Al arrancar el nodo, por cada junta se ejecuta en orden:

1. **Construcción del `EPOSController`** — conecta el nodo CANopen al bus.
2. **`set_state('OPERATIONAL')`** — pone el drive en estado operativo NMT.
3. **`set_home_to_current`** — establece el home virtual en el count equivalente a `initial_angle`. Si falla o hace timeout (5 s), se emite un warning y se continúa.
4. **`configure_ppm`** — configura el modo PPM trapezoidal con los límites de software.

Si los pasos 1, 2 o 4 fallan, esa junta queda como `None` y el nodo continúa con la otra.  
Si **ambas** juntas fallan, el nodo hace shutdown.

---

## Tolerancia a fallos

- Si una junta no inicializa, la otra **sigue operando** normalmente.
- Un timer a **1 Hz** monitorea el statusword de cada drive. Al detectar un fault (bit 3), se lee `get_fault_info()` y se loguea el diagnóstico completo:

```
[ERROR] Joint3 FAULT | codigo: 0x8611 — Following error | registro: ['Motion error'] | historial: ['Following error']
```

- Cuando el fault se resuelve, se loguea la recuperación.
- En los callbacks de movimiento, si `set_position` lanza excepción, se diferencia entre **fault del drive** y **error de comunicación/software** para loguear el nivel correcto.

---

## Homing físico

El homing usa el método 17 del EPOS4 (búsqueda de index con límite de software).  
Se dispara publicando en `/do_homing`:

```bash
ros2 topic pub --once /do_homing std_msgs/Bool "data: true"
```

Durante el homing, los callbacks de movimiento quedan bloqueados (`is_homing = True`).  
Al terminar, se reconfigura PPM automáticamente en ambas juntas.

---

## Errores comunes

### `Code 0x06090030 — Value range of parameter exceeded`

Los límites de software (`pos_min`/`pos_max`) calculados desde `counts_min`/`counts_max` no cubren la posición actual del drive. Causas frecuentes:

- `angle_min` no cubre `initial_angle` (ej. `initial_angle: -146` con `angle_min: 0`).
- `counts_min`/`counts_max` no corresponden al rango físico real del encoder.

**Solución:** ajustar `angle_min`, `counts_min` y `counts_max` en el launch para que cubran el rango completo incluyendo la posición inicial.

### Drive no responde al arrancar

- Verificar que el bus CAN esté activo: `ip link show can0`
- Verificar que el `node_id` en el launch coincide con el configurado en el EPOS4 (vía EPOS Studio)
- Verificar que el archivo `.eds` corresponde al firmware del drive

### `set_home_to_current` timeout

El drive no confirmó el homing en 5 segundos. El nodo continúa con home en 0. Causas: drive en fault, modo incorrecto, o CAN saturado al arrancar. Revisar el log de fault monitor.

---

## Shutdown seguro

`Ctrl+C` ejecuta el signal handler: detiene ambos motores (controlword halt), desconecta la red CAN y cierra rclpy limpiamente.
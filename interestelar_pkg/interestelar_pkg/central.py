import json
import math
import re
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy

from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState, NavSatFix
from std_msgs.msg import Float64MultiArray, Int32, String

MODOS = ('auto', 'manual', 'stop')
NUMBER = r'[+-]?(?:\d+(?:\.\d*)?|\.\d+)'
RX_REGEX_DEFAULT = (r'^\s*[A-Za-z]*\s*=?\s*(-?\d+(?:\.\d+)?)\s*,\s*'
                    r'[A-Za-z]*\s*=?\s*(-?\d+(?:\.\d+)?)\s*$')
PID_FMT_DEFAULT = 'K{eje},{kp:.2f},{ki:.2f},{kd:.2f}'


def wrap_360(deg):
    return deg % 360.0


def wrap_180(deg):
    return (deg + 180.0) % 360.0 - 180.0


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


def parse_rx(line, regex):
    match = regex.match(line.strip())
    if not match:
        return None
    az, el = float(match.group(1)), float(match.group(2))
    if not (math.isfinite(az) and math.isfinite(el)):
        return None
    return az, el


class CentralNode(Node):
    """Coordina la API, Qt, el puente UART y el estado articular para RViz."""

    def __init__(self):
        super().__init__('central_node')

        self.declare_parameter('modo_inicial', 'auto')
        self.declare_parameter('norad_inicial', 25544)
        self.declare_parameter('az_offset_deg', 0.0)
        self.declare_parameter('el_min_deg', 0.0)
        self.declare_parameter('el_max_deg', 90.0)
        self.declare_parameter('tasa_hz', 10.0)
        self.declare_parameter('timeout_real_s', 1.0)
        self.declare_parameter('timeout_api_s', 5.0)
        self.declare_parameter('gemelo_fuente', 'real')
        self.declare_parameter('rx_regex', RX_REGEX_DEFAULT)
        self.declare_parameter('pid_formato', PID_FMT_DEFAULT)
        # Simulación (Gazebo + ros2_control)
        self.declare_parameter('modo_sim', False)
        self.declare_parameter('sim_cmd_topic', '/posicion_controller/commands')
        self.declare_parameter('sim_joints', ['azimuth', 'elevacion'])

        parameter = lambda name: self.get_parameter(name).value  # noqa: E731
        requested_mode = parameter('modo_inicial')
        self.modo = requested_mode if requested_mode in MODOS else 'auto'
        self.norad = int(parameter('norad_inicial'))
        self.az_offset = float(parameter('az_offset_deg'))
        self.el_min = float(parameter('el_min_deg'))
        self.el_max = float(parameter('el_max_deg'))
        self.timeout_real = float(parameter('timeout_real_s'))
        self.timeout_api = float(parameter('timeout_api_s'))
        self.gemelo_fuente = parameter('gemelo_fuente')
        self.rx_regex = re.compile(parameter('rx_regex'))
        self.pid_fmt = parameter('pid_formato')
        self.modo_sim = bool(parameter('modo_sim'))
        self.sim_joints = list(parameter('sim_joints'))

        self.api = None
        self.eclipsed = None
        self.fix = None
        self.t_api = 0.0
        self.manual = None
        self.deseado = None
        self.real = None
        self.t_real = 0.0
        self.pid = {0: None, 1: None}
        self.ultima_rx = ''

        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        # API N2YO -> central
        self.create_subscription(Float64MultiArray, '/satelite/look_angles',
                                 self.on_api_look, 10)
        self.create_subscription(NavSatFix, '/satelite', self.on_api_fix, 10)
        self.create_subscription(String, '/satelite/info', self.on_api_info, 10)
        # UART bridge -> central
        self.create_subscription(String, '/hw/rx', self.on_hw_rx, 50)
        # Qt -> central
        self.create_subscription(String, '/gui/modo', self.on_gui_modo, 10)
        self.create_subscription(Float64MultiArray, '/gui/manual', self.on_gui_manual, 10)
        self.create_subscription(Float64MultiArray, '/gui/pid', self.on_gui_pid, 10)
        self.create_subscription(Int32, '/gui/norad', self.on_gui_norad, 10)
        self.create_subscription(String, '/gui/cmd_raw', self.on_gui_cmd_raw, 10)
        # Gazebo (joint_state_broadcaster) -> central: en simulación es la posición "real"
        if self.modo_sim:
            self.create_subscription(JointState, '/joint_states', self.on_sim_joints, 10)

        # Central -> UART, API, RViz y Qt
        self.pub_goto = self.create_publisher(Twist, '/hw/goto', 10)
        self.pub_cmd = self.create_publisher(String, '/hw/cmd', 10)
        self.pub_norad = self.create_publisher(Int32, '/satelite/norad_id', latched)
        # Central -> Gazebo: [azimuth, elevacion] en radianes, mismo orden que controllers.yaml
        self.pub_sim_cmd = self.create_publisher(
            Float64MultiArray, parameter('sim_cmd_topic'), 10)
        # En simulación /joint_states lo publica Gazebo; publicarlo aquí también chocaría.
        self.pub_joints = None if self.modo_sim else self.create_publisher(
            JointState, '/joint_states', 10)
        self.pub_deseado = self.create_publisher(Float64MultiArray, '/central/deseado', 10)
        self.pub_real = self.create_publisher(Float64MultiArray, '/central/real', 10)
        self.pub_error = self.create_publisher(Float64MultiArray, '/central/error', 10)
        self.pub_estado = self.create_publisher(String, '/central/estado', latched)
        self.pub_rx = self.create_publisher(String, '/central/rx', 50)
        self.pub_info = self.create_publisher(String, '/central/info', latched)
        self.pub_look_angles = self.create_publisher(
            Float64MultiArray, '/central/look_angles', 10)

        self.create_timer(1.0 / max(float(parameter('tasa_hz')), 0.1), self.ciclo)
        self.pub_norad.publish(Int32(data=self.norad))
        self.get_logger().info(
            f'Nodo central listo | modo={self.modo} | NORAD={self.norad} | '
            f'gemelo={self.gemelo_fuente} | sim={self.modo_sim}')

    # ------------------------------ API ------------------------------
    def on_api_look(self, msg):
        if len(msg.data) < 2:
            return
        az, el = float(msg.data[0]), float(msg.data[1])
        if not (math.isfinite(az) and math.isfinite(el)):
            return
        self.api = (az, el)
        self.eclipsed = bool(msg.data[2]) if len(msg.data) > 2 else None
        self.t_api = time.monotonic()
        self.pub_look_angles.publish(Float64MultiArray(data=list(msg.data)))

    def on_api_fix(self, msg):
        self.fix = (msg.latitude, msg.longitude, msg.altitude)

    def on_api_info(self, msg):
        self.pub_info.publish(msg)

    # --------------------------- UART bridge -------------------------
    def on_hw_rx(self, msg):
        self.ultima_rx = msg.data
        self.pub_rx.publish(msg)
        position = parse_rx(msg.data, self.rx_regex)
        if position is not None:
            self.real = (wrap_360(position[0]), position[1])
            self.t_real = time.monotonic()

    # ----------------------------- Gazebo -----------------------------
    def on_sim_joints(self, msg):
        try:
            i_az = msg.name.index(self.sim_joints[0])
            i_el = msg.name.index(self.sim_joints[1])
            az = math.degrees(msg.position[i_az])
            el = math.degrees(msg.position[i_el])
        except (ValueError, IndexError):
            return
        if not (math.isfinite(az) and math.isfinite(el)):
            return
        self.real = (wrap_360(az), el)
        self.t_real = time.monotonic()

    # ------------------------------- Qt -------------------------------
    def on_gui_modo(self, msg):
        mode = msg.data.strip().lower()
        if mode not in MODOS:
            self.get_logger().warning(f'Modo invalido "{msg.data}". Usa {MODOS}')
            return
        if mode == self.modo:
            return
        if mode == 'manual':
            # Al pasar a manual la antena se queda donde está, no vuelve a un objetivo viejo
            self.manual = self.real or self.deseado or self.manual
        self.modo = mode
        self.get_logger().info(f'Modo {mode} activado desde la GUI')

    def on_gui_manual(self, msg):
        if len(msg.data) < 2:
            return
        az, el = float(msg.data[0]), float(msg.data[1])
        if not (math.isfinite(az) and math.isfinite(el)):
            return
        self.manual = (az, el)
        self.modo = 'manual'

    def on_gui_pid(self, msg):
        if len(msg.data) != 4:
            self.get_logger().warning('PID esperado como [eje, kp, ki, kd]')
            return
        eje = int(msg.data[0])
        kp, ki, kd = (float(value) for value in msg.data[1:])
        if eje not in (0, 1) or not all(math.isfinite(v) for v in (kp, ki, kd)):
            return
        command = self.pid_fmt.format(eje=eje, kp=kp, ki=ki, kd=kd)
        self.pub_cmd.publish(String(data=command))
        self.pid[eje] = (kp, ki, kd)

    def on_gui_norad(self, msg):
        # "Seguir" en la GUI: cambia de satélite y vuelve a seguimiento automático
        self.set_norad(msg.data)
        if self.modo != 'auto':
            self.modo = 'auto'
            self.get_logger().info('Modo auto (seguimiento) activado desde la GUI')

    def set_norad(self, norad):
        if int(norad) <= 0:
            return
        self.norad = int(norad)
        self.api = None
        self.pub_norad.publish(Int32(data=self.norad))
        self.get_logger().info(f'Nuevo satelite NORAD {self.norad}')

    def on_gui_cmd_raw(self, msg):
        """Interpreta órdenes de movimiento; reenvía al PIC solo comandos auxiliares."""
        command = msg.data.strip()
        if not command:
            return

        match = re.fullmatch(rf'G\s*({NUMBER})\s*,\s*({NUMBER})', command)
        if match:
            self.set_manual_target(float(match.group(1)), float(match.group(2)))
            return

        match = re.fullmatch(rf'([AE])\s*({NUMBER})', command)
        if match:
            current = self.manual or self.real or self.deseado or (0.0, 0.0)
            value = float(match.group(2))
            az, el = (value, current[1]) if match.group(1) == 'A' else (current[0], value)
            self.set_manual_target(az, el)
            return

        if command in ('S', 'Z', 'X'):
            self.modo = 'stop'
        self.pub_cmd.publish(String(data=command))

    def set_manual_target(self, az, el):
        if not (math.isfinite(az) and math.isfinite(el)):
            return
        self.manual = (az, el)
        self.modo = 'manual'

    # ---------------------------- control -----------------------------
    def calcular_deseado(self):
        if self.modo == 'auto':
            source = self.api
        elif self.modo == 'manual':
            source = self.manual
        else:
            return self.deseado
        if source is None:
            return self.deseado
        az = wrap_360(source[0] + self.az_offset)
        el = clamp(source[1], self.el_min, self.el_max)
        return az, el

    def ciclo(self):
        now = time.monotonic()
        self.deseado = self.calcular_deseado()
        real_vivo = self.real is not None and now - self.t_real < self.timeout_real
        api_viva = self.api is not None and now - self.t_api < self.timeout_api

        if self.deseado is not None and self.modo != 'stop':
            twist = Twist()
            twist.angular.z = self.deseado[0]
            twist.angular.y = self.deseado[1]
            self.pub_goto.publish(twist)

            # Gazebo: JointGroupPositionController espera radianes en el orden de 'joints'
            self.pub_sim_cmd.publish(Float64MultiArray(data=[
                math.radians(wrap_360(self.deseado[0])),
                math.radians(clamp(self.deseado[1], 0.0, 90.0)),
            ]))

        if self.deseado is not None:
            self.pub_deseado.publish(Float64MultiArray(data=list(self.deseado)))
        if self.real is not None:
            self.pub_real.publish(Float64MultiArray(data=list(self.real)))
        if self.deseado is not None and real_vivo:
            error = [wrap_180(self.deseado[0] - self.real[0]),
                     self.deseado[1] - self.real[1]]
            self.pub_error.publish(Float64MultiArray(data=error))

        if self.gemelo_fuente == 'real' and real_vivo:
            pose = self.real
        else:
            pose = self.deseado
        if pose is not None and self.pub_joints is not None:
            joint_state = JointState()
            joint_state.header.stamp = self.get_clock().now().to_msg()
            joint_state.name = ['azimuth', 'elevacion']
            joint_state.position = [
                math.radians(wrap_360(pose[0])),
                math.radians(clamp(pose[1], 0.0, 90.0)),
            ]
            self.pub_joints.publish(joint_state)

        status = {
            'modo': self.modo,
            'norad': self.norad,
            'api_viva': api_viva,
            'hw_vivo': real_vivo,
            'satelite': None if self.api is None else {
                'az': self.api[0], 'el': self.api[1], 'eclipsed': self.eclipsed,
            },
            'fix': None if self.fix is None else {
                'lat': self.fix[0], 'lon': self.fix[1], 'alt_m': self.fix[2],
            },
            'deseado': self.deseado,
            'real': self.real,
            'pid': {'az': self.pid[0], 'el': self.pid[1]},
            'ultima_rx': self.ultima_rx,
        }
        self.pub_estado.publish(String(data=json.dumps(status)))


def main(args=None):
    rclpy.init(args=args)
    node = CentralNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

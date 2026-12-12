"""Puente ROS 2 <-> PIC16F18446 (serial 9600 8N1, comandos ASCII de una linea).

Arquitectura con nodo central: el puente solo habla con central_node.

ROS -> PIC
  * /hw/goto (geometry_msgs/Twist, de central_node):
        angular.z = azimut_deg, angular.y = elevacion_deg  ->  linea  G<az>,<el>
    El central lo publica a 10 Hz en modo auto/manual y deja de publicarlo en stop.
  * /hw/cmd (std_msgs/String, de central_node): se envia tal cual al PIC
        (P0.8, I0.01, D0.1, S, Z, X, ...).
PIC -> ROS
  * Cada linea que manda el PIC se publica en /hw/rx (std_msgs/String).
    El central extrae de ahi la posicion real del encoder (parametro rx_regex).

Robustez UART (ver parametros settle_s, cmd_gap_s, resend_s, target_timeout_s):
  * No escribe hasta settle_s despues de abrir el puerto (el PIC puede reiniciarse).
  * Toda escritura sale por un unico temporizador (tx_tick) con pausa entre lineas.
  * El G vigente se refresca cada resend_s: un G perdido ya no deja el modelo quieto.

Otras fuentes (parametro source), utiles para probar sin el central:
  * look_angles: Float64MultiArray [az, el, eclipsado] en /satelite/look_angles (n2yo_connect)
  * twist: Twist/TwistStamped generico (topic_in, az_field, el_field, units)
"""
import math
import time
from collections import deque

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TwistStamped
from std_msgs.msg import Float64MultiArray, String
import serial

MAX_LINE = 23   # LARGO_LINEA (24) del firmware menos el '\0'
VALID_FIELDS = {f'{g}.{a}' for g in ('linear', 'angular') for a in 'xyz'}
SOURCES = ('central', 'look_angles', 'twist')
DEFAULT_TOPIC_IN = {
    'central': '/hw/goto',
    'look_angles': '/satelite/look_angles',
    'twist': '/hw/goto',
}


def _fmt(value):
    """Decimal fijo con punto, sin notacion cientifica y sin '-0.00'."""
    text = f'{value:.2f}'
    return '0.00' if text == '-0.00' else text


def format_goto(az, el):
    """Comando G para el firmware. Siempre decimal fijo (sin notacion cientifica)."""
    return f'G{_fmt(az)},{_fmt(el)}'


def get_field(twist, path):
    obj = twist
    for part in path.split('.'):
        obj = getattr(obj, part)
    return float(obj)


class SerialBridge(Node):
    def __init__(self):
        super().__init__('serial_bridge')

        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baud', 9600)
        self.declare_parameter('source', 'central')        # 'central' | 'look_angles' | 'twist'
        self.declare_parameter('topic_in', '')             # '' = segun source
        self.declare_parameter('topic_cmd', '/hw/cmd')
        self.declare_parameter('topic_rx', '/hw/rx')
        self.declare_parameter('min_elevation_deg', -90.0)  # -90 = sin filtro
        # Solo para source:=twist
        self.declare_parameter('stamped', False)
        self.declare_parameter('az_field', 'angular.z')
        self.declare_parameter('el_field', 'angular.y')
        self.declare_parameter('units', 'deg')
        # Envio al PIC
        self.declare_parameter('min_period_s', 0.1)
        self.declare_parameter('deadband_deg', 0.05)
        self.declare_parameter('reconnect_s', 2.0)
        # Robustez de la UART
        self.declare_parameter('settle_s', 1.5)          # espera tras abrir el puerto (el PIC puede reiniciarse)
        self.declare_parameter('cmd_gap_s', 0.06)        # pausa minima entre lineas (el firmware cierra a los 50 ms)
        self.declare_parameter('resend_s', 2.0)          # reenvia el G vigente cada N s (0 = nunca)
        self.declare_parameter('target_timeout_s', 1.5)  # sin /hw/goto por N s => se olvida el objetivo

        p = self.get_parameter
        self.port = p('port').value
        self.baud = int(p('baud').value)
        self.source = p('source').value
        self.min_el = float(p('min_elevation_deg').value)
        self.stamped = bool(p('stamped').value)
        self.az_field = p('az_field').value
        self.el_field = p('el_field').value
        self.units = p('units').value
        self.deadband = float(p('deadband_deg').value)
        self.min_period = float(p('min_period_s').value)
        self.settle_s = float(p('settle_s').value)
        self.cmd_gap = float(p('cmd_gap_s').value)
        self.resend_s = float(p('resend_s').value)
        self.target_timeout = float(p('target_timeout_s').value)

        if self.source not in SOURCES:
            raise ValueError(f'source debe ser uno de {SOURCES}')
        for f in (self.az_field, self.el_field):
            if f not in VALID_FIELDS:
                raise ValueError(f'Campo invalido "{f}". Usa uno de: {sorted(VALID_FIELDS)}')
        if self.units not in ('deg', 'rad'):
            raise ValueError('units debe ser "deg" o "rad"')
        topic_in = p('topic_in').value or DEFAULT_TOPIC_IN[self.source]
        topic_cmd = p('topic_cmd').value
        topic_rx = p('topic_rx').value

        self.ser = None
        self.buf = b''
        self.target = None         # (az, el) vigente, mas reciente recibido por ROS
        self.t_target = 0.0        # instante en que llego
        self.last_sent = None      # (az, el) ultimo G enviado al PIC
        self.t_goto = 0.0          # instante del ultimo G enviado
        self.outbox = deque(maxlen=32)   # comandos S/Z/X/P/I/D pendientes de salir
        self.ready_at = 0.0        # no se escribe antes de este instante
        self.t_tx = 0.0            # instante de la ultima linea escrita
        self.rx_count = 0

        if self.source == 'central':
            self.create_subscription(Twist, topic_in, self.on_goto, 10)
        elif self.source == 'look_angles':
            self.create_subscription(Float64MultiArray, topic_in, self.on_look_angles, 10)
        else:
            twist_type = TwistStamped if self.stamped else Twist
            self.create_subscription(twist_type, topic_in, self.on_twist, 10)
        self.create_subscription(String, topic_cmd, self.on_cmd, 10)
        self.pub_rx = self.create_publisher(String, topic_rx, 50)

        self.create_timer(0.01, self.read_serial)
        self.create_timer(0.02, self.tx_tick)
        self.create_timer(float(p('reconnect_s').value), self.ensure_open)
        self.ensure_open()

        self.get_logger().info(
            f'Puente listo: {self.port}@{self.baud} | '
            f'{topic_in} ({self.source}) -> G | '
            f'{topic_cmd} -> serial | serial -> {topic_rx}')

    # ---------- Serial ----------
    def ensure_open(self):
        if self.ser is not None and self.ser.is_open:
            return
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0, write_timeout=0.5)
            self.buf = b''
            self.last_sent = None   # tras reconectar se reenvia el objetivo actual
            # Al abrir el puerto el adaptador puede reiniciar el PIC: no se escribe
            # hasta que haya arrancado, si no el primer comando se pierde.
            self.ready_at = time.monotonic() + self.settle_s
            self.get_logger().info(
                f'Puerto {self.port} abierto (esperando {self.settle_s:.1f} s antes de enviar)')
        except (serial.SerialException, OSError) as e:
            self.ser = None
            self.get_logger().warning(f'No se pudo abrir {self.port}: {e}',
                                   throttle_duration_sec=10.0)

    def _close(self):
        try:
            if self.ser:
                self.ser.close()
        finally:
            self.ser = None

    def send_line(self, text):
        """Escribe una linea completa en UNA sola escritura (el firmware cierra la
        linea si pasan 50 ms sin recibir nada). Solo la llama tx_tick."""
        text = text.strip()
        if not text:
            return False
        if len(text) > MAX_LINE:
            self.get_logger().warning(
                f'Comando demasiado largo ({len(text)}>{MAX_LINE}): "{text}"')
            return False
        if self.ser is None or not self.ser.is_open:
            self.get_logger().warning('Serial cerrado, comando descartado',
                                      throttle_duration_sec=5.0)
            return False
        try:
            self.ser.write((text + '\n').encode('ascii', errors='ignore'))
        except (serial.SerialException, OSError) as e:
            self.get_logger().error(f'Error escribiendo serial: {e}')
            self._close()
            return False
        self.t_tx = time.monotonic()
        self.get_logger().info(f'-> PIC: {text}')
        return True

    def read_serial(self):
        if self.ser is None or not self.ser.is_open:
            return
        try:
            data = self.ser.read(self.ser.in_waiting or 1)
        except (serial.SerialException, OSError) as e:
            self.get_logger().error(f'Error leyendo serial: {e}')
            self._close()
            return
        if not data:
            return
        self.buf += data
        while b'\n' in self.buf:
            raw, self.buf = self.buf.split(b'\n', 1)
            text = raw.decode('ascii', errors='ignore').strip()
            if text:
                if self.rx_count == 0:
                    self.get_logger().info(f'Primera linea del PIC: "{text}"')
                self.rx_count += 1
                self.pub_rx.publish(String(data=text))
        if len(self.buf) > 4096:
            self.buf = b''

    # ---------- ROS -> PIC ----------
    def on_goto(self, msg):
        # Contrato central_node: angular.z = azimut, angular.y = elevacion (grados)
        self.set_target(float(msg.angular.z), float(msg.angular.y), units='deg')

    def on_look_angles(self, msg):
        # Contrato n2yo_connect: data = [azimut, elevacion, eclipsado] (grados)
        if len(msg.data) < 2:
            self.get_logger().warning('look_angles con menos de 2 valores, ignorado',
                                   throttle_duration_sec=5.0)
            return
        self.set_target(float(msg.data[0]), float(msg.data[1]), units='deg')

    def on_twist(self, msg):
        twist = msg.twist if self.stamped else msg
        self.set_target(get_field(twist, self.az_field),
                        get_field(twist, self.el_field), units=self.units)

    def set_target(self, az, el, units='deg'):
        if not (math.isfinite(az) and math.isfinite(el)):
            return
        if units == 'rad':
            az, el = math.degrees(az), math.degrees(el)
        if el < self.min_el:       # p. ej. satelite bajo el horizonte
            return
        self.target = (az, el)
        self.t_target = time.monotonic()

    def tx_tick(self):
        """Unico punto de escritura al PIC (cada 20 ms).

        Orden: 1) comandos S/Z/X/P/I/D en cola, 2) el G vigente cuando cambia
        (limitado por min_period_s y deadband_deg) o cada resend_s como
        refresco, para que un G perdido por el PIC no deje el modelo quieto.
        Entre dos lineas siempre pasan al menos cmd_gap_s.
        """
        now = time.monotonic()
        if self.ser is None or not self.ser.is_open or now < self.ready_at:
            return
        if now - self.t_tx < self.cmd_gap:
            return

        if self.outbox:
            self.send_line(self.outbox.popleft())
            return

        if self.target is None:
            return
        if now - self.t_target > self.target_timeout:
            self.target = None     # el central dejo de publicar (p. ej. modo stop)
            return

        az, el = self.target
        elapsed = now - self.t_goto
        if self.last_sent is None:
            changed = True
        else:
            changed = (abs(az - self.last_sent[0]) >= self.deadband or
                       abs(el - self.last_sent[1]) >= self.deadband)
        refresh = self.resend_s > 0.0 and elapsed >= self.resend_s
        if (changed and elapsed >= self.min_period) or refresh:
            if self.send_line(format_goto(az, el)):
                self.last_sent = (az, el)
                self.t_goto = now

    def on_cmd(self, msg):
        # Un comando (S, Z, X, PID...) cancela el objetivo vigente: asi un G que
        # llego justo antes de un S no vuelve a mover la antena despues de parar.
        # Y se olvida el ultimo G enviado para que, al reanudar, el objetivo se
        # reenvie aunque sea igual al anterior (el PIC pudo haber parado).
        text = msg.data.strip()
        if not text:
            return
        self.target = None
        self.last_sent = None
        self.outbox.append(text)


def main(args=None):
    rclpy.init(args=args)
    node = SerialBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

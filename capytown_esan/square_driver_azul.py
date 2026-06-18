#!/usr/bin/env python3
"""
square_driver_azul.py  -  RC-1 "La Manzana del Tambo"
Robot recorre el carril AZUL central (21 cm desde el borde del carril).

Arquitectura: timer-based (igual que square.py del paquete base).
NO usa time.sleep() ni bloqueos. Todo corre dentro del executor de rclpy.spin().

Mejoras sobre la version original:
  - Timer-based: sin time.sleep(), sin bloqueos al executor
  - Pulsos de arranque para que todas las ruedas muerdan antes del comando real
  - Drenaje de inercia: ciclos de Twist=0 antes de cada nuevo movimiento
  - Suscripcion a /odom: registra posicion inicial y calcula error de cierre al final
  - Graba ros2 bag de /odom y /cmd_vel automaticamente
  - Compatible con launch file (entry point 'square_driver_azul')
"""

import math
import os
import signal
import subprocess
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


# ===============================================================
#   PARAMETROS - AJUSTA SOLO ESTA SECCION
# ===============================================================

# LADO - longitud del lado por el centro del carril azul (m)
#   Subir -> robot avanza mas (se sale del azul hacia afuera)
#   Bajar -> robot avanza menos (se queda corto)
#   Rango recomendado: 1.30 - 1.55
LADO = 1.425

# VEL_LINEAL - velocidad en linea recta (m/s)
#   Rango recomendado: 0.10 - 0.25
VEL_LINEAL = 0.20

# VEL_ANGULAR - velocidad de giro (rad/s)
#   angular.z > 0 = izquierda (REP-105)
#   Rango recomendado: 0.30 - 0.55
VEL_ANGULAR = 0.50

# CORRECCION_GIRO - compensa patinaje en esquinas
#   1.00 = 90 grados teoricos exactos
#   Subir -> gira mas (si el robot gira MENOS de 90)
#   Bajar -> gira menos (si el robot gira MAS de 90)
#   Rango recomendado: 1.00 - 1.40
CORRECCION_GIRO = 1.32

# NUM_VUELTAS - vueltas al cuadrado (RC-1 requiere 3)
NUM_VUELTAS = 3

# FRECUENCIA - Hz del timer principal
FRECUENCIA = 20

# DRENAJE_CICLOS - ciclos de Twist=0 publicados antes de cada movimiento.
#   Disipa inercia residual del movimiento anterior.
#   Rango recomendado: 6 - 16  (a 20 Hz: 6=0.3s, 16=0.8s)
DRENAJE_CICLOS = 10

# PULSOS_ARRANQUE - ciclos a 30% de velocidad antes del comando real.
#   Garantiza que TODAS las ruedas del skid-steer arrancan sincronizadas
#   y evita el desvio inicial por ruedas que despegan tarde.
#   Rango recomendado: 3 - 8
PULSOS_ARRANQUE = 5

# GRABAR_BAG - True graba /odom y /cmd_vel en ~/rc1_bags/
GRABAR_BAG = True

CARPETA_BAG = os.path.expanduser('~/rc1_bags')

# ===============================================================
#   CALCULOS AUTOMATICOS - NO TOCAR
# ===============================================================

DT           = 1.0 / FRECUENCIA
CICLOS_RECTO = int(LADO / VEL_LINEAL * FRECUENCIA)
CICLOS_GIRO  = int((math.pi / 2.0 / VEL_ANGULAR) * CORRECCION_GIRO * FRECUENCIA)


# ===============================================================
#   ESTADOS DE LA MAQUINA DE ESTADOS
# ===============================================================

ST_ESPERA    = 'espera'       # cuenta regresiva inicial
ST_ARRANQUE  = 'arranque'     # pulsos de arranque antes del movimiento
ST_DRENAJE   = 'drenaje'      # ciclos de Twist=0 entre movimientos
ST_RECTO     = 'recto'        # avanzando en linea recta
ST_GIRO      = 'giro'         # girando 90 grados
ST_FIN       = 'fin'          # recorrido completo


class SquareDriverAzul(Node):

    def __init__(self):
        super().__init__('square_driver_azul')

        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # Suscripcion a odometria
        self.x_odom   = 0.0
        self.y_odom   = 0.0
        self.x_inicio = None
        self.y_inicio = None
        self.create_subscription(Odometry, '/odom', self._cb_odom, 10)

        # Maquina de estados
        self._estado   = ST_ESPERA
        self._ciclo    = 0        # contador dentro del estado actual
        self._vuelta   = 0        # vuelta actual (0-indexed)
        self._lado     = 0        # lado actual dentro de la vuelta (0-3)
        self._prox_est = None     # proximo estado tras drenaje/arranque

        # Bag
        self._proc_bag = None

        # Timer principal
        self.timer = self.create_timer(DT, self._tick)

        self._log_parametros()
        self.get_logger().info('Iniciando en 3 segundos...')

    # -----------------------------------------------------------
    #   CALLBACK ODOMETRIA
    # -----------------------------------------------------------

    def _cb_odom(self, msg: Odometry):
        self.x_odom = msg.pose.pose.position.x
        self.y_odom = msg.pose.pose.position.y

    # -----------------------------------------------------------
    #   TICK PRINCIPAL (timer-based, sin time.sleep)
    # -----------------------------------------------------------

    def _tick(self):

        # ---- ESPERA inicial (3 segundos) ----
        if self._estado == ST_ESPERA:
            self._ciclo += 1
            if self._ciclo >= int(3.0 * FRECUENCIA):
                # Registrar posicion inicial
                self.x_inicio = self.x_odom
                self.y_inicio = self.y_odom
                self.get_logger().info(
                    f'Posicion inicial odom: ({self.x_inicio:.4f}, {self.y_inicio:.4f}) m'
                )
                self._iniciar_bag()
                self._ciclo  = 0
                self._estado = ST_DRENAJE
                self._prox_est = ST_RECTO
                self.get_logger().info(f'>>> VUELTA 1 de {NUM_VUELTAS} | Lado 1/4 <<<')
            return

        # ---- DRENAJE: publicar Twist=0 N ciclos ----
        if self._estado == ST_DRENAJE:
            self._publicar_stop()
            self._ciclo += 1
            if self._ciclo >= DRENAJE_CICLOS:
                self._ciclo  = 0
                self._estado = ST_ARRANQUE
            return

        # ---- ARRANQUE: pulsos al 30% antes del movimiento real ----
        if self._estado == ST_ARRANQUE:
            if self._prox_est == ST_RECTO:
                msg = self._twist(VEL_LINEAL * 0.30, 0.0)
            else:
                msg = self._twist(0.0, VEL_ANGULAR * 0.30)
            self.pub.publish(msg)
            self._ciclo += 1
            if self._ciclo >= PULSOS_ARRANQUE:
                self._ciclo  = 0
                self._estado = self._prox_est
                if self._estado == ST_RECTO:
                    self.get_logger().info(
                        f'  Avanzando {LADO} m ({CICLOS_RECTO/FRECUENCIA:.1f} s)'
                    )
                else:
                    self.get_logger().info(
                        f'  Girando 90 izq ({CICLOS_GIRO/FRECUENCIA:.2f} s, x{CORRECCION_GIRO})'
                    )
            return

        # ---- RECTO ----
        if self._estado == ST_RECTO:
            self.pub.publish(self._twist(VEL_LINEAL, 0.0))
            self._ciclo += 1
            if self._ciclo >= CICLOS_RECTO:
                self._ciclo    = 0
                self._estado   = ST_DRENAJE
                self._prox_est = ST_GIRO
            return

        # ---- GIRO ----
        if self._estado == ST_GIRO:
            self.pub.publish(self._twist(0.0, VEL_ANGULAR))
            self._ciclo += 1
            if self._ciclo >= CICLOS_GIRO:
                self._ciclo = 0
                self._lado += 1

                if self._lado < 4:
                    # Siguiente lado de la misma vuelta
                    self._estado   = ST_DRENAJE
                    self._prox_est = ST_RECTO
                    self.get_logger().info(
                        f'  [Vuelta {self._vuelta+1}/{NUM_VUELTAS} | Lado {self._lado+1}/4]'
                    )
                else:
                    # Vuelta completada
                    self._lado    = 0
                    self._vuelta += 1
                    if self._vuelta < NUM_VUELTAS:
                        self._estado   = ST_DRENAJE
                        self._prox_est = ST_RECTO
                        self.get_logger().info(
                            f'>>> VUELTA {self._vuelta+1} de {NUM_VUELTAS} | Lado 1/4 <<<'
                        )
                    else:
                        self._estado = ST_FIN
            return

        # ---- FIN ----
        if self._estado == ST_FIN:
            self.timer.cancel()
            self._publicar_stop()
            self._detener_bag()
            self._calcular_error()
            self.get_logger().info('Recorrido completado.')

    # -----------------------------------------------------------
    #   HELPERS
    # -----------------------------------------------------------

    def _twist(self, vx: float, wz: float) -> Twist:
        msg = Twist()
        msg.linear.x  = vx
        msg.angular.z = wz
        return msg

    def _publicar_stop(self):
        self.pub.publish(Twist())

    # -----------------------------------------------------------
    #   BAG
    # -----------------------------------------------------------

    def _iniciar_bag(self):
        if not GRABAR_BAG:
            return
        os.makedirs(CARPETA_BAG, exist_ok=True)
        ts   = time.strftime('%Y%m%d_%H%M%S')
        ruta = os.path.join(CARPETA_BAG, f'rc1_{ts}')
        self._proc_bag = subprocess.Popen(
            ['ros2', 'bag', 'record', '-o', ruta, '/odom', '/cmd_vel'],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL
        )
        self.get_logger().info(f'Bag iniciado: {ruta}')

    def _detener_bag(self):
        if self._proc_bag is None:
            return
        try:
            self._proc_bag.send_signal(signal.SIGINT)
            self._proc_bag.wait(timeout=5)
        except Exception as e:
            self.get_logger().warn(f'Error al cerrar bag: {e}')
        self._proc_bag = None
        self.get_logger().info('Bag cerrado.')

    # -----------------------------------------------------------
    #   ERROR DE CIERRE
    # -----------------------------------------------------------

    def _calcular_error(self):
        if self.x_inicio is None:
            return
        dx   = self.x_odom - self.x_inicio
        dy   = self.y_odom - self.y_inicio
        dist = math.sqrt(dx**2 + dy**2)
        sep  = '=' * 54
        self.get_logger().info(sep)
        self.get_logger().info('RESULTADOS ODOMETRIA')
        self.get_logger().info(sep)
        self.get_logger().info(f'  Pos inicial : ({self.x_inicio:.4f}, {self.y_inicio:.4f}) m')
        self.get_logger().info(f'  Pos final   : ({self.x_odom:.4f},  {self.y_odom:.4f}) m')
        self.get_logger().info(f'  Error dx    : {dx*100:.2f} cm')
        self.get_logger().info(f'  Error dy    : {dy*100:.2f} cm')
        self.get_logger().info(f'  Error total : {dist*100:.2f} cm  (segun /odom)')
        self.get_logger().info(sep)
        self.get_logger().info('Mide con cinta metrica para el error REAL.')
        self.get_logger().info(sep)

    # -----------------------------------------------------------
    #   LOG INICIAL
    # -----------------------------------------------------------

    def _log_parametros(self):
        sep = '=' * 54
        self.get_logger().info(sep)
        self.get_logger().info('RC-1 - La Manzana del Tambo - Carril AZUL 21 cm')
        self.get_logger().info(sep)
        self.get_logger().info(f'  Lado          : {LADO} m')
        self.get_logger().info(f'  Vel lineal    : {VEL_LINEAL} m/s')
        self.get_logger().info(f'  Vel angular   : {VEL_ANGULAR} rad/s')
        self.get_logger().info(f'  Correccion    : x{CORRECCION_GIRO}')
        self.get_logger().info(f'  Ciclos recto  : {CICLOS_RECTO}  ({CICLOS_RECTO/FRECUENCIA:.2f} s)')
        self.get_logger().info(f'  Ciclos giro   : {CICLOS_GIRO}  ({CICLOS_GIRO/FRECUENCIA:.2f} s)')
        self.get_logger().info(f'  Drenaje       : {DRENAJE_CICLOS} ciclos ({DRENAJE_CICLOS/FRECUENCIA:.2f} s)')
        self.get_logger().info(f'  Pulsos arran. : {PULSOS_ARRANQUE}')
        self.get_logger().info(f'  Vueltas       : {NUM_VUELTAS}')
        self.get_logger().info(f'  Grabar bag    : {GRABAR_BAG}')
        self.get_logger().info(sep)


# ===============================================================
#   MAIN
# ===============================================================

def main(args=None):
    rclpy.init(args=args)
    node = SquareDriverAzul()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().warn('Interrumpido - frenando robot.')
        node._publicar_stop()
        node._detener_bag()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""
lane_detector.py — RC-2 Las 3 Vueltas del Jiron
CapyTown / ESAN 2026-I — Seccion B

CAMARA INTERACTIVA COMPLETA:
  - Vista original de la camara EN VIVO
  - Vista de pajaro (IPM) con los 3 centroides
  - Vista de mascaras HSV en tiempo real
  - Sliders HSV para blanco y amarillo simultaneos
  - Click en la imagen para leer el valor HSV de cualquier pixel
  - Teclas para cambiar modo, guardar, resetear
"""

import math
import os
import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32

W, H = 640, 480

# Ventanas
WIN_ORIGINAL = 'CAMARA ORIGINAL  (click = leer HSV del pixel)'
WIN_BIRD     = 'VISTA PAJARO  xW=blanco | xY=amarillo | xC=pista'
WIN_MASK_W   = 'MASCARA BLANCO'
WIN_MASK_Y   = 'MASCARA AMARILLO'
WIN_CTRL_W   = 'SLIDERS BLANCO    [s]=guardar [r]=reset [q]=cerrar'
WIN_CTRL_Y   = 'SLIDERS AMARILLO  [s]=guardar [r]=reset [q]=cerrar'


def set_display():
    if not os.environ.get('DISPLAY'):
        os.environ['DISPLAY'] = ':0'
    try:
        cv2.namedWindow('__test__', cv2.WINDOW_NORMAL)
        cv2.destroyWindow('__test__')
        return True
    except Exception:
        return False


class LaneDetector(Node):

    def __init__(self):
        super().__init__('lane_detector')

        # ── Display ──
        self.gui = set_display()
        self.get_logger().info(
            'Display OK — GUI activa' if self.gui else
            'Sin display — modo headless')

        # ── HSV Blanco ──
        self.wlo = np.array([0,   0, 160], dtype=np.uint8)
        self.whi = np.array([180, 50, 255], dtype=np.uint8)

        # ── HSV Amarillo ──
        self.ylo = np.array([15,  80,  80], dtype=np.uint8)
        self.yhi = np.array([40, 255, 255], dtype=np.uint8)

        # ── Geometría ──
        self.lane_m   = 0.21
        self.px_per_m = 600.0
        self.half_px  = (self.lane_m / 2.0) * self.px_per_m
        self.look     = 0.60
        self.min_area = 80
        self.band     = 15

        # ── IPM ──
        src = np.float32([
            [W * 0.35, H * 0.50],
            [W * 0.65, H * 0.50],
            [W * 0.90, H * 0.95],
            [W * 0.10, H * 0.95],
        ])
        dst = np.float32([
            [W * 0.20, 0],
            [W * 0.80, 0],
            [W * 0.80, H],
            [W * 0.20, H],
        ])
        self.M    = cv2.getPerspectiveTransform(src, dst)
        self.kern = np.ones((5, 5), np.uint8)

        # ── Estado del click ──
        self.click_hsv  = None   # valor HSV del pixel clickeado
        self.click_pos  = None   # posicion del click
        self.last_frame = None   # ultimo frame BGR para el click

        # ── GUI ──
        if self.gui:
            self._build_windows()

        # ── ROS2 ──
        self.bridge  = CvBridge()
        self.sub     = self.create_subscription(
            Image, '/camera/image_raw', self.on_image, 10)
        self.pub_err = self.create_publisher(Float32, '/lane_error', 10)
        self.pub_dbg = self.create_publisher(Image,   '/lane/debug_image', 1)

        self.frame = 0
        self.get_logger().info(
            '\n==============================\n'
            ' lane_detector LISTO\n'
            '  Camara : /camera/image_raw\n'
            '  Error  : /lane_error\n'
            '  Debug  : /lane/debug_image\n'
            '  Click en CAMARA ORIGINAL para leer HSV del pixel\n'
            '  [w] sliders blanco   [y] sliders amarillo\n'
            '  [s] guardar YAML     [r] resetear rangos\n'
            '  [+/-] subir/bajar velocidad look-ahead\n'
            '  [q] cerrar ventanas\n'
            '=============================='
        )

    # ══════════════════════════════════════════════════════════
    #  CONSTRUIR VENTANAS GUI
    # ══════════════════════════════════════════════════════════

    def _noop(self, _): pass

    def _build_windows(self):
        try:
            # Ventana imagen original con callback de mouse
            cv2.namedWindow(WIN_ORIGINAL, cv2.WINDOW_NORMAL)
            cv2.resizeWindow(WIN_ORIGINAL, 480, 360)
            cv2.setMouseCallback(WIN_ORIGINAL, self._on_click)

            # Ventana vista pajaro con 3 centroides
            cv2.namedWindow(WIN_BIRD, cv2.WINDOW_NORMAL)
            cv2.resizeWindow(WIN_BIRD, 480, 360)

            # Ventanas de mascaras
            cv2.namedWindow(WIN_MASK_W, cv2.WINDOW_NORMAL)
            cv2.resizeWindow(WIN_MASK_W, 320, 240)
            cv2.namedWindow(WIN_MASK_Y, cv2.WINDOW_NORMAL)
            cv2.resizeWindow(WIN_MASK_Y, 320, 240)

            # ── Sliders BLANCO ──
            cv2.namedWindow(WIN_CTRL_W, cv2.WINDOW_NORMAL)
            cv2.resizeWindow(WIN_CTRL_W, 500, 220)
            cv2.createTrackbar('H min', WIN_CTRL_W, int(self.wlo[0]), 180, self._noop)
            cv2.createTrackbar('H max', WIN_CTRL_W, int(self.whi[0]), 180, self._noop)
            cv2.createTrackbar('S min', WIN_CTRL_W, int(self.wlo[1]), 255, self._noop)
            cv2.createTrackbar('S max', WIN_CTRL_W, int(self.whi[1]), 255, self._noop)
            cv2.createTrackbar('V min', WIN_CTRL_W, int(self.wlo[2]), 255, self._noop)
            cv2.createTrackbar('V max', WIN_CTRL_W, int(self.whi[2]), 255, self._noop)

            # ── Sliders AMARILLO ──
            cv2.namedWindow(WIN_CTRL_Y, cv2.WINDOW_NORMAL)
            cv2.resizeWindow(WIN_CTRL_Y, 500, 220)
            cv2.createTrackbar('H min', WIN_CTRL_Y, int(self.ylo[0]), 180, self._noop)
            cv2.createTrackbar('H max', WIN_CTRL_Y, int(self.yhi[0]), 180, self._noop)
            cv2.createTrackbar('S min', WIN_CTRL_Y, int(self.ylo[1]), 255, self._noop)
            cv2.createTrackbar('S max', WIN_CTRL_Y, int(self.yhi[1]), 255, self._noop)
            cv2.createTrackbar('V min', WIN_CTRL_Y, int(self.ylo[2]), 255, self._noop)
            cv2.createTrackbar('V max', WIN_CTRL_Y, int(self.yhi[2]), 255, self._noop)

            self.get_logger().info('Ventanas GUI creadas correctamente')
        except Exception as e:
            self.get_logger().warn(f'No se pudo crear GUI: {e}')
            self.gui = False

    # ══════════════════════════════════════════════════════════
    #  CLICK EN LA IMAGEN → leer HSV del pixel
    # ══════════════════════════════════════════════════════════

    def _on_click(self, event, x, y, flags, param):
        """
        Al hacer click izquierdo en la imagen original:
        - Lee el valor HSV del pixel clickeado
        - Sugiere si ese pixel debería ser blanco o amarillo
        - Muestra los valores en consola para ajustar sliders
        """
        if event == cv2.EVENT_LBUTTONDOWN and self.last_frame is not None:
            # Escalar coordenadas (la ventana puede tener otro tamaño)
            h_win = cv2.getWindowImageRect(WIN_ORIGINAL)
            if h_win[2] > 0 and h_win[3] > 0:
                sx = W / h_win[2]
                sy = H / h_win[3]
                x = int(x * sx)
                y = int(y * sy)
            x = max(0, min(W - 1, x))
            y = max(0, min(H - 1, y))

            bgr = self.last_frame[y, x]
            hsv_px = cv2.cvtColor(
                np.uint8([[bgr]]), cv2.COLOR_BGR2HSV)[0][0]

            self.click_pos = (x, y)
            self.click_hsv = hsv_px

            h, s, v = int(hsv_px[0]), int(hsv_px[1]), int(hsv_px[2])

            # Detectar automáticamente si es blanco o amarillo
            if s < 60 and v > 150:
                sugerencia = 'BLANCO  → ajusta sliders BLANCO'
                color_s    = 'BLANCO'
            elif 10 <= h <= 45 and s > 60:
                sugerencia = 'AMARILLO → ajusta sliders AMARILLO'
                color_s    = 'AMARILLO'
            else:
                sugerencia = 'Otro color (piso, sombra, etc.)'
                color_s    = 'OTRO'

            self.get_logger().info(
                f'\n--- CLICK en ({x},{y}) ---\n'
                f'  BGR = {bgr.tolist()}\n'
                f'  HSV = H:{h}  S:{s}  V:{v}\n'
                f'  Sugerencia: {sugerencia}\n'
                f'  Para capturar este color en la mascara:\n'
                f'    H: {max(0,h-10)} - {min(180,h+10)}\n'
                f'    S: {max(0,s-20)} - {min(255,s+20)}\n'
                f'    V: {max(0,v-20)} - {min(255,v+20)}\n'
                f'  Mueve los sliders de {color_s} a esos valores.'
            )

        elif event == cv2.EVENT_RBUTTONDOWN:
            # Click derecho → limpiar info del click
            self.click_hsv = None
            self.click_pos = None

    # ══════════════════════════════════════════════════════════
    #  LEER SLIDERS
    # ══════════════════════════════════════════════════════════

    def _read_sliders(self):
        try:
            wlo = np.array([cv2.getTrackbarPos('H min', WIN_CTRL_W),
                            cv2.getTrackbarPos('S min', WIN_CTRL_W),
                            cv2.getTrackbarPos('V min', WIN_CTRL_W)], dtype=np.uint8)
            whi = np.array([cv2.getTrackbarPos('H max', WIN_CTRL_W),
                            cv2.getTrackbarPos('S max', WIN_CTRL_W),
                            cv2.getTrackbarPos('V max', WIN_CTRL_W)], dtype=np.uint8)
            ylo = np.array([cv2.getTrackbarPos('H min', WIN_CTRL_Y),
                            cv2.getTrackbarPos('S min', WIN_CTRL_Y),
                            cv2.getTrackbarPos('V min', WIN_CTRL_Y)], dtype=np.uint8)
            yhi = np.array([cv2.getTrackbarPos('H max', WIN_CTRL_Y),
                            cv2.getTrackbarPos('S max', WIN_CTRL_Y),
                            cv2.getTrackbarPos('V max', WIN_CTRL_Y)], dtype=np.uint8)
            self.wlo, self.whi = wlo, whi
            self.ylo, self.yhi = ylo, yhi
        except Exception:
            pass

    def _set_slider_w(self, lo, hi):
        try:
            cv2.setTrackbarPos('H min', WIN_CTRL_W, int(lo[0]))
            cv2.setTrackbarPos('H max', WIN_CTRL_W, int(hi[0]))
            cv2.setTrackbarPos('S min', WIN_CTRL_W, int(lo[1]))
            cv2.setTrackbarPos('S max', WIN_CTRL_W, int(hi[1]))
            cv2.setTrackbarPos('V min', WIN_CTRL_W, int(lo[2]))
            cv2.setTrackbarPos('V max', WIN_CTRL_W, int(hi[2]))
        except Exception:
            pass

    def _set_slider_y(self, lo, hi):
        try:
            cv2.setTrackbarPos('H min', WIN_CTRL_Y, int(lo[0]))
            cv2.setTrackbarPos('H max', WIN_CTRL_Y, int(hi[0]))
            cv2.setTrackbarPos('S min', WIN_CTRL_Y, int(lo[1]))
            cv2.setTrackbarPos('S max', WIN_CTRL_Y, int(hi[1]))
            cv2.setTrackbarPos('V min', WIN_CTRL_Y, int(lo[2]))
            cv2.setTrackbarPos('V max', WIN_CTRL_Y, int(hi[2]))
        except Exception:
            pass

    # ══════════════════════════════════════════════════════════
    #  GUARDAR YAML
    # ══════════════════════════════════════════════════════════

    def _save_yaml(self):
        path = '/root/yahboomcar_ws/src/capytown_esan_pkg/config/hsv_params.yaml'
        txt = (
            f"# HSV calibrado — RC-2 CapyTown ESAN 2026-I\n"
            f"lane_detector:\n  ros__parameters:\n"
            f"    white_h_min:  {int(self.wlo[0])}\n"
            f"    white_h_max:  {int(self.whi[0])}\n"
            f"    white_s_min:  {int(self.wlo[1])}\n"
            f"    white_s_max:  {int(self.whi[1])}\n"
            f"    white_v_min:  {int(self.wlo[2])}\n"
            f"    white_v_max:  {int(self.whi[2])}\n"
            f"    yellow_h_min: {int(self.ylo[0])}\n"
            f"    yellow_h_max: {int(self.yhi[0])}\n"
            f"    yellow_s_min: {int(self.ylo[1])}\n"
            f"    yellow_s_max: {int(self.yhi[1])}\n"
            f"    yellow_v_min: {int(self.ylo[2])}\n"
            f"    yellow_v_max: {int(self.yhi[2])}\n"
        )
        try:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, 'w') as f:
                f.write(txt)
            self.get_logger().info(
                f'GUARDADO: {path}\n'
                f'  Blanco   lo={self.wlo.tolist()} hi={self.whi.tolist()}\n'
                f'  Amarillo lo={self.ylo.tolist()} hi={self.yhi.tolist()}')
        except Exception as e:
            self.get_logger().warn(f'No se pudo guardar: {e}')

    # ══════════════════════════════════════════════════════════
    #  MANEJAR TECLAS
    # ══════════════════════════════════════════════════════════

    def _handle_keys(self):
        if not self.gui:
            return
        try:
            k = cv2.waitKey(1) & 0xFF
            if k == ord('s'):
                self._save_yaml()
            elif k == ord('r'):
                # Resetear a valores por defecto
                self.wlo = np.array([0,   0, 160], dtype=np.uint8)
                self.whi = np.array([180, 50, 255], dtype=np.uint8)
                self.ylo = np.array([15,  80,  80], dtype=np.uint8)
                self.yhi = np.array([40, 255, 255], dtype=np.uint8)
                self._set_slider_w(self.wlo, self.whi)
                self._set_slider_y(self.ylo, self.yhi)
                self.get_logger().info('Rangos HSV reseteados a valores por defecto')
            elif k == ord('+'):
                self.look = min(0.95, self.look + 0.05)
                self.get_logger().info(f'look_ahead = {self.look:.2f}')
            elif k == ord('-'):
                self.look = max(0.10, self.look - 0.05)
                self.get_logger().info(f'look_ahead = {self.look:.2f}')
            elif k in (ord('q'), 27):
                cv2.destroyAllWindows()
                self.gui = False
        except Exception:
            pass

    # ══════════════════════════════════════════════════════════
    #  CALLBACK PRINCIPAL
    # ══════════════════════════════════════════════════════════

    def on_image(self, msg):
        self.frame += 1

        # Leer sliders en vivo
        if self.gui:
            self._read_sliders()

        # 1. ROS → OpenCV
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().warn(f'cv_bridge: {e}')
            return

        bgr = cv2.resize(bgr, (W, H))
        self.last_frame = bgr.copy()   # para callback de click

        # 2. IPM
        bird = cv2.warpPerspective(bgr, self.M, (W, H))

        # 3. HSV
        hsv = cv2.cvtColor(bird, cv2.COLOR_BGR2HSV)

        # 4. Mascaras
        mw = cv2.inRange(hsv, self.wlo, self.whi)
        my = cv2.inRange(hsv, self.ylo, self.yhi)

        # 5. Morfologia
        mw = cv2.morphologyEx(mw, cv2.MORPH_OPEN,   self.kern)
        mw = cv2.morphologyEx(mw, cv2.MORPH_DILATE, self.kern)
        my = cv2.morphologyEx(my, cv2.MORPH_OPEN,   self.kern)
        my = cv2.morphologyEx(my, cv2.MORPH_DILATE, self.kern)

        # 6. Banda look-ahead
        row = int(self.look * H)
        row = max(self.band, min(H - self.band - 1, row))
        bw  = mw[row - self.band: row + self.band, :]
        by  = my[row - self.band: row + self.band, :]

        # ── 3 CENTROIDES ──
        xW = self.centroid(bw)
        xY = self.centroid(by)

        if xW is not None and xY is not None:
            xC, mode = (xW + xY) / 2.0, 'AB'
        elif xY is not None:
            xC, mode = xY + self.half_px, 'Y'
        elif xW is not None:
            xC, mode = xW - self.half_px, 'W'
        else:
            xC, mode = None, 'NaN'

        error_m = (xC - W / 2.0) / self.px_per_m if xC is not None else float('nan')

        # Publicar error
        out = Float32()
        out.data = error_m
        self.pub_err.publish(out)

        # Log cada 30 frames
        if self.frame % 30 == 0:
            if math.isnan(error_m):
                self.get_logger().warn(f'[f{self.frame}] NaN — FRENADO')
            else:
                self.get_logger().info(
                    f'[f{self.frame}] {mode} '
                    f'xW={int(xW) if xW else "---"} '
                    f'xY={int(xY) if xY else "---"} '
                    f'xC={xC:.0f} err={error_m:+.4f}m')

        # ── MOSTRAR VENTANAS ──
        if self.gui:
            try:
                # Imagen original con info del click
                orig = self._draw_original(bgr, row)
                cv2.imshow(WIN_ORIGINAL, orig)

                # Vista pajaro con 3 centroides
                bird_dbg = self._draw_bird(bird, row, xW, xY, xC,
                                           error_m, mode, mw, my)
                cv2.imshow(WIN_BIRD, bird_dbg)

                # Mascaras en color
                cv2.imshow(WIN_MASK_W, self._draw_mask(mw, 'BLANCO',   row,
                                                        self.wlo, self.whi,
                                                        (255, 255, 255)))
                cv2.imshow(WIN_MASK_Y, self._draw_mask(my, 'AMARILLO', row,
                                                        self.ylo, self.yhi,
                                                        (0, 255, 255)))
            except Exception as e:
                self.get_logger().warn(f'imshow: {e}')
                self.gui = False

        # Publicar debug ROS
        try:
            dbg_ros = self._draw_bird(bird, row, xW, xY, xC,
                                      error_m, mode, mw, my)
            dm        = self.bridge.cv2_to_imgmsg(dbg_ros, encoding='bgr8')
            dm.header = msg.header
            self.pub_dbg.publish(dm)
        except Exception:
            pass

        self._handle_keys()

    # ══════════════════════════════════════════════════════════
    #  CENTROIDE
    # ══════════════════════════════════════════════════════════

    def centroid(self, mask):
        M = cv2.moments(mask, binaryImage=True)
        if M['m00'] < self.min_area:
            return None
        return M['m10'] / M['m00']

    # ══════════════════════════════════════════════════════════
    #  DIBUJAR IMAGEN ORIGINAL
    # ══════════════════════════════════════════════════════════

    def _draw_original(self, bgr, row):
        img = bgr.copy()

        # Trapecio IPM en la imagen original
        src_pts = np.array([
            [int(W * 0.35), int(H * 0.50)],
            [int(W * 0.65), int(H * 0.50)],
            [int(W * 0.90), int(H * 0.95)],
            [int(W * 0.10), int(H * 0.95)],
        ])
        cv2.polylines(img, [src_pts], True, (0, 255, 255), 2)
        cv2.putText(img, 'ZONA IPM', (int(W * 0.38), int(H * 0.48)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 1)

        # Info del pixel clickeado
        if self.click_pos and self.click_hsv is not None:
            cx, cy = self.click_pos
            h, s, v = int(self.click_hsv[0]), int(self.click_hsv[1]), int(self.click_hsv[2])
            cv2.drawMarker(img, (cx, cy), (0, 0, 255),
                           cv2.MARKER_CROSS, 20, 2)
            # Caja de info
            cv2.rectangle(img, (cx - 5, cy - 70), (cx + 200, cy - 10),
                          (20, 20, 20), -1)
            cv2.putText(img, f'H:{h} S:{s} V:{v}',
                        (cx, cy - 50), cv2.FONT_HERSHEY_SIMPLEX,
                        0.55, (0, 255, 0), 1)
            if s < 60 and v > 150:
                label, col = 'BLANCO', (255, 255, 255)
            elif 10 <= h <= 45 and s > 60:
                label, col = 'AMARILLO', (0, 255, 255)
            else:
                label, col = 'OTRO', (128, 128, 128)
            cv2.putText(img, label, (cx, cy - 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.65, col, 2)

        # Instrucciones
        cv2.rectangle(img, (0, 0), (W, 28), (20, 20, 20), -1)
        cv2.putText(img, 'Click izq = leer HSV  |  Click der = limpiar  |  [s]=guardar  [r]=reset',
                    (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (180, 180, 180), 1)

        # Barra inferior con rangos actuales
        cv2.rectangle(img, (0, H - 42), (W, H), (20, 20, 20), -1)
        cv2.putText(img,
                    f'BLANCO   H:{self.wlo[0]}-{self.whi[0]}'
                    f'  S:{self.wlo[1]}-{self.whi[1]}'
                    f'  V:{self.wlo[2]}-{self.whi[2]}',
                    (6, H - 26), cv2.FONT_HERSHEY_SIMPLEX,
                    0.42, (200, 200, 255), 1)
        cv2.putText(img,
                    f'AMARILLO H:{self.ylo[0]}-{self.yhi[0]}'
                    f'  S:{self.ylo[1]}-{self.yhi[1]}'
                    f'  V:{self.ylo[2]}-{self.yhi[2]}',
                    (6, H - 8), cv2.FONT_HERSHEY_SIMPLEX,
                    0.42, (0, 220, 220), 1)
        return img

    # ══════════════════════════════════════════════════════════
    #  DIBUJAR VISTA PAJARO CON 3 CENTROIDES
    # ══════════════════════════════════════════════════════════

    def _draw_bird(self, bird, row, xW, xY, xC,
                   error_m, mode, mw, my):
        dbg = bird.copy()

        ov = dbg.copy()
        ov[mw > 0] = (220, 220, 255)
        ov[my > 0] = (0, 220, 220)
        cv2.addWeighted(ov, 0.45, dbg, 0.55, 0, dbg)

        # Banda
        cv2.line(dbg, (0, row - self.band), (W, row - self.band), (0, 140, 0), 1)
        cv2.line(dbg, (0, row),             (W, row),             (0, 255, 0), 2)
        cv2.line(dbg, (0, row + self.band), (W, row + self.band), (0, 140, 0), 1)

        # Centro ideal
        cv2.line(dbg, (W // 2, 0), (W // 2, H), (255, 100, 0), 2)

        # CENTROIDE 1 — BLANCO
        if xW is not None:
            px = int(xW)
            for yy in range(0, H, 14):
                cv2.circle(dbg, (px, yy), 1, (200, 200, 200), -1)
            cv2.circle(dbg, (px, row), 12, (0,   0,   0),  -1)
            cv2.circle(dbg, (px, row), 10, (255, 255, 255), -1)
            cv2.circle(dbg, (px, row), 10, (120, 120, 120),  2)
            cv2.putText(dbg, 'xW', (px + 13, row - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 2)

        # CENTROIDE 2 — AMARILLO
        if xY is not None:
            px = int(xY)
            for yy in range(0, H, 14):
                cv2.circle(dbg, (px, yy), 1, (0, 180, 180), -1)
            cv2.circle(dbg, (px, row), 12, (0,   0,   0),  -1)
            cv2.circle(dbg, (px, row), 10, (0, 255, 255),   -1)
            cv2.circle(dbg, (px, row), 10, (0, 150, 150),    2)
            cv2.putText(dbg, 'xY', (px + 13, row - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 255), 2)

        # CENTROIDE 3 — CENTRO PISTA
        if xC is not None:
            px = int(xC)
            if xW is not None:
                cv2.line(dbg, (int(xW), row), (px, row), (150, 150, 150), 1)
            if xY is not None:
                cv2.line(dbg, (int(xY), row), (px, row), (150, 150, 150), 1)
            cv2.circle(dbg, (px, row), 15, (0,   0,   0),  -1)
            cv2.circle(dbg, (px, row), 13, (0, 210,   0),  -1)
            cv2.circle(dbg, (px, row), 13, (0, 255,   0),   2)
            cv2.putText(dbg, 'xC', (px + 16, row + 7),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.75, (0, 255, 0), 2)
            if abs(px - W // 2) > 5:
                cv2.arrowedLine(dbg, (px, row - 24), (W // 2, row - 24),
                                (0, 0, 255), 2, tipLength=0.2)

        # Barra info
        cv2.rectangle(dbg, (0, 0), (W, 35), (20, 20, 20), -1)
        if math.isnan(error_m):
            txt   = f'{mode}  xW=---  xY=---  xC=---  FRENADO'
            color = (0, 0, 255)
        else:
            txt = (f'{mode}  '
                   f'xW={int(xW) if xW else "---"}  '
                   f'xY={int(xY) if xY else "---"}  '
                   f'xC={int(xC)}  '
                   f'err={error_m:+.3f}m')
            color = (0, 255, 0) if abs(error_m) < 0.03 else (0, 165, 255)
        cv2.putText(dbg, txt, (6, 24),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.52, color, 1)

        # Leyenda inferior
        cv2.rectangle(dbg, (0, H - 28), (W, H), (20, 20, 20), -1)
        cv2.circle(dbg, (18,  H - 14), 7, (255, 255, 255), -1)
        cv2.putText(dbg, 'xW', (30,  H - 9), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255,255,255), 1)
        cv2.circle(dbg, (70,  H - 14), 7, (0, 255, 255),   -1)
        cv2.putText(dbg, 'xY', (82,  H - 9), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0,255,255),   1)
        cv2.circle(dbg, (120, H - 14), 7, (0, 210, 0),     -1)
        cv2.putText(dbg, 'xC', (132, H - 9), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0,255,0),     1)
        cv2.putText(dbg, f'look={self.look:.2f}  [+/-]',
                    (200, H - 9), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (180, 180, 180), 1)
        return dbg

    # ══════════════════════════════════════════════════════════
    #  DIBUJAR MASCARA
    # ══════════════════════════════════════════════════════════

    def _draw_mask(self, mask, nombre, row, lo, hi, color_rgb):
        # Convertir mascara BW a BGR con color
        bgr_mask = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
        bgr_mask[mask > 0] = color_rgb

        # Banda
        cv2.line(bgr_mask, (0, row), (W, row), (0, 255, 0), 2)

        # Info de rangos
        cv2.rectangle(bgr_mask, (0, 0), (W, 32), (20, 20, 20), -1)
        cv2.putText(bgr_mask,
                    f'{nombre}  H:{lo[0]}-{hi[0]} S:{lo[1]}-{hi[1]} V:{lo[2]}-{hi[2]}',
                    (6, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.48, color_rgb, 1)

        # Contar pixeles activos
        total = int(np.sum(mask > 0))
        cv2.putText(bgr_mask, f'pixeles activos: {total}',
                    (6, H - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                    (0, 255, 0) if total > 200 else (0, 0, 255), 1)
        return bgr_mask


# ──────────────────────────────────────────────────────────────
def main(args=None):
    rclpy.init(args=args)
    node = LaneDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().warn('Interrumpido.')
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

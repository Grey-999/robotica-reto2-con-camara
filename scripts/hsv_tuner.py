#!/usr/bin/env python3
"""
hsv_tuner.py  —  Calibrador interactivo de rangos HSV (CapyTown / ESAN 2026-I)

Abre la cámara (o imagen/video) y muestra dos ventanas:
  • "Original + mask" — imagen original con la máscara superpuesta en verde
  • "Vista pájaro + mask" — vista pájaro con la máscara superpuesta
  • "HSV Tuner" — sliders para ajustar los 6 umbrales (lo/hi de H, S, V)

Teclas:
  [w] — modo BLANCO   → ajusta umbrales para la línea blanca
  [y] — modo AMARILLO → ajusta umbrales para el eje amarillo
  [s] — guarda config/hsv_params.yaml con los valores actuales
  [q] o ESC — salir

Uso:
  python3 hsv_tuner.py                    # cámara 0 (default)
  python3 hsv_tuner.py --source 1         # cámara 1
  python3 hsv_tuner.py --source pista.jpg
  python3 hsv_tuner.py --source pista.mp4 --out mis_params.yaml

El archivo de salida tiene el mismo formato que config/hsv_params.yaml
y puede copiarse directamente al paquete ROS2.
"""

import argparse
import os
import cv2
import numpy as np


# ---- IPM por defecto (igual que lane_detector.py) ----
IPM_SRC_NORM = [
    (0.3563, 0.0917),
    (0.6687, 0.0917),
    (0.8125, 0.7542),
    (0.1406, 0.7604),
]
IPM_DST_MARGIN = 0.30
WARP_W, WARP_H = 640, 480


def build_ipm(w, h):
    src = np.float32([[n[0] * w, n[1] * h] for n in IPM_SRC_NORM])
    dst = np.float32([
        [IPM_DST_MARGIN * w,         0],
        [(1 - IPM_DST_MARGIN) * w,   0],
        [(1 - IPM_DST_MARGIN) * w,   h],
        [IPM_DST_MARGIN * w,         h],
    ])
    return cv2.getPerspectiveTransform(src, dst)


def nothing(_):
    pass


def create_sliders(win, mode, state):
    lo, hi = state[mode]['lo'], state[mode]['hi']
    cv2.createTrackbar('H min', win, lo[0], 180, nothing)
    cv2.createTrackbar('H max', win, hi[0], 180, nothing)
    cv2.createTrackbar('S min', win, lo[1], 255, nothing)
    cv2.createTrackbar('S max', win, hi[1], 255, nothing)
    cv2.createTrackbar('V min', win, lo[2], 255, nothing)
    cv2.createTrackbar('V max', win, hi[2], 255, nothing)


def read_sliders(win):
    h_min = cv2.getTrackbarPos('H min', win)
    h_max = cv2.getTrackbarPos('H max', win)
    s_min = cv2.getTrackbarPos('S min', win)
    s_max = cv2.getTrackbarPos('S max', win)
    v_min = cv2.getTrackbarPos('V min', win)
    v_max = cv2.getTrackbarPos('V max', win)
    return np.array([h_min, s_min, v_min]), np.array([h_max, s_max, v_max])


def update_sliders(win, lo, hi):
    cv2.setTrackbarPos('H min', win, int(lo[0]))
    cv2.setTrackbarPos('H max', win, int(hi[0]))
    cv2.setTrackbarPos('S min', win, int(lo[1]))
    cv2.setTrackbarPos('S max', win, int(hi[1]))
    cv2.setTrackbarPos('V min', win, int(lo[2]))
    cv2.setTrackbarPos('V max', win, int(hi[2]))


def save_yaml(path, state):
    w = state['white']
    y = state['yellow']
    content = f"""# CapyTown — Rangos HSV calibrados con hsv_tuner.py
# ESAN 2026-I · Sección B
lane_detector:
  ros__parameters:
    # Blanco — borde derecho del carril
    white_h_min: {int(w['lo'][0])}
    white_h_max: {int(w['hi'][0])}
    white_s_min: {int(w['lo'][1])}
    white_s_max: {int(w['hi'][1])}
    white_v_min: {int(w['lo'][2])}
    white_v_max: {int(w['hi'][2])}
    # Amarillo — eje central discontinuo
    yellow_h_min: {int(y['lo'][0])}
    yellow_h_max: {int(y['hi'][0])}
    yellow_s_min: {int(y['lo'][1])}
    yellow_s_max: {int(y['hi'][1])}
    yellow_v_min: {int(y['lo'][2])}
    yellow_v_max: {int(y['hi'][2])}
    # Geometria / IPM
    min_area: 150
    lane_width_m: 0.21
    px_per_meter: 600.0
    look_ahead_row: 0.6
    publish_debug: true
"""
    os.makedirs(os.path.dirname(path) if os.path.dirname(path) else '.', exist_ok=True)
    with open(path, 'w') as f:
        f.write(content)
    print(f'[hsv_tuner] Guardado en {path}')
    print(f'  Blanco   lo={w["lo"].tolist()} hi={w["hi"].tolist()}')
    print(f'  Amarillo lo={y["lo"].tolist()} hi={y["hi"].tolist()}')


def main():
    ap = argparse.ArgumentParser(description='Calibrador HSV interactivo (CapyTown)')
    ap.add_argument('--source', default='0', help='índice de cámara, imagen o video')
    ap.add_argument('--out', default='config/hsv_params.yaml',
                    help='archivo YAML de salida')
    args = ap.parse_args()

    # Estado con valores iniciales razonables
    state = {
        'white':  {'lo': np.array([0,   0, 180]), 'hi': np.array([180, 30, 255])},
        'yellow': {'lo': np.array([20, 100, 100]), 'hi': np.array([35, 255, 255])},
    }
    mode = 'white'

    # Abrir fuente de video
    static = None
    if args.source.isdigit():
        cap = cv2.VideoCapture(int(args.source))
    else:
        img = cv2.imread(args.source)
        if img is not None:
            static = img
            cap = None
        else:
            cap = cv2.VideoCapture(args.source)

    M = build_ipm(WARP_W, WARP_H)
    kernel = np.ones((3, 3), np.uint8)

    # Ventanas
    WIN_CTRL = 'HSV Tuner (w=blanco / y=amarillo / s=guardar / q=salir)'
    WIN_VIEW  = 'Vista pájaro + máscara'
    cv2.namedWindow(WIN_CTRL)
    cv2.namedWindow(WIN_VIEW)
    create_sliders(WIN_CTRL, mode, state)

    print('[hsv_tuner] Iniciado.')
    print('  [w] modo BLANCO   [y] modo AMARILLO')
    print('  [s] guardar YAML  [q] salir')
    print(f'  Modo actual: {mode.upper()}')

    while True:
        # Capturar frame
        if static is not None:
            frame = static.copy()
        elif cap is not None:
            ok, frame = cap.read()
            if not ok:
                cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                continue
        else:
            break

        frame = cv2.resize(frame, (WARP_W, WARP_H))
        warp  = cv2.warpPerspective(frame, M, (WARP_W, WARP_H))
        hsv   = cv2.cvtColor(warp, cv2.COLOR_BGR2HSV)

        # Leer sliders y actualizar estado
        lo, hi = read_sliders(WIN_CTRL)
        state[mode]['lo'] = lo
        state[mode]['hi'] = hi

        # Calcular máscara del modo activo
        mask = cv2.inRange(hsv, lo, hi)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)

        # Visualizar ambas máscaras superpuestas
        overlay = warp.copy()
        overlay[mask > 0] = (0, 255, 0)  # verde = máscara activa

        # Texto de modo y valores
        color_txt = (255, 255, 255) if mode == 'white' else (0, 255, 255)
        cv2.rectangle(overlay, (0, 0), (WARP_W, 28), (40, 40, 40), -1)
        cv2.putText(overlay, f'MODO: {mode.upper()}  lo={lo.tolist()} hi={hi.tolist()}',
                    (6, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color_txt, 1)

        cv2.imshow(WIN_VIEW, overlay)

        k = cv2.waitKey(30) & 0xFF
        if k in (ord('q'), 27):
            break
        elif k == ord('w'):
            # Guardar estado actual y cambiar a blanco
            state[mode]['lo'], state[mode]['hi'] = lo, hi
            mode = 'white'
            update_sliders(WIN_CTRL, state[mode]['lo'], state[mode]['hi'])
            print(f'[hsv_tuner] Modo: BLANCO')
        elif k == ord('y'):
            state[mode]['lo'], state[mode]['hi'] = lo, hi
            mode = 'yellow'
            update_sliders(WIN_CTRL, state[mode]['lo'], state[mode]['hi'])
            print(f'[hsv_tuner] Modo: AMARILLO')
        elif k == ord('s'):
            state[mode]['lo'], state[mode]['hi'] = lo, hi
            save_yaml(args.out, state)

    if cap is not None:
        cap.release()
    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()

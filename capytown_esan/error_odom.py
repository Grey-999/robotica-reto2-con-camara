#!/usr/bin/env python3
"""
error_odom.py  -  RC-1 "La Manzana del Tambo"  (entregable)

Lee un ros2 bag con /odom, grafica la trayectoria estimada vs la ideal
del cuadrado y calcula el error de cierre al final de cada vuelta.

Uso:
    python3 error_odom.py <ruta_al_bag>
    python3 error_odom.py ~/rc1_bags/rc1_20260601_103015

Dependencias:
    pip install rosbags matplotlib numpy
"""

import sys
import math
import pathlib

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches

from rosbags.rosbag2 import Reader
from rosbags.serde import deserialize_cdr


# ---------------------------------------------------------------
#   CONFIGURACION - debe coincidir con square_driver_azul.py
# ---------------------------------------------------------------

LADO_IDEAL  = 1.425
NUM_VUELTAS = 3


# ---------------------------------------------------------------
#   LEER BAG
# ---------------------------------------------------------------

def leer_bag(ruta_bag: str):
    bag = pathlib.Path(ruta_bag)
    if not bag.exists():
        print(f'Error: no existe el bag en {ruta_bag}')
        sys.exit(1)

    tiempos, xs, ys = [], [], []

    with Reader(str(bag)) as reader:
        conexiones = [c for c in reader.connections if c.topic == '/odom']
        if not conexiones:
            print('Error: el bag no contiene /odom')
            sys.exit(1)
        for conn, timestamp, rawdata in reader.messages(connections=conexiones):
            msg = deserialize_cdr(rawdata, conn.msgtype)
            tiempos.append(timestamp * 1e-9)
            xs.append(msg.pose.pose.position.x)
            ys.append(msg.pose.pose.position.y)

    print(f'Muestras /odom leidas: {len(tiempos)}')
    return np.array(tiempos), np.array(xs), np.array(ys)


# ---------------------------------------------------------------
#   TRAYECTORIA IDEAL (antihorario)
# ---------------------------------------------------------------

def trayectoria_ideal():
    lados = [(LADO_IDEAL, 0), (0, LADO_IDEAL), (-LADO_IDEAL, 0), (0, -LADO_IDEAL)]
    puntos = [(0.0, 0.0)]
    x, y = 0.0, 0.0
    for _ in range(NUM_VUELTAS):
        for dx, dy in lados:
            x += dx; y += dy
            puntos.append((x, y))
    xi, yi = zip(*puntos)
    return np.array(xi), np.array(yi)


# ---------------------------------------------------------------
#   ERRORES DE CIERRE POR VUELTA
# ---------------------------------------------------------------

def errores_cierre(tiempos, xs, ys):
    n = len(tiempos)
    resultados = []
    for vuelta in range(NUM_VUELTAS):
        idx = min(int((vuelta + 1) * n / NUM_VUELTAS) - 1, n - 1)
        dx  = xs[idx] - xs[0]
        dy  = ys[idx] - ys[0]
        err = math.sqrt(dx**2 + dy**2)
        resultados.append({
            'vuelta': vuelta + 1,
            'x_final': xs[idx], 'y_final': ys[idx],
            'dx_cm': dx * 100, 'dy_cm': dy * 100,
            'error_cm': err * 100,
        })
    return resultados


# ---------------------------------------------------------------
#   GRAFICAR
# ---------------------------------------------------------------

def graficar(tiempos, xs, ys, x_ideal, y_ideal, errores, ruta_salida):
    fig, axes = plt.subplots(1, 2, figsize=(14, 6))
    fig.suptitle('RC-1 La Manzana del Tambo - Analisis de Odometria',
                 fontsize=13, fontweight='bold')

    ax = axes[0]
    ax.set_title('Trayectoria estimada vs ideal')
    ax.plot(x_ideal, y_ideal, 'b--', linewidth=1.5, label='Ideal')
    ax.plot(xs, ys, 'r-', linewidth=1.2, label='Odom estimada', alpha=0.85)
    ax.plot(xs[0], ys[0], 'go', markersize=8, label='Inicio')
    ax.plot(xs[-1], ys[-1], 'rs', markersize=8, label='Fin real')
    for e in errores:
        idx = min(int(e['vuelta'] * len(xs) / NUM_VUELTAS) - 1, len(xs)-1)
        ax.annotate(
            f"V{e['vuelta']}: {e['error_cm']:.1f} cm",
            xy=(xs[idx], ys[idx]),
            xytext=(xs[idx] + 0.05, ys[idx] + 0.05),
            fontsize=7, color='darkred',
            arrowprops=dict(arrowstyle='->', color='darkred', lw=0.8)
        )
    ax.set_aspect('equal')
    ax.set_xlabel('X (m)'); ax.set_ylabel('Y (m)')
    ax.legend(fontsize=8); ax.grid(True, linestyle=':', alpha=0.5)

    ax2 = axes[1]
    ax2.set_title('Error de cierre por vuelta (odom)')
    vueltas_num = [e['vuelta'] for e in errores]
    errores_cm  = [e['error_cm'] for e in errores]
    colores     = ['#2ecc71' if ec <= 5 else '#e74c3c' for ec in errores_cm]
    bars = ax2.bar(vueltas_num, errores_cm, color=colores, edgecolor='black', linewidth=0.8)
    ax2.axhline(5.0, color='orange', linestyle='--', linewidth=1.2, label='Limite bonus 5 cm')
    for bar, ec in zip(bars, errores_cm):
        ax2.text(bar.get_x() + bar.get_width()/2, bar.get_height() + 0.2,
                 f'{ec:.1f} cm', ha='center', va='bottom', fontsize=9)
    ax2.set_xlabel('Vuelta'); ax2.set_ylabel('Error de cierre odom (cm)')
    ax2.set_xticks(vueltas_num)
    ok_p  = mpatches.Patch(color='#2ecc71', label='<=5 cm (bonus)')
    mal_p = mpatches.Patch(color='#e74c3c', label='>5 cm')
    lim_l = plt.Line2D([0], [0], color='orange', linestyle='--', label='Limite 5 cm')
    ax2.legend(handles=[ok_p, mal_p, lim_l], fontsize=8)
    ax2.grid(True, axis='y', linestyle=':', alpha=0.5)

    plt.tight_layout()
    plt.savefig(ruta_salida, dpi=150, bbox_inches='tight')
    print(f'Grafico guardado: {ruta_salida}')


# ---------------------------------------------------------------
#   REPORTE TEXTO
# ---------------------------------------------------------------

def imprimir_reporte(errores):
    sep = '=' * 54
    print(sep)
    print('REPORTE ERROR DE CIERRE - RC-1 La Manzana del Tambo')
    print(sep)
    for e in errores:
        tag = '<= bonus 5 cm' if e['error_cm'] <= 5.0 else '> bonus 5 cm'
        print(f"  Vuelta {e['vuelta']}:")
        print(f"    Pos final odom : ({e['x_final']:.4f}, {e['y_final']:.4f}) m")
        print(f"    Error dx       : {e['dx_cm']:.2f} cm")
        print(f"    Error dy       : {e['dy_cm']:.2f} cm")
        print(f"    Error total    : {e['error_cm']:.2f} cm  [{tag}]")
    print(sep)
    print('NOTA: error estimado por /odom.')
    print('      El error REAL se mide con cinta metrica.')
    print(sep)


# ---------------------------------------------------------------
#   MAIN
# ---------------------------------------------------------------

def main():
    if len(sys.argv) < 2:
        print('Uso: python3 error_odom.py <ruta_al_bag>')
        sys.exit(1)

    ruta_bag = sys.argv[1]
    tiempos, xs, ys = leer_bag(ruta_bag)
    x_ideal, y_ideal = trayectoria_ideal()
    errores = errores_cierre(tiempos, xs, ys)
    imprimir_reporte(errores)

    ruta_img = str(pathlib.Path(ruta_bag).parent / 'trayectoria_rc1.png')
    graficar(tiempos, xs, ys, x_ideal, y_ideal, errores, ruta_img)


if __name__ == '__main__':
    main()

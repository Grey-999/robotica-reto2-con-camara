#!/usr/bin/env python3
"""
plot_lane_error.py  —  RC-2 "Las 3 Vueltas del Jirón"  (CapyTown / ESAN 2026-I)
Prof. Marks Calderón Niquin  ·  Sección B

ENTREGABLE: genera lane_error_rc2.png desde un ros2 bag.

Uso (en el Pi5 con ROS2 Humble activo):
  source /opt/ros/humble/setup.bash
  python3 plot_lane_error.py <ruta_al_bag>

Ejemplo:
  python3 plot_lane_error.py ~/rc2_bags/rc2_bag

Salida:
  • lane_error_rc2.png  — gráfica de /lane_error vs tiempo con banda ±3 cm
  • Imprime en consola: |error| medio, |error| máximo, muestra total, NaN%

El criterio de la rúbrica es |error| medio ≤ 3 cm.
"""

import sys
import math
import pathlib

# Verificar que ROS2 está disponible
try:
    from rosbag2_py import SequentialReader, StorageOptions, ConverterOptions
    from rclpy.serialization import deserialize_message
    from std_msgs.msg import Float32
except ImportError:
    raise SystemExit(
        'ERROR: este script necesita ROS2 Humble.\n'
        'Ejecuta:  source /opt/ros/humble/setup.bash\n'
        '          python3 plot_lane_error.py <ruta_bag>'
    )

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
import numpy as np


# ============================================================
#   CONSTANTES
# ============================================================

RUBRICA_CM   = 3.0    # límite de |error| medio exigido por la rúbrica (cm)
CARRIL_CM    = 10.5   # medio carril CapyTown (21 cm / 2 = 10.5 cm)


# ============================================================
#   LECTURA DEL BAG
# ============================================================

def leer_bag(ruta: str):
    """Lee /lane_error del bag y devuelve arrays de tiempo (s) y error (m)."""
    bag_path = pathlib.Path(ruta)
    if not bag_path.exists():
        raise SystemExit(f'No existe el bag: {ruta}')

    reader = SequentialReader()
    reader.open(
        StorageOptions(uri=str(bag_path), storage_id='sqlite3'),
        ConverterOptions('', ''),
    )

    t0, tiempos, errores = None, [], []

    while reader.has_next():
        topic, data, stamp = reader.read_next()
        if topic == '/lane_error':
            if t0 is None:
                t0 = stamp
            tiempos.append((stamp - t0) * 1e-9)
            val = deserialize_message(data, Float32).data
            errores.append(val)

    if not errores:
        raise SystemExit(
            'El bag no contiene mensajes en /lane_error.\n'
            'Verifica con:  ros2 bag info ' + ruta
        )

    print(f'Muestras /lane_error leídas: {len(errores)}')
    return np.array(tiempos), np.array(errores)


# ============================================================
#   MÉTRICAS
# ============================================================

def calcular_metricas(errores: np.ndarray) -> dict:
    validos = errores[~np.isnan(errores)]
    n_nan   = len(errores) - len(validos)
    abs_err = np.abs(validos)

    medio   = float(abs_err.mean())   if len(validos) > 0 else float('nan')
    maximo  = float(abs_err.max())    if len(validos) > 0 else float('nan')
    rms     = float(np.sqrt((validos**2).mean())) if len(validos) > 0 else float('nan')

    return {
        'medio_cm':   medio  * 100,
        'maximo_cm':  maximo * 100,
        'rms_cm':     rms    * 100,
        'n_total':    len(errores),
        'n_nan':      n_nan,
        'pct_nan':    100.0 * n_nan / len(errores) if len(errores) > 0 else 0,
        'cumple':     medio <= RUBRICA_CM / 100.0,
    }


# ============================================================
#   GRÁFICA
# ============================================================

def graficar(tiempos, errores, metricas, ruta_salida):
    """Genera una figura de 2 paneles:
      Panel superior: /lane_error vs tiempo con banda verde ±3 cm.
      Panel inferior: histograma del error absoluto.
    """
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12, 7),
                                    gridspec_kw={'height_ratios': [3, 1]})
    fig.suptitle(
        'RC-2 "Las 3 Vueltas del Jirón" — Error lateral /lane_error\n'
        f'CapyTown · ESAN 2026-I · Sección B',
        fontsize=12, fontweight='bold'
    )

    # ---- Panel superior: error vs tiempo ----
    errores_cm = errores * 100.0

    ax1.plot(tiempos, errores_cm, lw=0.8, color='#C49000', label='/lane_error (cm)')
    ax1.axhline(0, ls='--', c='gray', lw=0.8)

    # Banda verde de rúbrica (±3 cm)
    ax1.axhspan(-RUBRICA_CM, RUBRICA_CM, color='green', alpha=0.08,
                label=f'Rúbrica ±{RUBRICA_CM} cm')

    # Banda roja (fuera de carril = ±medio carril)
    ax1.axhspan(-CARRIL_CM, -RUBRICA_CM, color='red', alpha=0.04)
    ax1.axhspan(RUBRICA_CM,  CARRIL_CM,  color='red', alpha=0.04,
                label=f'Fuera de rúbrica (±{CARRIL_CM} cm = borde carril)')

    # Línea de |error| medio
    color_medio = '#2ecc71' if metricas['cumple'] else '#e74c3c'
    ax1.axhline( metricas['medio_cm'], ls=':', c=color_medio, lw=1.2)
    ax1.axhline(-metricas['medio_cm'], ls=':', c=color_medio, lw=1.2,
                label=f'|error| medio = {metricas["medio_cm"]:.2f} cm '
                      f'({"CUMPLE ✓" if metricas["cumple"] else "NO cumple ✗"} rúbrica)')

    ax1.set_xlabel('Tiempo (s)', fontsize=10)
    ax1.set_ylabel('/lane_error (cm)', fontsize=10)
    ax1.set_xlim(tiempos[0], tiempos[-1])
    ax1.set_ylim(-CARRIL_CM * 1.3, CARRIL_CM * 1.3)
    ax1.legend(fontsize=8, loc='upper right')
    ax1.grid(True, linestyle=':', alpha=0.4)

    # ---- Panel inferior: histograma ----
    validos_cm = errores_cm[~np.isnan(errores_cm)]
    ax2.hist(np.abs(validos_cm), bins=40, color='#3498db', edgecolor='white',
             linewidth=0.4, density=True)
    ax2.axvline(RUBRICA_CM, c='green', ls='--', lw=1.2,
                label=f'Rúbrica {RUBRICA_CM} cm')
    ax2.axvline(metricas['medio_cm'], c=color_medio, ls='-', lw=1.5,
                label=f'Medio {metricas["medio_cm"]:.2f} cm')
    ax2.set_xlabel('|error| (cm)', fontsize=9)
    ax2.set_ylabel('Densidad', fontsize=9)
    ax2.set_xlim(0, CARRIL_CM)
    ax2.legend(fontsize=8)
    ax2.grid(True, linestyle=':', alpha=0.4)

    plt.tight_layout()
    plt.savefig(str(ruta_salida), dpi=150, bbox_inches='tight')
    print(f'Gráfica guardada: {ruta_salida}  (entregable: lane_error_s11.png)')


# ============================================================
#   REPORTE DE CONSOLA
# ============================================================

def imprimir_reporte(metricas):
    sep = '=' * 58
    print(sep)
    print('REPORTE /lane_error — RC-2 Las 3 Vueltas del Jirón')
    print(sep)
    print(f'  Muestras totales   : {metricas["n_total"]}')
    print(f'  Muestras NaN       : {metricas["n_nan"]} ({metricas["pct_nan"]:.1f}%)')
    print(f'  |error| medio      : {metricas["medio_cm"]:.2f} cm'
          f'  (rúbrica ≤ {RUBRICA_CM:.0f} cm)')
    print(f'  |error| máximo     : {metricas["maximo_cm"]:.2f} cm')
    print(f'  RMS error          : {metricas["rms_cm"]:.2f} cm')
    print()
    if metricas['cumple']:
        print(f'  ✅  CUMPLE la rúbrica de ≤ {RUBRICA_CM} cm')
    else:
        deficit = metricas['medio_cm'] - RUBRICA_CM
        print(f'  ❌  NO cumple — excede por {deficit:.2f} cm')
        print('      Consejo: subir Kp + Kd, o añadir Ki pequeño (anti-windup).')
    print(sep)
    print('  NOTA: el error NaN indica pérdida de ambas líneas.')
    print('        Si NaN > 5% revisar calibración HSV o IPM.')
    print(sep)


# ============================================================
#   MAIN
# ============================================================

def main():
    if len(sys.argv) < 2:
        print('Uso: python3 plot_lane_error.py <ruta_bag>')
        print('Ejemplo: python3 plot_lane_error.py ~/rc2_bags/rc2_bag')
        sys.exit(1)

    ruta_bag    = sys.argv[1]
    tiempos, errores = leer_bag(ruta_bag)
    metricas    = calcular_metricas(errores)
    imprimir_reporte(metricas)

    ruta_salida = pathlib.Path(ruta_bag).parent / 'lane_error_s11.png'
    graficar(tiempos, errores, metricas, ruta_salida)


if __name__ == '__main__':
    main()

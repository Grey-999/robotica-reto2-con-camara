from setuptools import setup
import os
from glob import glob

# DOCX oficial usa 'capytown_esan_pkg' como nombre del paquete ROS2.
# El directorio Python del módulo sigue siendo 'capytown_esan' (donde
# están los .py), pero el nombre que ROS2 registra (y que usan el
# launch file y los entry_points) debe ser capytown_esan_pkg.
package_name = 'capytown_esan_pkg'
python_pkg   = 'capytown_esan'   # carpeta con los nodos Python

setup(
    name=package_name,
    version='0.0.2',
    packages=[python_pkg],
    data_files=[
        # Registro del paquete (requerido por ament)
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Launch files (RC-1 y RC-2)
        (os.path.join('share', package_name, 'launch'),
            glob(os.path.join('launch', '*launch.py'))),
        # Archivos YAML de configuración (RC-2)
        (os.path.join('share', package_name, 'config'),
            glob(os.path.join('config', '*.yaml'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='capytown',
    maintainer_email='codeplaigamessac@gmail.com',
    description='CapyTown ESAN — Scripts RC-1 (cuadrado) y RC-2 (lane following)',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # ---- RC-1 ----
            'square               = capytown_esan.square:main',
            'calibrate_beff       = capytown_esan.calibrate_beff:main',
            'square_driver_azul   = capytown_esan.square_driver_azul:main',
            # ---- RC-2 ----
            'lane_detector        = capytown_esan.lane_detector:main',
            'lane_controller      = capytown_esan.lane_controller:main',
        ],
    },
)

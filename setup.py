from setuptools import find_packages, setup
from glob import glob

package_name = 'mcontrolpkg'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='burakg',
    maintainer_email='burakg@todo.todo',
    description='teleop + pico bridge',
    license='',
    entry_points={
        'console_scripts': [
            # ← Buradaki sağ taraflar dosya.adı:main ile birebir UYUMLU olmalı
            'SerialBridge=mcontrolpkg.Serial_Bridge:main',
            'Pdcontroller=mcontrolpkg.pd_controller:main',
            'Phasecontroller=mcontrolpkg.phase_controller:main',
            'F710=mcontrolpkg.F710:main',
            'F710yeni=mcontrolpkg.F710yeni:main',
            'dynamixel=mcontrolpkg.Dynamixel:main',

        ],
    },
)

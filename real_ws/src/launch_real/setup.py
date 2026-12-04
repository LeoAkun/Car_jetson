from glob import glob

from setuptools import find_packages, setup

package_name = 'launch_real'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/systemd', glob('systemd/*.service')),

    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='akun',
    maintainer_email='2370344139@qq.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'sensor_health_monitor = launch_real.sensor_health_monitor:main',
        ],
    },
)

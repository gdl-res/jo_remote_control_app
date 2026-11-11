from glob import glob

from setuptools import find_packages, setup

package_name = 'jo_sim_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='Giovanni Di Lorenzo',
    maintainer_email='giovanni.dilorenzo@phd.unipi.it',
    description='Makes jo_sim expose the real JO robot interfaces (GNSS, Bunker status, RealSense topics)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'sim_robot = jo_sim_bridge.sim_robot:main',
        ],
    },
)

from glob import glob

from setuptools import find_packages, setup

package_name = 'jo_operator'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    package_data={package_name: ['static/*']},
    include_package_data=True,
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/missions', glob('missions/*.yaml')),
        ('share/' + package_name + '/behavior_trees', glob('behavior_trees/*.xml')),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='Giovanni Di Lorenzo',
    maintainer_email='giovanni.dilorenzo@phd.unipi.it',
    description='Operator web app for the JO tail-of-worksite robot',
    license='MIT',
    entry_points={
        'console_scripts': [
            'operator_server = jo_operator.main:main',
        ],
    },
)

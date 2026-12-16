from glob import glob
from setuptools import find_packages, setup


package_name = 'hema_bringup'


setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools', 'PyYAML'],
    zip_safe=True,
    maintainer='LukaF275',
    maintainer_email='lucasmiranda04@usp.br',
    description='Selecao e inicializacao comum do MiniHema e do Hema V4.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'motion_gateway = hema_bringup.motion_gateway:main',
            'validate_robot_config = hema_bringup.cli:main',
        ],
    },
)

from setuptools import setup

package_name = 'pwm_teleop'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
        ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['pwm_teleop/launch/teleop.launch.py']),
    ],
    install_requires=['setuptools', 'pyserial'],
    zip_safe=True,
    maintainer='you',
    maintainer_email='you@example.com',
    description='Joystick-to-serial teleop for 4-wheel base',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'pwm_teleop_node = pwm_teleop.pwm_teleop_node:main',
        ],
    },
)
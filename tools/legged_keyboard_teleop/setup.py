from setuptools import setup

package = 'legged_keyboard_teleop'

setup(
    name=package,
    version='0.1.0',
    packages=[package],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package]),
        ('share/' + package, ['package.xml']),
    ],
    install_requires=['setuptools'],
    maintainer='xiaobaige',
    maintainer_email='zitongbai@outlook.com',
    description='Terminal controller switching and velocity commands for legged robots.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'keyboard_teleop = legged_keyboard_teleop.main:main',
    ]},
)

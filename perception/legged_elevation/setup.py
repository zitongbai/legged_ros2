from glob import glob

from setuptools import setup

package = 'legged_elevation'

setup(
    name=package,
    version='0.1.0',
    packages=[package],
    package_data={package: ['inpaint.yaml']},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package]),
        ('share/' + package, ['package.xml']),
        ('share/' + package + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='xiaobaige',
    maintainer_email='zitongbai@outlook.com',
    description='Rolling GPU elevation and yaw-aligned height scans.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'elevation_height_scan_node = legged_elevation.node:main',
    ]},
)

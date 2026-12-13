from setuptools import find_packages, setup

package_name = 'tb3_docking'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config',
         ['config/v_mark_detector.yaml', 'config/docking_server.yaml']),
        ('share/' + package_name + '/launch', ['launch/docking.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='won',
    maintainer_email='2dongwon@gmail.com',
    description='V-mark docking: LiDAR intensity based V-shape detector',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'v_mark_detector = tb3_docking.v_mark_detector_node:main',
        ],
    },
)

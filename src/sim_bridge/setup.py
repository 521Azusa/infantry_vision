from setuptools import setup

package_name = 'sim_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='vision',
    maintainer_email='vision@example.com',
    description='rm_aim_sim 共享内存协议与 ROS2 之间的桥接',
    license='MIT',
    entry_points={
        'console_scripts': [
            'sim_bridge_node = sim_bridge.sim_bridge_node:main',
        ],
    },
)

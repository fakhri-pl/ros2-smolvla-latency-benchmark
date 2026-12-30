from setuptools import find_packages, setup

package_name = 'smolvla_latency_bench'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Fakhri Putra Laksono',
    maintainer_email='fakhri@example.com',
    description='ROS 2 latency benchmark comparing ACT and SmolVLA with tc netem',
    license='MIT',
    entry_points={
        'console_scripts': [
            'sim_node = smolvla_latency_bench.sim_node:main',
            'policy_node = smolvla_latency_bench.policy_node:main',
        ],
    },
)

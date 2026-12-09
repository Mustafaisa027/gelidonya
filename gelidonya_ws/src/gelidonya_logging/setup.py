from setuptools import find_packages, setup

package_name = 'gelidonya_logging'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        (
            'share/' + package_name,
            ['package.xml'],
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Gelidonya ASV',
    maintainer_email='gelidonya@example.com',
    description='Persistent ROS2 log recorder for Gelidonya Task 1.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            (
                'task1_log_recorder_node = '
                'gelidonya_logging.task1_log_recorder_node:main'
            ),
        ],
    },
)

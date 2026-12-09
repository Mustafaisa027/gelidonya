from setuptools import find_packages, setup


package_name = 'gelidonya_comm'


setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        (
            'share/' + package_name,
            ['package.xml']
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='gelidonya',
    maintainer_email='gelidonya@example.com',
    description=(
        'Gelidonya communication package for '
        'UAV-YKI-ASV color code transfer'
    ),
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            (
                'udp_color_receiver_node = '
                'gelidonya_comm.'
                'udp_color_receiver_node:main'
            ),
        ],
    },
)

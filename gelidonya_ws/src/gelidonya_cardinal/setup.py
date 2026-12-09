from setuptools import find_packages, setup


package_name = 'gelidonya_cardinal'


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

    description='Gelidonya ASV cardinal tracking package',
    license='MIT',

    tests_require=['pytest'],

    entry_points={
        'console_scripts': [
            (
                'cardinal_tracker_node = '
                'gelidonya_cardinal.cardinal_tracker_node:main'
            ),
        ],
    },
)

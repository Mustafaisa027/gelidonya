from setuptools import find_packages, setup


package_name = 'gelidonya_mission'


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

    description='Gelidonya ASV mission supervisor package',
    license='MIT',

    tests_require=['pytest'],

    entry_points={
    'console_scripts': [
        'mission_manager_node = gelidonya_mission.mission_manager_node:main',
        'task_supervisor_node = gelidonya_mission.task_supervisor_node:main',
        'task1_guidance_node = gelidonya_mission.task1_guidance_node:main',
    ],
},
)

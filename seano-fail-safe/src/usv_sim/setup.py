from setuptools import find_packages, setup

package_name = 'usv_sim'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='xyam',
    maintainer_email='xyam@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'battery_dummy = usv_sim.scripts.battery_dummy:main',
'waypoint_mission = usv_sim.waypoint_mission:main',
'waypoint_mission2 = usv_sim.waypoint_mission2:main',
        ],
    },
)

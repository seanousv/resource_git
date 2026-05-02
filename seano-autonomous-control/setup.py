from setuptools import setup

package_name = 'seano_waypoint_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='seano',
    maintainer_email='seano@example.com',
    description='Seano USV Waypoint Control',
    license='MIT',
    entry_points={
        'console_scripts': [
            'seano_waypoint_control = seano_waypoint_control.seano_waypoint_control:main',
        ],
    },
)

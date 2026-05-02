from setuptools import setup

package_name = 'usv_dashboard'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],  # 🔥 FIX: jangan pakai find_packages()
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),

        # 🔥 IMPORTANT: include templates ke install
        ('share/' + package_name + '/templates', ['usv_dashboard/templates/index.html']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='xyam',
    maintainer_email='xyam@todo.todo',
    description='USV Dashboard',
    license='TODO',
    entry_points={
        'console_scripts': [
            'dashboard_node = usv_dashboard.dashboard_node:main',
        ],
    },
)
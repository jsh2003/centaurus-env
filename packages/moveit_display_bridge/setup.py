from setuptools import setup

package_name = 'moveit_display_bridge'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='hyojun',
    maintainer_email='none',
    description='Bridge MoveIt DisplayTrajectory to /eps_arm/cmd',
    license='none',
    entry_points={
        'console_scripts': [
            'display_to_eps_cmd = moveit_display_bridge.display_to_eps_cmd:main',
        ],
    },
)

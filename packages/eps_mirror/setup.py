from setuptools import setup

package_name = 'eps_mirror'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='hyojun',
    maintainer_email='example@example.com',
    description='Unified mirror node for MoveIt → Kinova (sim + real)',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mirror_node = eps_mirror.mirror_node:main',
        ],
    },
)

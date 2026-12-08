from setuptools import find_packages, setup

package_name = 'monorail_bridge'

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
    maintainer='hitakalab',
    maintainer_email='k22180ny@apps.kct.ac.jp',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'udp_node = monorail_bridge.udp_node:main',
            'drive_logger_node = monorail_bridge.drive_logger_node:main',
        ],
    },
)

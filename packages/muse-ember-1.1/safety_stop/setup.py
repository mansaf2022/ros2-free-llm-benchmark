from setuptools import find_packages, setup

package_name = 'safety_stop'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='Maintainer',
    maintainer_email='maintainer@example.com',
    description=(
        'Safety filter that scales or blocks forward motion when a LaserScan '
        'obstacle is close in front of a mobile robot.'
    ),
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'obstacle_stop = safety_stop.obstacle_stop:main',
        ],
    },
)

from setuptools import find_packages, setup

setup(
    name='safety_stop',
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/safety_stop']),
        ('share/safety_stop', ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Maintainer',
    maintainer_email='maintainer@example.com',
    description='Safety filter node that stops a mobile robot in front of obstacles.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'obstacle_stop = safety_stop.obstacle_stop:main',
        ],
    },
)

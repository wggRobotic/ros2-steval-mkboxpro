from setuptools import find_packages, setup

package_name = 'steval_mkboxpro'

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
    maintainer='corvus',
    maintainer_email='wagneraron@outlook.de',
    description='ROS 2 IMU publisher for STEVAL-MKBOXPRO inertial data.',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'steval_mkboxpro = steval_mkboxpro.steval_mkboxpro:main',
            'steval_mkboxpro_imu = steval_mkboxpro.steval_mkboxpro:main',
        ],
    },
)

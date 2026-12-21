from setuptools import find_packages, setup

package_name = 'go2_map_merge'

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
    maintainer='scinolimits',
    maintainer_email='prazwaldutta7@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'map_alignment = go2_map_merge.map_alignment:main',
            'map_merger = go2_map_merge.map_merger:main',
            'cloud_merger = go2_map_merge.cloud_merger:main',
            'inter_robot_guard = go2_map_merge.inter_robot_guard:main',
        ],
    },
)

from setuptools import find_packages, setup

package_name = 'frontier_exploration_jp'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', ['launch/frontier_explorer.launch.py']),
        ('share/' + package_name + '/config', ['config/params.yaml', 'config/seggy_sim.yaml']),
    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Sergei Grichine',
    maintainer_email='slg@quakemap.com',
    description='Python package for frontier exploration on ROS 2 Lyrical.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'frontier_explorer = frontier_exploration_jp.explorer:main',
        ],
    },
)

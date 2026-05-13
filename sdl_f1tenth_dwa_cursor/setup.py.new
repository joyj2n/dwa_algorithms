from setuptools import setup, find_packages

package_name = 'f1tenth_dwa_pkg'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(where='src'),
    package_dir={'': 'src'},
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', [
            'src/' + package_name + '/config/dwa_params.yaml',
            'src/' + package_name + '/config/stanley_params.yaml'
        ]),
        ('share/' + package_name + '/launch', [
            'src/' + package_name + '/launch/launch_dwa_stanley.py'
        ]),
        ('share/' + package_name + '/data', [
            'src/' + package_name + '/data/circular_path.npy',
            'src/' + package_name + '/data/figure_eight_path.npy',
            'src/' + package_name + '/data/oval_path.npy'
        ]),
        ('share/' + package_name + '/rviz', [
            'src/' + package_name + '/visualization/dwa_visualization.rviz'
        ]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@example.com',
    description='F1TENTH Dynamic Window Approach Controller',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'dwa_stanley_node = ' + package_name + '.controller.dwa_stanley_node:main',
            'rviz2_visualization = ' + package_name + '.visualization.visualization_node:main',
        ],
    },
) 
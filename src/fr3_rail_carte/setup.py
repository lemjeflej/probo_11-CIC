from setuptools import setup

package_name = 'fr3_rail_carte'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/results', [
            'results/voxels_Z_0.00.pkl',
            'results/voxels_Z_0.05.pkl',
            'results/voxels_Z_0.10.pkl',
            'results/voxels_Z_0.15.pkl',
            'results/voxels_Z_0.20.pkl',
            'results/voxels_Z_0.25.pkl',
            'results/voxels_Z_0.30.pkl',
        ]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'capacity_map_creator  = fr3_rail_carte.capacity_map_creator:main',
            'optimal_rail_finder   = fr3_rail_carte.optimal_rail_finder:main',
            'voxel_visualisation   = fr3_rail_carte.voxel_visualisation:main',
        ],
    },
)

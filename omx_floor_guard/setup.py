from setuptools import setup

package_name = 'omx_floor_guard'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    package_data={package_name: ['points.npz']},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='konor123',
    maintainer_email='221259830+konor123@users.noreply.github.com',
    description='Keeps OMX-F follower commands above the floor so a gripper on the table is not pressed into it.',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'floor_guard = omx_floor_guard.node:main',
        ],
    },
)

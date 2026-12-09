from setuptools import find_packages, setup

package_name = 'arm_controller'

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
    maintainer='bti5a',
    maintainer_email='yehab0745@gmail.com',
    description='Robotic arm controller and pick-and-place action server',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'arm_mover = arm_controller.arm_mover:main',
            'pick_and_place_server = arm_controller.pick_and_place_server:main',
        ],
    },
)

from setuptools import find_packages, setup

package_name = 'stm32_bridge'

setup(
    name=package_name,

    version='0.0.1',

    packages=find_packages(
        exclude=['test']
    ),

    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        (
            'share/' + package_name,
            ['package.xml']
        ),
    ],

    install_requires=[
        'setuptools'
    ],

    zip_safe=True,

    maintainer='nguyendang',

    maintainer_email='nguyendang@example.com',

    description='ROS 2 STM32 bridge and vehicle GUI',

    license='Apache-2.0',

    tests_require=[
        'pytest'
    ],

    entry_points={
        'console_scripts': [
            'stm32_bridge = stm32_bridge.bridge:main',
            'keyboard_control = stm32_bridge.keyboard_control:main',
            'vehicle_gui = stm32_bridge.vehicle_gui:main',
        ],
    },
)
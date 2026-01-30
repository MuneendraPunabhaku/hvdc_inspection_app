from setuptools import setup

package_name = 'hvdc_webrtc_gateway'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='hvdc',
    maintainer_email='hvdc@example.com',
    description='ROS2 WebRTC gateway for HVDC inspection robot',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'signaling_server = hvdc_webrtc_gateway.signaling_server:main',
            'webrtc_gateway = hvdc_webrtc_gateway.webrtc_gateway:main',
        ],
    },
)

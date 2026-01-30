from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package="hvdc_camera_flir",
            executable="flir_node",
            name="hvdc_flir_gige",
            output="screen",
            parameters=[{
                "frame_id": "thermal_frame",
                "topic": "/thermal/image_raw",
                "fps": 15.0,
                "pixel_format": "Mono16",
                "exposure_auto": True,
                "gain_auto": True,
                "reconnect_sec": 3.0,
            }],
        )
    ])

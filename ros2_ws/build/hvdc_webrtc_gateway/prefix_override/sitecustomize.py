import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/jetson/Apps/hvdc_inspection_app/ros2_ws/install/hvdc_webrtc_gateway'

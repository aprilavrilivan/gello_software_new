import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/user/yktang/gello_software/ros2/install/franka_gello_state_publisher'

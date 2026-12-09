import sys
if sys.prefix == '/home/lyfren-arkwraith/Dev/Scripts/EntornoROS':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/lyfren-arkwraith/Dev/Robotica-2027-1/Proyecto/robot_ws/install/robot_description'

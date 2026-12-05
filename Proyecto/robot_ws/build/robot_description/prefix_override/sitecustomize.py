import sys
if sys.prefix == '/home/lyfren-arkwraith/Dev/Scripts/EntornoROS':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/lyfren-arkwraith/Dev/Semestre-2027-1/Python/robot_ws/install/robot_description'

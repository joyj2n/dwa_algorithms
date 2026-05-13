import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/user/sdl_f1tenth_dwa_ws/src/dwa_planner/install/dwa_planner'

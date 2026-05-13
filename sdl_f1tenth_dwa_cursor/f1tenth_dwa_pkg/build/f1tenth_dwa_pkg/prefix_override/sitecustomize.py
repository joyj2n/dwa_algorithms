import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/user/sdl_f1tenth_dwa_cursor/f1tenth_dwa_pkg/install/f1tenth_dwa_pkg'

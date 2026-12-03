#!/usr/bin/env python
# Member 6: prints the Go1 URDF for sim.launch (robot_description).
#
# Runs go1_description's robot.xacro with the given xacro arguments (e.g. DEBUG:=true) and
# removes its six depth cameras. Gazebo renders each one 16-20 times per second even when
# nothing subscribes, which costs a noticeable part of the real-time factor, and go1_ctrl does
# not use them. Pass cameras:=true to keep them.
#
#   rosrun go1_ctrl go1_urdf.py DEBUG:=false [cameras:=true]
import re
import subprocess
import sys

import rospkg

args = sys.argv[1:]
keep_cameras = 'cameras:=true' in args
args = [a for a in args if not a.startswith('cameras:=')]

xacro_file = rospkg.RosPack().get_path('go1_description') + '/xacro/robot.xacro'
urdf = subprocess.check_output(['rosrun', 'xacro', 'xacro', xacro_file] + args)
if not isinstance(urdf, str):
    urdf = urdf.decode('utf-8')

if not keep_cameras:
    urdf, n = re.subn(r'<sensor\b[^>]*\btype="depth"[^>]*>.*?</sensor>', '', urdf, flags=re.S)
    sys.stderr.write('[go1_urdf] removed %d depth camera sensor(s); cameras:=true keeps them\n' % n)

sys.stdout.write(urdf)

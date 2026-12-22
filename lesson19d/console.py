"""Keep keyboard input on the user's terminal and shut down both children together."""
import signal
import subprocess
import sys
import time

demo = subprocess.Popen(['ros2','launch','follow_sim','demo.launch.py','external_keyboard:=true',*sys.argv[1:]],
                        start_new_session=True)
keys = None
try:
    keys = subprocess.Popen(['python3','install/follow_sim/lib/follow_sim/teleop.py',
                             '--ros-args','-p','use_sim_time:=true'])
    while demo.poll() is None and keys.poll() is None:
        time.sleep(.1)
except KeyboardInterrupt:
    pass
finally:
    if keys and keys.poll() is None:
        keys.terminate()
        keys.wait()
    if demo.poll() is None:
        demo.send_signal(signal.SIGINT)
        demo.wait()

"""Supervise this launch's private Linux session; never signal other ROS sessions."""
import os
from pathlib import Path
import signal
import subprocess
import sys
import time


def members(session):
    result = []
    for path in Path('/proc').glob('[0-9]*/stat'):
        try:
            fields = path.read_text().rsplit(')', 1)[1].split()
            if int(fields[3]) == session and fields[0] != 'Z':
                result.append((int(path.parent.name), fields[19]))
        except (OSError, ValueError, IndexError):
            pass
    return result


def signal_members(session, sig):
    for pid, start in members(session):
        try:
            fields = Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()
            if fields[19] == start and int(fields[3]) == session:
                os.kill(pid, sig)
        except (OSError, ValueError):
            pass


def gazebo_running(session):
    for pid, _ in members(session):
        try:
            if Path(f'/proc/{pid}/cmdline').read_bytes().startswith(b'gz sim '):
                return True
        except OSError:
            continue
    return False


def stop_simulator(session):
    # Both wrappers check the partition before taking ownership. The launch
    # shell cannot forward SIGINT to the Gazebo server and GUI behind it.
    if not gazebo_running(session):
        return
    try:
        subprocess.run(['gz','service','-s','/server_control','--reqtype','gz.msgs.ServerControl',
                        '--reptype','gz.msgs.Boolean','--timeout','2000','--req','stop: true'],
                       timeout=5, check=True)
    except (OSError, subprocess.SubprocessError) as error:
        print(f'Gazebo stop service unavailable: {error}', flush=True)
        return
    deadline=time.monotonic()+6
    while gazebo_running(session) and time.monotonic()<deadline:
        time.sleep(.1)


def main():
    root = Path(__file__).resolve().parents[1]
    args = sys.argv[1:]
    if args[:1] == ['--simulation']:
        launch = ['ur_simulation_gz', 'ur_sim_moveit.launch.py', 'ur_type:=ur5e',
                  'moveit_launch_file:='+str(root/'launch/visionpick_moveit.launch.py'), *args[1:]]
    else:
        launch = [str(root/'launch/workcell.launch.py'), *args]
    child = subprocess.Popen(['ros2', 'launch', *launch, 'sigterm_timeout:=12'],
                             start_new_session=True)
    stopping = False
    def stop(signum, frame):
        nonlocal stopping
        if not stopping:
            stopping = True
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        while child.poll() is None and not stopping:
            time.sleep(.2)
    finally:
        if child.poll() is None:
            stop_simulator(child.pid)
            child.send_signal(signal.SIGINT)
        try:
            child.wait(timeout=21)
        except subprocess.TimeoutExpired:
            pass
        for sig in (signal.SIGTERM, signal.SIGKILL):
            remaining = members(child.pid)
            if remaining:
                print(f'Cleaning this launch session {child.pid}: {remaining}', flush=True)
                signal_members(child.pid, sig)
                time.sleep(1)
        child.wait(timeout=5)
    return 0 if stopping and child.returncode in (0, -2, -15) else child.returncode


if __name__ == '__main__':
    raise SystemExit(main())

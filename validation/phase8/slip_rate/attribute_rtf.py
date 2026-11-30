#!/usr/bin/env python3
"""Which node actually costs the real-time factor?

The robot is driven during the measurement. Parked, slip stays at zero and most
of these nodes never execute the paths being blamed, so an idle measurement
says nothing about the documented cost.

measure_slip_cost.py showed the robot, its sensors, the bridge and the slip
pipeline hold 0.9995 together, while the documented full stack sits at 0.91 to
0.93. This adds the remaining nodes one at a time and measures after each, so
the missing 0.07 lands on something specific.

Clearing 0.95 is what unblocks #28, so it matters where the cost is.

Usage: attribute_rtf.py [seconds_per_step]
"""
import os
import re
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.environ.get('RAMP_WS', os.path.abspath(os.path.join(HERE, '..', '..', '..')))
WORLD_NAME = 'ramp_world_sharp'

# Added cumulatively, cheapest suspects first so the expensive one stands out.
STEPS = [
    ('stability_monitor', ['ros2', 'run', 'ramp_autonomy_control', 'stability_monitor_node']),
    ('state_machine', ['ros2', 'run', 'ramp_autonomy_nav', 'state_machine_node']),
    ('motion_stall_detector', ['ros2', 'run', 'ramp_autonomy_control', 'motion_stall_detector_node']),
    ('cmd_vel_watchdog', ['ros2', 'run', 'ramp_autonomy_nav', 'cmd_vel_watchdog_node']),
    ('perception', ['ros2', 'run', 'ramp_autonomy_perception', 'ramp_classifier_node']),
    ('descent_brake', ['ros2', 'run', 'ramp_autonomy_control', 'descent_brake_node']),
]

BRIDGE = ['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
          '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
          '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
          '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
          '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
          '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model']


def sh(cmd, timeout=40):
    return subprocess.run(cmd, shell=True, capture_output=True, text=True, timeout=timeout)


_leg = [1]


def drive(speed=0.35):
    """Keep the robot moving, alternating direction so it stays on Zone A."""
    _leg[0] *= -1
    sh(f"gz topic -t /model/ramp_robot/cmd_vel -m gz.msgs.Twist "
       f"-p 'linear: {{x: {speed * _leg[0]}}}'", timeout=10)


def rtf(window):
    """Sim seconds per real second, same method as harness_guard."""
    def sample():
        out = sh(f'gz topic -e -t /world/{WORLD_NAME}/stats -n 1', timeout=20).stdout
        s = re.search(r'sim_time\s*\{[^}]*?sec:\s*(\d+)[^}]*?nsec:\s*(\d+)', out, re.S)
        r = re.search(r'real_time\s*\{[^}]*?sec:\s*(\d+)[^}]*?nsec:\s*(\d+)', out, re.S)
        if not (s and r):
            return None, None
        return (int(s.group(1)) + int(s.group(2)) * 1e-9,
                int(r.group(1)) + int(r.group(2)) * 1e-9)
    s0, r0 = sample()
    if s0 is None:
        return None
    time.sleep(window)
    s1, r1 = sample()
    return (s1 - s0) / (r1 - r0) if s1 is not None and r1 > r0 else None


def main():
    window = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0
    world = os.path.join(WS, 'src/ramp_autonomy_gazebo/worlds/ramp_world_sharp.sdf')
    urdf = '/tmp/attribute_rtf_robot.urdf'

    r = sh(f'xacro {WS}/src/ramp_autonomy_description/urdf/robot.urdf.xacro')
    if r.returncode:
        raise SystemExit(f'xacro failed:\n{r.stderr[-300:]}')
    open(urdf, 'w').write(r.stdout)

    server = subprocess.Popen(['gz', 'sim', '-s', '-r', world],
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    started = []
    rows = []
    try:
        time.sleep(7)
        sh(f'ros2 run ros_gz_sim create -world {WORLD_NAME} -file {urdf} '
           f'-name ramp_robot -x 1.0 -y 0 -z 0.23')
        time.sleep(5)
        drive()
        rows.append(('world + robot', rtf(window)))

        started.append(subprocess.Popen(BRIDGE, stdout=subprocess.DEVNULL,
                                        stderr=subprocess.DEVNULL))
        time.sleep(6)
        drive()
        rows.append(('+ bridge', rtf(window)))

        for name, cmd in STEPS:
            started.append(subprocess.Popen(cmd, stdout=subprocess.DEVNULL,
                                            stderr=subprocess.DEVNULL))
            time.sleep(6)
            drive()
            rows.append((f'+ {name}', rtf(window)))
    finally:
        for p in started:
            p.terminate()
        server.terminate()
        try:
            server.wait(timeout=10)
        except subprocess.TimeoutExpired:
            server.kill()

    print(f'\n  {"after adding":<26} {"RTF":>7} {"delta":>8}')
    prev = None
    for name, v in rows:
        d = '' if prev is None or v is None else f'{v - prev:+8.4f}'
        print(f'  {name:<26} {v if v else float("nan"):7.4f} {d:>8}')
        if v is not None:
            prev = v
    last = [v for _, v in rows if v is not None]
    if last:
        print(f'\n  guard floor 0.95: {"clears" if last[-1] >= 0.95 else "does not clear"} '
              f'at {last[-1]:.4f} with these nodes')
        print('  Nav2 controller_server is not included here, and is the remaining suspect')


if __name__ == '__main__':
    main()

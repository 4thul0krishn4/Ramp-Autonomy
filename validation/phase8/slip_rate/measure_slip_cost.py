#!/usr/bin/env python3
"""What does publishing /wheel_slip at joint-state rate cost in real-time factor?

The clean-host guard needs 0.95 and the full stack holds about 0.91 to 0.93,
which blocks every guarded trial. stability_monitor_node publishes /wheel_slip
once per /joint_states message, and gz-sim's joint state publisher ignores its
update_rate, so that is roughly 900 Hz into two subscribers.

This measures the cost in isolation: same world and robot, with and without
stability_monitor running. No Nav2, no FSM, so nothing else moves the number.

Usage: measure_slip_cost.py [seconds_per_condition]
"""
import os
import re
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.environ.get('RAMP_WS', os.path.abspath(os.path.join(HERE, '..', '..', '..')))
WORLD_NAME = 'ramp_world_sharp'


def sh(cmd, timeout=30):
    return subprocess.run(cmd, shell=True, capture_output=True, text=True, timeout=timeout)


def stats(window):
    """Sim seconds advanced per real second, same method as harness_guard."""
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


def gz_hz(topic, seconds=4.0):
    """Messages per second on a gz topic, counted rather than reported."""
    out = sh(f'timeout {seconds + 2:.0f} gz topic -e -t {topic}', timeout=seconds + 8).stdout
    return out.count('header {') / seconds


def ros_hz(topic, seconds=6.0):
    """Average rate on a ROS topic, from ros2 topic hz."""
    out = sh(f'timeout {seconds:.0f} ros2 topic hz {topic}', timeout=seconds + 6).stdout
    rates = re.findall(r'average rate:\s*([\d.]+)', out)
    return float(rates[-1]) if rates else 0.0


def main():
    window = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0
    world = os.path.join(WS, 'src/ramp_autonomy_gazebo/worlds/ramp_world_sharp.sdf')
    urdf = '/tmp/slip_cost_robot.urdf'

    r = sh(f'xacro {WS}/src/ramp_autonomy_description/urdf/robot.urdf.xacro')
    if r.returncode:
        raise SystemExit(f'xacro failed:\n{r.stderr[-300:]}')
    open(urdf, 'w').write(r.stdout)

    server = subprocess.Popen(['gz', 'sim', '-s', '-r', world],
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    bridge = monitor = None
    try:
        time.sleep(7)
        sh(f'ros2 run ros_gz_sim create -world {WORLD_NAME} -file {urdf} '
           f'-name ramp_robot -x 1.0 -y 0 -z 0.23')
        time.sleep(6)

        # Without the bridge the monitor receives nothing, so measuring it
        # without one says nothing about what it costs in a real run.
        bridge = subprocess.Popen(
            ['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
             '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
             '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
             '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model'],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        time.sleep(6)

        js_gz = gz_hz('/joint_states')
        js_ros = ros_hz('/joint_states')
        rtf_without = stats(window)

        monitor = subprocess.Popen(
            ['ros2', 'run', 'ramp_autonomy_control', 'stability_monitor_node'],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        time.sleep(6)
        slip_hz = ros_hz('/wheel_slip')
        rtf_with = stats(window)
    finally:
        if monitor:
            monitor.terminate()
        if bridge:
            bridge.terminate()
        server.terminate()
        try:
            server.wait(timeout=10)
        except subprocess.TimeoutExpired:
            server.kill()

    print(f'  /joint_states on gz    {js_gz:7.1f} Hz')
    print(f'  /joint_states on ros   {js_ros:7.1f} Hz')
    print(f'  /wheel_slip on ros     {slip_hz:7.1f} Hz')
    print()
    print(f'  RTF without monitor    {rtf_without if rtf_without else float("nan"):.4f}')
    print(f'  RTF with monitor       {rtf_with if rtf_with else float("nan"):.4f}')
    if rtf_without and rtf_with:
        print(f'  cost                   {rtf_without - rtf_with:+.4f}')
        print(f'  guard floor is 0.95, so with the monitor alone this is '
              f'{"over" if rtf_with >= 0.95 else "under"} it')


if __name__ == '__main__':
    main()

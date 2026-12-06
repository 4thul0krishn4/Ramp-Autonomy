"""Fork-only runtime probe for Ramp-Autonomy #12; requires real Jazzy and Gazebo."""
import math
from pathlib import Path
import re
import shutil
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from urllib.parse import urlsplit

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Odometry, Path as PathMsg
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener


MODE = sys.argv[1]
EVIDENCE = Path(sys.argv[2]).resolve()
SHOW = MODE == 'rviz'
assert MODE in ('rviz', 'default', 'baseline')


def cmd(*args, timeout=8):
    return subprocess.check_output(args, timeout=timeout, text=True).strip()


def truth(label):
    pose = cmd('gz', 'model', '-m', 'ramp_robot', '--pose', timeout=12)
    print(f'Gazebo ground truth ({label}):\n{pose}')
    coords = re.search(r'Pose \[ XYZ \(m\) \] \[ RPY \(rad\) \]:\s*\[([^]]+)\]', pose)
    assert coords, 'Gazebo did not report ramp_robot XYZ'
    return tuple(map(float, coords.group(1).split()))


def window():
    try:
        for pid in cmd('pgrep', '-x', 'rviz2').splitlines():
            for wid in cmd('xdotool', 'search', '--onlyvisible', '--pid', pid).splitlines():
                if 'rviz' in cmd('xdotool', 'getwindowname', wid).lower():
                    return wid
    except subprocess.CalledProcessError:
        pass
    return None


def viewport_bounds(pixels, width, height):
    # The configured RViz background fills the render panel, not the Qt chrome.
    # Use runs so isolated background-colored UI pixels cannot define its bounds.
    background = bytes((28, 31, 36)) * 8
    rows = []
    for y in range(height):
        row = pixels[y * width * 3:(y + 1) * width * 3]
        first = row.find(background)
        if first >= 0:
            rows.append((first // 3, (row.rfind(background) + len(background)) // 3, y))
    assert rows, 'Cannot locate the RViz viewport background'
    left, right = min(row[0] for row in rows), max(row[1] for row in rows)
    top, bottom = rows[0][2], rows[-1][2] + 1
    assert right - left >= width / 2 and bottom - top >= height / 2, 'Incomplete RViz viewport'
    return left, top, right, bottom


def capture(wid):
    tmp = EVIDENCE / 'rviz-candidate.png'
    magick = shutil.which('magick')
    tool = [magick] if magick else []
    cmd(*tool, 'import', '-window', wid, str(tmp))
    width, height = map(int, cmd(*tool, 'identify', '-format', '%w %h', str(tmp)).split())
    assert width >= 1000 and height >= 700, f'Unexpected RViz capture size: {width}x{height}'
    pixels = subprocess.check_output(
        [*(tool or ['convert']), str(tmp), '-alpha', 'off', '-depth', '8', 'rgb:-'], timeout=12
    )
    assert len(pixels) == width * height * 3
    left, top, right, bottom = viewport_bounds(pixels, width, height)
    colors = {'rolled scan': (255, 157, 61), 'obstacle scan': (56, 218, 239),
              'active plan': (239, 96, 236)}
    counts = dict.fromkeys(colors, 0)
    trail = []
    for y in range(top, bottom):
        row = pixels[(y * width + left) * 3:(y * width + right) * 3]
        for x, (r, g, b) in enumerate(zip(row[::3], row[1::3], row[2::3]), left):
            # The arrow mesh is lit (unlike the scan/plan). Allow darker shades
            # but require the configured pale-green ratios, not the pure TF green.
            if g >= 92 and g > b and b - r >= .08 * g:
                gain = g / 228
                if max(abs(r - 104 * gain), abs(b - 133 * gain)) <= 23 * gain:
                    trail.append((x, y))
            peak = max(r, g, b)
            if peak < 130 or peak - min(r, g, b) < 45:
                continue
            for label, (cr, cg, cb) in colors.items():
                gain = peak / max(cr, cg, cb)
                if .6 <= gain <= 1.12 and max(abs(r - cr * gain), abs(g - cg * gain), abs(b - cb * gain)) <= 23:
                    counts[label] += 1
    trail_span = max((max(axis) - min(axis) for axis in zip(*trail)), default=0)
    counts['filtered trail'] = len(trail)
    print(f'RViz capture {width}x{height}, viewport {(left, top, right, bottom)}, '
          f'expected-color pixel counts: {counts}; filtered trail span: {trail_span}px')
    if all(counts[label] >= 8 for label in colors) and len(trail) >= 32 and trail_span >= 32:
        return tmp
    return None


def main():
    rclpy.init()
    node = rclpy.create_node('ramp_rviz_smoke')
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    latest = {}
    subscriptions = []
    samples = dict.fromkeys(('/scan', '/scan_360', '/odometry/filtered', '/transformed_global_plan'), 0)
    finite = dict.fromkeys(('/scan', '/scan_360'), 0)
    feedback = []

    def receive(topic, msg):
        latest[topic] = msg
        if topic in samples:
            samples[topic] += 1
        if topic in finite:
            finite[topic] = max(finite[topic], sum(math.isfinite(r) and msg.range_min <= r <= msg.range_max
                                                  for r in msg.ranges))

    for msg, topic, qos in (
        (LaserScan, '/scan', qos_profile_sensor_data),
        (LaserScan, '/scan_360', qos_profile_sensor_data),
        (Odometry, '/odometry/filtered', qos_profile_sensor_data),
        (PathMsg, '/transformed_global_plan', 5),
        (String, '/robot_description', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)),
    ):
        subscriptions.append(node.create_subscription(msg, topic, lambda m, t=topic: receive(t, m), qos))

    action = ActionClient(node, FollowPath, '/follow_path')
    params = node.create_client(GetParameters, '/controller_server/get_parameters')
    started = time.monotonic()

    def wait_for(predicate, secs, label):
        deadline = time.monotonic() + secs
        while time.monotonic() < deadline:
            if predicate():
                return
            rclpy.spin_once(node, timeout_sec=.15)
        raise RuntimeError(f'Timeout: {label}; samples={samples}, finite={finite}, feedback={len(feedback)}')

    def sources_ready():
        return (action.server_is_ready() and params.service_is_ready()
                and all(t in latest for t in ('/robot_description', '/odometry/filtered', '/scan', '/scan_360'))
                and buffer.can_transform('odom', 'base_link', Time())
                and all(latest[t].header.frame_id and buffer.can_transform('odom', latest[t].header.frame_id, Time())
                        for t in ('/scan', '/scan_360')))

    wait_for(sources_ready, 65, 'Gazebo, EKF, robot description, scan TFs, and Nav2')
    request = params.call_async(GetParameters.Request(names=['FollowPath.visualize']))
    wait_for(request.done, 8, 'MPPI parameter readback')
    visualize = request.result().values[0]
    assert visualize.type == ParameterType.PARAMETER_BOOL
    print(f'MPPI FollowPath.visualize={visualize.bool_value}, expected={SHOW}')
    assert visualize.bool_value == SHOW

    def rviz_in_graph():
        return ('rviz', '/') in node.get_node_names_and_namespaces()

    if SHOW:
        wait_for(rviz_in_graph, 12, 'Jazzy /rviz node')
    names = node.get_node_names_and_namespaces()
    print(f'ROS graph: {sorted(names)}')
    assert rviz_in_graph() == SHOW, 'Unexpected RViz node state'
    urdf = ET.fromstring(latest['/robot_description'].data)
    meshes = {m.attrib['filename'] for m in urdf.iter('mesh')}
    assert {'mir_100_base.stl', 'wheel.stl'} <= {Path(urlsplit(uri).path).name for uri in meshes}
    for uri in meshes:
        parsed = urlsplit(uri)
        assert parsed.scheme == ('file' if MODE != 'baseline' else ''), uri
        assert Path(parsed.path).is_file(), uri
    print(f'Robot description meshes on disk: {sorted(meshes)}; odom->base_link and both LaserScan frames resolve')
    print(f'First scans: {[(t, latest[t].header.frame_id, len(latest[t].ranges)) for t in finite]}')
    wid = None
    if SHOW:
        rviz_topics = ('/scan', '/scan_360', '/odometry/filtered', '/transformed_global_plan',
                       '/robot_description')

        def rviz_endpoints(topic):
            return [endpoint for endpoint in node.get_subscriptions_info_by_topic(topic)
                    if (endpoint.node_name, endpoint.node_namespace) == ('rviz', '/')]

        wait_for(lambda: all(rviz_endpoints(t) for t in rviz_topics), 10, 'RViz display subscriptions')
        for topic in rviz_topics:
            print(f'RViz subscribed: {topic} ({rviz_endpoints(topic)[0].topic_type})')
        found = []

        def find_window():
            found[:] = [window()]
            return found[0]

        wait_for(find_window, 12, 'RViz X11 window')
        wid = found[0]
        cmd('xdotool', 'windowsize', wid, '1400', '950')
        cmd('xdotool', 'windowmove', wid, '10', '10')
    else:
        assert subprocess.run(['pgrep', '-x', 'rviz2'], capture_output=True).returncode == 1

    original = truth('before FollowPath')
    target = FollowPath.Goal(controller_id='FollowPath', goal_checker_id='general_goal_checker',
                             progress_checker_id='progress_checker')
    odom = latest['/odometry/filtered']
    start = odom.pose.pose.position
    orientation = odom.pose.pose.orientation
    yaw = math.atan2(2 * (orientation.w * orientation.z + orientation.x * orientation.y),
                     1 - 2 * (orientation.y ** 2 + orientation.z ** 2))
    assert odom.header.frame_id == 'odom'
    target.path.header = odom.header
    for i in range(19):
        pose = PoseStamped(header=target.path.header)
        pose.pose.position.x = start.x + .2 * i * math.cos(yaw)
        pose.pose.position.y = start.y + .2 * i * math.sin(yaw)
        pose.pose.orientation.z = math.sin(yaw / 2)
        pose.pose.orientation.w = math.cos(yaw / 2)
        target.path.poses.append(pose)
    assert samples['/transformed_global_plan'] == 0, 'Plan published before the only goal'
    sent = action.send_goal_async(target, feedback_callback=lambda item: feedback.append(item.feedback))
    wait_for(sent.done, 12, 'FollowPath goal response')
    handle = sent.result()
    assert handle.accepted, 'Controller rejected FollowPath goal'
    print(f'FollowPath accepted, goal id {bytes(handle.goal_id.uuid).hex()}')
    result = handle.get_result_async()

    def moving():
        if result.done():
            raise RuntimeError(f'FollowPath finished before capture threshold: {result.result()}')
        point = latest['/odometry/filtered'].pose.pose.position
        traveled = math.hypot(point.x - start.x, point.y - start.y)
        plan = latest.get('/transformed_global_plan')
        # Let the robot expose its oldest breadcrumbs from behind the chassis.
        return (handle.status == GoalStatus.STATUS_EXECUTING and len(feedback) >= 3
                and traveled >= (1.4 if SHOW else .45)
                and all(n > 0 for n in finite.values())
                and (not SHOW or (samples['/transformed_global_plan'] >= 3 and plan.header.frame_id == 'odom'
                                   and len(plan.poses) >= 2)))

    screenshot = None
    next_capture = 0.0

    def ready():
        nonlocal screenshot, next_capture
        if not moving():
            return False
        if not SHOW:
            return True
        if time.monotonic() < next_capture:
            return False
        point = latest['/odometry/filtered'].pose.pose.position
        print(f'Capturing active FollowPath at filtered XYZ=({point.x:.3f}, {point.y:.3f}, {point.z:.3f}), '
              f'traveled={math.hypot(point.x - start.x, point.y - start.y):.3f} m')
        screenshot = capture(wid)
        next_capture = time.monotonic() + .35
        return screenshot is not None

    wait_for(ready, 45, ('moving robot, finite returns on both sensors, and all four colors in the live RViz '
                         'viewport (inspect candidate)' if SHOW else 'moving robot and finite returns on both sensors'))
    print(f'Active FollowPath: scan/odometry/plan sample counts {samples}, finite scan returns {finite}; '
          f'feedback={len(feedback)}, remaining={feedback[-1].distance_to_goal:.3f} m')
    assert bool(samples['/transformed_global_plan']) == SHOW

    final = truth('after live capture')
    assert math.dist(original[:2], final[:2]) >= .15, 'Gazebo model did not move far enough'
    # Attempt to cancel so the launch log ends cleanly; success of the driving goal is not under test.
    if not result.done():
        cancellation = handle.cancel_goal_async()
        wait_for(cancellation.done, 8, 'FollowPath cancellation response')
    log = (EVIDENCE / 'launch.log').read_text(errors='replace')
    assert not re.search(r'(Failed to load mesh|Could not load resource|Error retrieving file|Error loading mesh)',
                         log, re.I), 'Mesh retrieval error in Gazebo/RViz log'
    if screenshot:
        screenshot.rename(EVIDENCE / 'ramp-rviz-12.png')
    print(f'{MODE} passed ({time.monotonic() - started:.1f}s); retained {len(subscriptions)} subscriptions')
    del listener
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

"""In-process tests of the driver against the simulated M20 on the loopback interface."""

import itertools
import math
import os
import threading
import time

from fake_robot import FakeM20, FakeServer
from m20_driver import protocol as p
import pytest

rclpy = pytest.importorskip('rclpy')
Parameter = pytest.importorskip('rclpy.parameter').Parameter
MultiThreadedExecutor = pytest.importorskip('rclpy.executors').MultiThreadedExecutor
geometry_msgs = pytest.importorskip('geometry_msgs.msg')
Odometry = pytest.importorskip('nav_msgs.msg').Odometry
sensor_msgs = pytest.importorskip('sensor_msgs.msg')
diagnostic_msgs = pytest.importorskip('diagnostic_msgs.msg')
Trigger = pytest.importorskip('std_srvs.srv').Trigger
M20DriverNode = pytest.importorskip('m20_driver.driver_node').M20DriverNode

RIGS = itertools.count()
RL = p.MOTION_RL_CONTROL


def wait_for(predicate, timeout: float = 5.0) -> bool:
    """Poll until the predicate holds."""
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if predicate():
            return True
        time.sleep(0.02)
    return False


def values_of(status) -> dict:
    """Return the KeyValues of a DiagnosticStatus as a dict."""
    return {kv.key: kv.value for kv in status.values}


def twist(x: float = 0.0, y: float = 0.0, wz: float = 0.0):
    """Return a Twist."""
    msg = geometry_msgs.Twist()
    msg.linear.x, msg.linear.y, msg.angular.z = x, y, wz
    return msg


def yaw_of(q) -> float:
    """Return the yaw of a quaternion."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Rig:
    """A driver, a simulated robot and a listener, spinning on their own threads."""

    def __init__(self, robot: FakeM20, port=None, respond=True, **overrides):
        """Start everything; port None serves the robot, else the driver talks to that port."""
        self.server = (FakeServer(robot, rate_scale=2.0, respond=respond)
                       if port is None else None)
        self.robot = robot
        params = {
            'robot_ip': '127.0.0.1',
            'robot_port': self.server.port if self.server else port,
            'local_ip': '127.0.0.1',
            'local_port': 0,
            'heartbeat_hz': 10.0,
            'stand_timeout_sec': 5.0,
            'rl_timeout_sec': 3.0,
            'transition_timeout_sec': 3.0,
            'response_timeout_sec': 1.0,
            'imu_source': 'protocol',     # the report's IMU (no /IMU on the loopback)
        }
        params.update(overrides)
        namespace = f'm20_test_{os.getpid()}_{next(RIGS)}'     # no cross-talk between tests
        self.node = M20DriverNode(
            namespace=namespace,
            parameter_overrides=[Parameter(k, value=v) for k, v in params.items()],
        )
        self.listener = rclpy.create_node('m20_test_listener', namespace=namespace)
        self.got = {k: [] for k in ('odom', 'imu', 'joints', 'battery', 'gps', 'state', 'diag')}
        sub = self.listener.create_subscription
        sub(Odometry, 'odom', self.got['odom'].append, 10)
        sub(sensor_msgs.Imu, 'imu', self.got['imu'].append, 10)
        sub(sensor_msgs.JointState, 'joint_states', self.got['joints'].append, 10)
        sub(sensor_msgs.BatteryState, 'battery', self.got['battery'].append, 10)
        sub(sensor_msgs.NavSatFix, 'gps/fix', self.got['gps'].append, 10)
        sub(diagnostic_msgs.DiagnosticStatus, 'state', self.got['state'].append, 10)
        sub(diagnostic_msgs.DiagnosticArray, 'diagnostics', self.got['diag'].append, 10)
        self.cmd = self.listener.create_publisher(geometry_msgs.Twist, 'cmd_vel', 10)
        self.executor = MultiThreadedExecutor(num_threads=5)
        self.executor.add_node(self.node)
        self.executor.add_node(self.listener)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def call(self, name: str, timeout: float = 20.0):
        """Call a Trigger service of the driver and return the response."""
        client = self.listener.create_client(Trigger, name)
        assert client.wait_for_service(timeout_sec=5.0), name
        future = client.call_async(Trigger.Request())
        assert wait_for(future.done, timeout), f'{name} did not answer'
        return future.result()

    def stream(self, msg, seconds: float, rate: float = 10.0):
        """Publish a Twist at rate for a while."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.cmd.publish(msg)
            time.sleep(1.0 / rate)

    def stream_in_background(self, msg, seconds: float) -> threading.Thread:
        """Publish a Twist at 10 Hz on a thread; return it (join it)."""
        thread = threading.Thread(target=self.stream, args=(msg, seconds))
        thread.start()
        return thread

    def connected(self) -> bool:
        """Return True once the driver reports a connected robot."""
        return any(values_of(s).get('connected') == 'true' for s in self.got['state'])

    def state(self, **expected):
        """Return the latest state whose values include expected, None before one arrives."""
        for status in reversed(list(self.got['state'])):
            values = values_of(status)
            if all(values.get(k) == v for k, v in expected.items()):
                return status
        return None

    def latest(self) -> dict:
        """Return the values of the latest state."""
        return values_of(self.got['state'][-1]) if self.got['state'] else {}

    def x_since(self, start: float) -> list:
        """Return the X of every axis command the robot received since start."""
        return [items['X'] for items in self.robot.since(start, p.AXIS)]

    def stop_executor(self):
        """Stop spinning (once)."""
        if not getattr(self, 'executor_stopped', False):
            self.executor_stopped = True
            self.executor.shutdown()
            self.thread.join(timeout=2.0)

    def destroy_driver(self):
        """Destroy the driver node (once): its shutdown zeros go out."""
        if not getattr(self, 'driver_destroyed', False):
            self.driver_destroyed = True
            self.node.destroy_node()

    def close(self):
        """Stop everything."""
        self.stop_executor()
        self.listener.destroy_node()
        self.destroy_driver()
        if self.server is not None:
            self.server.close()


@pytest.fixture
def ros():
    """Initialise and shut down rclpy around a test."""
    rclpy.init()
    rigs = []
    yield rigs
    for rig in rigs:
        rig.close()
    rclpy.shutdown()


def start(rigs, robot=None, **kwargs) -> Rig:
    """Start a rig and register it for cleanup."""
    rig = Rig(robot or FakeM20(), **kwargs)
    rigs.append(rig)
    return rig


def driving_rig(ros, **kwargs) -> Rig:
    """Return a rig whose robot is in RL control and regular mode, reports arriving."""
    rig = start(ros, FakeM20(motion_state=RL), **kwargs)
    assert wait_for(lambda: rig.state(connected='true', usage_mode='regular'))
    return rig


# ---------------------------------------------------------------- reports


def test_reports_become_topics(ros):
    """Motion, device and basic reports show up as odom, imu, joints, battery, gps and state."""
    rig = start(ros, angle_unit='rad')
    assert wait_for(lambda: all(rig.got[k] for k in ('odom', 'imu', 'joints', 'battery',
                                                     'gps')) and rig.connected())
    odom = rig.got['odom'][-1]
    assert odom.header.frame_id == 'odom' and odom.child_frame_id == 'base_link'
    imu = rig.got['imu'][-1]
    assert imu.header.frame_id == 'imu_link'
    assert imu.orientation.z == pytest.approx(math.sin(0.15), abs=1e-3)   # yaw 0.3 rad
    assert imu.orientation_covariance[0] == pytest.approx(0.01)
    assert imu.linear_acceleration.z == pytest.approx(9.81)
    joints = rig.got['joints'][-1]
    assert list(joints.name) == list(p.JOINT_NAMES)
    assert joints.position[1] == pytest.approx(0.7) and joints.position[2] == pytest.approx(-1.4)
    assert all(math.isfinite(joints.velocity[i]) for i in p.WHEEL_INDICES)
    battery = rig.got['battery'][-1]
    assert battery.percentage == pytest.approx(0.85) and battery.voltage == pytest.approx(50.2)
    assert battery.power_supply_status == sensor_msgs.BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
    gps = rig.got['gps'][-1]
    assert (gps.latitude, gps.longitude) == (pytest.approx(-6.2), pytest.approx(106.8))
    assert gps.status.status == sensor_msgs.NavSatStatus.STATUS_FIX
    assert wait_for(lambda: rig.state(connected='true', errors='1', gait='basic'))
    state = rig.state(connected='true', errors='1', gait='basic')
    values = values_of(state)
    assert values['motion_state'] == 'sit' and values['velocity'] == 'idle'
    assert values['usage_mode'] == 'regular' and values['angle_unit'] == 'rad'
    assert state.level == diagnostic_msgs.DiagnosticStatus.WARN and '1 errors' in state.message
    assert wait_for(lambda: any(s.name == 'm20 errors' and 'LeftFrontHipX' in s.message
                                for d in rig.got['diag'] for s in d.status))


def test_small_angles_in_degrees_are_found_from_the_yaw_rate(ros):
    """Yaw 2.86 (degrees): no orientation until a turn shows degrees, then the right yaw."""
    robot = FakeM20(motion_state=RL, angles_in_degrees=True)
    robot.yaw = 0.05
    rig = start(ros, robot)
    assert wait_for(lambda: rig.got['imu'] and rig.connected())
    assert rig.got['imu'][-1].orientation_covariance[0] == -1.0
    assert rig.latest().get('angle_unit') == 'unknown (auto)'
    rig.stream(twist(wz=1.0), 4.0)                  # OmegaZ 0.5 rad/s in the simulator
    assert wait_for(lambda: rig.state(angle_unit='deg (auto)'))
    imu = rig.got['imu'][-1]
    assert imu.orientation_covariance[0] == pytest.approx(0.01)
    assert yaw_of(imu.orientation) == pytest.approx(math.remainder(robot.yaw, 2 * math.pi),
                                                    abs=0.05)


def test_unwrapped_radians_stay_radians(ros):
    """Yaw 7.0 rad (more than a turn) does not make degrees: the turn finds radians."""
    robot = FakeM20(motion_state=RL)
    robot.yaw = 7.0
    rig = start(ros, robot)
    assert wait_for(rig.connected)
    rig.stream(twist(wz=1.0), 4.0)
    assert wait_for(lambda: rig.state(angle_unit='rad (auto)'))
    yaw = yaw_of(rig.got['imu'][-1].orientation)
    assert yaw == pytest.approx(math.remainder(robot.yaw, 2 * math.pi), abs=0.05)


def test_invalid_parameters_do_not_start_the_driver(ros):
    """cmd_rate_hz 0, a zero full scale, response_timeout_sec 0: ERROR state, robot untouched."""
    for override in ({'cmd_rate_hz': 0.0}, {'full_scale.basic.vx': 0.0},
                     {'response_timeout_sec': 0.0}, {'robot_ip': '10.21.31.300'}):
        rig = start(ros, **override)
        assert rig.node.invalid, override
        assert wait_for(lambda: rig.got['state'])
        state = rig.got['state'][-1]
        assert state.level == diagnostic_msgs.DiagnosticStatus.ERROR
        assert state.message.startswith('invalid parameters')
        assert rig.server.heartbeats == 0 and rig.robot.requests == []


# ---------------------------------------------------------------- services


def test_stand_up_goes_through_stand_to_rl_control(ros):
    """Stand (1), wait for it, then RL control (17); a second call has nothing to do."""
    rig = start(ros)
    assert wait_for(rig.connected)
    answer = rig.call('stand_up')
    assert answer.success, answer.message
    assert answer.message == 'standing in RL control'
    params = [items['MotionParam'] for items in rig.robot.requests_of(p.MOTION_STATE)]
    assert params == [p.MOTION_STAND, p.MOTION_RL_CONTROL]
    assert rig.call('stand_up').message == 'already in RL control'


def test_stand_up_fails_fast_on_hard_estop_or_charging(ros):
    """HES or a charging state: refused at once, nothing sent."""
    robot = FakeM20()
    robot.hes = 1
    rig = start(ros, robot)
    assert wait_for(lambda: rig.state(connected='true', hard_estop='triggered'))
    answer = rig.call('stand_up')
    assert not answer.success and 'hard emergency stop' in answer.message
    robot.hes, robot.charge = 0, 2
    assert wait_for(lambda: rig.state(charge='charging'))
    answer = rig.call('stand_up')
    assert not answer.success and 'charging' in answer.message
    assert robot.requests_of(p.MOTION_STATE) == []


def test_plain_commands_and_refusals(ros):
    """Commands reach the robot; a refusal comes back as a failed call with the robot's code."""
    rig = driving_rig(ros)
    assert rig.call('lights_on').success and rig.robot.front_light == 1
    assert rig.call('gait_flat_agile').success and rig.robot.gait == p.GAIT_FLAT_AGILE
    rig.robot.reject[p.CHARGE] = 0xE00A
    answer = rig.call('charge_start')
    assert not answer.success and '0xE00A' in answer.message
    queries = len(rig.robot.requests_of(p.GET_SLEEP))
    answer = rig.call('sleep')
    assert answer.success and rig.robot.sleep == 1
    assert rig.robot.requests_of(p.SET_SLEEP)[-1] == {'Sleep': True, 'Auto': True, 'Time': 10}
    assert rig.call('wake').success and rig.robot.sleep == 0
    assert len(rig.robot.requests_of(p.GET_SLEEP)) == queries + 2     # read before each
    assert rig.call('sync_time').success and rig.robot.synced_time


def test_gaits_need_rl_control_regular_mode_and_both_batteries(ros):
    """Gait switching is refused outside RL control, in another mode or on one battery."""
    rig = start(ros)
    assert wait_for(rig.connected)
    answer = rig.call('gait_stair')
    assert not answer.success and 'RL control' in answer.message
    rig.robot.motion_state = RL
    rig.robot.power_management = 1
    assert wait_for(lambda: rig.state(motion_state='rl_control',
                                      power_management='single_battery'))
    assert 'single battery' in rig.call('gait_stair').message
    assert rig.robot.requests_of(p.GAIT) == []


def test_motion_states_are_confirmed_by_the_report(ros):
    """sit_down succeeds when Sit is reported; idle and damping only from a sitting state."""
    rig = driving_rig(ros)
    answer = rig.call('idle')
    assert not answer.success and 'sit down first' in answer.message
    answer = rig.call('sit_down')
    assert answer.success and answer.message == 'sit'
    answer = rig.call('damping')
    assert answer.success and rig.robot.motion_state == p.MOTION_DAMPING
    assert rig.state(velocity='hold:damping+sit_down') or wait_for(
        lambda: rig.state(velocity='hold:damping+sit_down'))


class IgnoresSit(FakeM20):
    """Answers Sit with success but stays where it is."""

    def handle(self, frame, now):
        """Pretend to sit down."""
        if frame.key == p.MOTION_STATE and frame.items.get('MotionParam') == p.MOTION_SIT:
            self.requests.append((frame.kind, frame.command, frame.items))
            return 0
        return super().handle(frame, now)


def test_sit_down_fails_when_the_state_never_comes(ros):
    """A reply alone is not enough for a motion state: the report has to show it."""
    rig = start(ros, IgnoresSit(motion_state=RL), transition_timeout_sec=1.0)
    assert wait_for(rig.connected)
    answer = rig.call('sit_down')
    assert not answer.success and answer.message.startswith('not sit after')


def test_release_emergency_stop_and_charge_cancel(ros):
    """Release with MotionParam -2 leaves the soft e-stop; Charge 3 cancels docking."""
    robot = FakeM20(motion_state=p.MOTION_SOFT_ESTOP)
    robot.charge = 1
    rig = start(ros, robot)
    assert wait_for(lambda: rig.state(connected='true', motion_state='soft_emergency_stop'))
    answer = rig.call('release_emergency_stop')
    assert answer.success and robot.motion_state != p.MOTION_SOFT_ESTOP
    assert robot.requests_of(p.MOTION_STATE)[-1] == {'MotionParam': -2}
    assert rig.call('charge_cancel').success and robot.charge == 0


class DropsEstop(FakeM20):
    """The soft e-stop request is lost on the way (UDP)."""

    def handle(self, frame, now):
        """Drop MotionParam 2."""
        if frame.key == p.MOTION_STATE and frame.items.get('MotionParam') == p.MOTION_SOFT_ESTOP:
            return 0
        return super().handle(frame, now)


def test_emergency_stop_is_not_confirmed_without_reply_or_state(ros):
    """Lost request, no call status: success False and NOT confirmed (was: success)."""
    rig = start(ros, DropsEstop(motion_state=RL), respond=False)
    assert wait_for(rig.connected)
    answer = rig.call('emergency_stop')
    assert not answer.success and 'NOT confirmed' in answer.message
    assert len(rig.robot.requests_of(p.MOTION_STATE)) == 0      # dropped, all three


def test_emergency_stop_confirmed_by_the_state_without_reply(ros):
    """No call status, but the report shows soft_emergency_stop: confirmed, sent three times."""
    rig = start(ros, FakeM20(motion_state=RL), respond=False)
    assert wait_for(rig.connected)
    answer = rig.call('emergency_stop')
    assert answer.success and 'soft_emergency_stop' in answer.message
    assert rig.robot.requests_of(p.MOTION_STATE) == [{'MotionParam': 2}] * 3


def test_services_fail_without_a_robot(ros):
    """Nobody answers: every command is unconfirmed (was: success)."""
    rig = start(ros, port=9, response_timeout_sec=0.3, transition_timeout_sec=0.5)
    for name in ('emergency_stop', 'sit_down', 'damping', 'charge_start', 'navigation_mode',
                 'lights_on', 'stand_up'):
        answer = rig.call(name)
        assert not answer.success, (name, answer.message)
    assert 'unconfirmed: no reply' in rig.call('lights_off').message
    assert wait_for(lambda: rig.state(connected='false'))
    state = rig.state(connected='false')
    assert state.level == diagnostic_msgs.DiagnosticStatus.ERROR
    assert state.message == 'no reports from the robot'


def test_refusal_with_another_reply_id_fails(ros):
    """The robot refuses and answers with message ID 0: still a failed call (was: success)."""
    robot = FakeM20()
    robot.reject[p.CHARGE] = 0xE00A
    rig = start(ros, robot)
    rig.server.reply_id = 0
    assert wait_for(rig.connected)
    answer = rig.call('charge_start')
    assert not answer.success and '0xE00A' in answer.message


# ---------------------------------------------------------------- velocity gate


def test_cmd_vel_switches_from_navigation_once_drives_then_bursts(ros):
    """Navigation since boot: regular mode requested, axis ratios, zeros, then silence."""
    robot = FakeM20(motion_state=RL)
    robot.usage_mode = p.USAGE_NAVIGATION
    rig = start(ros, robot)
    assert wait_for(lambda: rig.state(connected='true', usage_mode='navigation'))
    rig.stream(twist(0.5, 0.2, 0.3), 1.5)
    assert robot.usage_mode == p.USAGE_REGULAR
    assert {'Mode': p.USAGE_REGULAR} in robot.requests_of(p.USAGE_MODE)
    assert any(items['X'] == 0.1 and items['Y'] == 0.1 and items['Yaw'] == 0.1
               for items in robot.requests_of(p.AXIS))
    stop = time.monotonic()
    time.sleep(1.5)
    after = rig.x_since(stop)
    moving = [x for x in after if x != 0.0]
    assert after and after[-1] == 0.0 and len(moving) <= 12          # stale after 0.5 s
    assert len(after) - len(moving) <= 12                             # one burst of zeros
    count = len(robot.requests_of(p.AXIS))
    time.sleep(0.5)
    assert len(robot.requests_of(p.AXIS)) == count                    # then silence
    assert any(o.twist.twist.linear.x > 0.0 for o in rig.got['odom'])


def test_zero_twists_keep_the_axis_channel_free(ros):
    """4 s of zero Twists send no axis command at all (was: 50 zeros)."""
    rig = driving_rig(ros)
    begin = time.monotonic()
    rig.stream(twist(), 4.0)
    assert rig.x_since(begin) == []


def test_noise_level_cmd_vel_requests_no_mode(ros):
    """0.002 m/s rounds to 0.00: no motion, no regular mode request (was: a request)."""
    robot = FakeM20(motion_state=RL)
    robot.usage_mode = p.USAGE_NAVIGATION
    rig = start(ros, robot)
    assert wait_for(lambda: rig.state(connected='true', usage_mode='navigation'))
    begin = time.monotonic()
    rig.stream(twist(0.002), 1.0)
    assert robot.since(begin, p.USAGE_MODE) == [] and robot.since(begin, p.AXIS) == []


def test_nan_in_one_component_stops(ros):
    """Twist(x=0.5, y=NaN) is a stop, X is never sent (was: X 0.1)."""
    rig = driving_rig(ros)
    begin = time.monotonic()
    rig.stream(twist(0.5, float('nan'), 0.0), 0.8)
    assert [x for x in rig.x_since(begin) if x != 0.0] == []


def test_emergency_stop_holds_a_running_stream(ros):
    """After emergency_stop the stream drives no more (was: 37 axis commands with X 0.1)."""
    rig = driving_rig(ros)
    thread = rig.stream_in_background(twist(0.5), 4.0)
    time.sleep(1.0)
    answer = rig.call('emergency_stop')
    begin = time.monotonic()
    thread.join()
    assert answer.success, answer.message
    assert [x for x in rig.x_since(begin) if x != 0.0] == []
    assert wait_for(lambda: rig.state(velocity='hold:emergency_stop'))


def test_stand_up_after_estop_waits_for_a_zero(ros):
    """Soft e-stop with a stale stream, then stand_up: no motion until cmd_vel was zero."""
    rig = start(ros, FakeM20(motion_state=p.MOTION_SOFT_ESTOP))
    assert wait_for(lambda: rig.state(connected='true', motion_state='soft_emergency_stop'))
    thread = rig.stream_in_background(twist(0.5), 5.0)
    time.sleep(0.5)
    answer = rig.call('stand_up')
    begin = time.monotonic()
    thread.join()
    assert answer.success and rig.robot.motion_state == RL
    assert [x for x in rig.x_since(begin) if x != 0.0] == []
    rig.stream(twist(), 0.3)
    begin = time.monotonic()
    rig.stream(twist(0.5), 0.8)
    assert 0.1 in rig.x_since(begin)


def test_takeover_latches_until_regular_mode_is_reported(ros):
    """The app switches to navigation: no axis, no mode request, through zeros and silence."""
    rig = driving_rig(ros)
    robot = rig.robot
    thread = rig.stream_in_background(twist(0.5), 4.0)
    time.sleep(1.0)
    begin = time.monotonic()
    robot.usage_mode = p.USAGE_NAVIGATION
    thread.join()
    assert robot.since(begin, p.USAGE_MODE) == []
    assert robot.usage_mode == p.USAGE_NAVIGATION
    late = time.monotonic() - 1.0
    assert [x for x in rig.x_since(late) if x != 0.0] == []
    state = rig.latest()
    assert state['velocity'].startswith('takeover (navigation mode)')
    rig.stream(twist(), 2.0)                                     # zeros
    time.sleep(2.0)                                              # silence
    begin = time.monotonic()
    rig.stream(twist(0.5), 1.0)                                  # a new episode
    assert robot.since(begin, p.USAGE_MODE) == [] and rig.x_since(begin) == []
    robot.usage_mode = p.USAGE_REGULAR                           # handed back in the app
    thread = rig.stream_in_background(twist(0.5), 1.5)
    begin = time.monotonic()
    thread.join()
    assert [x for x in rig.x_since(begin) if x != 0.0] == []     # stale stream: zero first
    rig.stream(twist(), 0.3)
    begin = time.monotonic()
    rig.stream(twist(0.5), 0.8)
    assert 0.1 in rig.x_since(begin)


def test_takeover_while_cmd_vel_is_zero_latches(ros):
    """Leaving regular mode latches even when nothing moves."""
    rig = driving_rig(ros)
    rig.robot.usage_mode = p.USAGE_ASSIST
    assert wait_for(lambda: rig.latest().get('velocity', '').startswith('takeover (assist'))
    state = rig.got['state'][-1]
    assert state.level == diagnostic_msgs.DiagnosticStatus.WARN


class OtherClientDriving(FakeM20):
    """Another client holds the axis channel."""

    def __init__(self, *args, **kwargs):
        """Refuse every axis command with E006."""
        super().__init__(*args, **kwargs)
        self.axis_owner_other = True


def test_e006_yields_and_shows_in_state(ros):
    """E006: the driver goes quiet after the burst and says so (was: 12.5 Hz, nothing shown)."""
    rig = start(ros, OtherClientDriving(motion_state=RL))
    assert wait_for(lambda: rig.state(connected='true', usage_mode='regular'))
    begin = time.monotonic()
    rig.stream(twist(0.5), 2.0)
    assert len(rig.robot.since(begin, p.AXIS)) <= 16          # a few, then the zero burst
    assert wait_for(lambda: rig.state(velocity='axis_owner_other'))
    state = rig.state(velocity='axis_owner_other')
    assert state.level == diagnostic_msgs.DiagnosticStatus.WARN and 'E006' in state.message
    assert '0xE006' in values_of(state)['axis_refusal']


def test_stale_basic_report_keeps_the_direction(ros):
    """Direction=Back, basic reports stop: X stays negated (was: flipped to +0.1)."""
    robot = FakeM20(motion_state=RL)
    robot.direction = 1
    rig = start(ros, robot)
    assert wait_for(lambda: rig.state(connected='true', direction='back'))
    rig.server.RATES = {k: v for k, v in FakeServer.RATES.items() if k != p.BASIC_STATUS}
    begin = time.monotonic()
    rig.stream(twist(0.5), 6.0)
    assert -0.1 in rig.x_since(begin) and 0.1 not in rig.x_since(begin)


def test_direction_back_keeps_cmd_vel_in_base_link(ros):
    """Forward direction Back: X and Y go out negated, the yaw rate does not."""
    robot = FakeM20(motion_state=RL)
    robot.direction = 1
    rig = start(ros, robot)
    assert wait_for(lambda: rig.state(connected='true', direction='back'))
    rig.stream(twist(0.5, 0.2, 0.3), 0.6)
    assert any(items['X'] == -0.1 and items['Y'] == -0.1 and items['Yaw'] == 0.1
               for items in robot.requests_of(p.AXIS))


def test_emergency_stop_during_stand_up_keeps_its_hold(ros):
    """An emergency_stop landing after stand_up read the state is not lifted by stand_up."""
    rig = driving_rig(ros)
    node = rig.node
    real = node.motion_state
    me = threading.current_thread()
    reads = {'n': 0}

    def motion_state():
        state = real()
        if threading.current_thread() is me:
            reads['n'] += 1
            if reads['n'] == 2:            # stand_up's last state read before it releases
                node._abort_seq += 1                                   # emergency_stop's
                node._gate.hold('emergency_stop', time.monotonic())    # first two steps
        return state

    node.motion_state = motion_state
    ok, text = node.stand_up(node._abort_seq)
    assert not ok and 'emergency_stop' in text
    assert 'emergency_stop' in node._gate.holds


def test_rl_control_does_not_lift_a_later_emergency_stop_hold(ros):
    """The same race for rl_control (its "already in RL control" path)."""
    rig = driving_rig(ros)
    node = rig.node
    real = node.motion_state
    me = threading.current_thread()

    def motion_state():
        state = real()
        if threading.current_thread() is me:
            node._abort_seq += 1
            node._gate.hold('emergency_stop', time.monotonic())
        return state

    node.motion_state = motion_state
    ok, _ = node.rl_control(node._abort_seq)
    assert not ok and 'emergency_stop' in node._gate.holds


def test_shutdown_after_a_blocked_service_still_sends_zeros(ros):
    """Stopped while driving and a service blocks: the last axis command is a zero anyway."""
    rig = start(ros, FakeM20(motion_state=RL), response_timeout_sec=2.5)
    assert wait_for(lambda: rig.state(connected='true', usage_mode='regular'))
    rig.stream(twist(), 0.3)
    driving = rig.stream_in_background(twist(0.5), 1.5)
    assert wait_for(lambda: any(items['X'] != 0.0 for items in rig.robot.requests_of(p.AXIS)))
    rig.server.respond = False                       # requests are no longer answered
    client = rig.listener.create_client(Trigger, 'lights_on')
    assert client.wait_for_service(timeout_sec=5.0)
    client.call_async(Trigger.Request())             # blocks the services group for 2.5 s
    time.sleep(0.3)
    rig.stop_executor()                              # main(): waits for lights_on, no timer
    driving.join()
    last_motion = max(now for now, key, items in list(rig.robot.log)
                      if key == p.AXIS and items['X'] != 0.0)
    rig.destroy_driver()                             # main(): then destroy_node()
    time.sleep(0.3)
    after = [items for now, key, items in list(rig.robot.log)
             if key == p.AXIS and now > last_motion]
    assert after and after[-1]['X'] == 0.0 and len(after) >= 3


def test_watchdog_is_not_starved_by_blocking_services(ros):
    """Four services wait on a silent robot: the zeros still follow the stop within 0.7 s."""
    rig = driving_rig(ros, response_timeout_sec=3.0)
    rig.stream(twist(0.5), 1.0)
    rig.server.respond = False
    callers = [threading.Thread(target=rig.call, args=(name,))
               for name in ('lights_on', 'lights_off', 'gait_basic', 'gait_stair')]
    for caller in callers:
        caller.start()
    stop = time.monotonic()
    time.sleep(1.5)
    after = [(now - stop, items['X']) for now, key, items in list(rig.robot.log)
             if key == p.AXIS and now >= stop]
    first_zero = next((dt for dt, x in after if x == 0.0), None)
    assert first_zero is not None and first_zero < 0.7, after
    for caller in callers:
        caller.join()


def test_overspeed_disarms(ros):
    """The robot runs far faster than max_vx (wrong full scale): disarmed, nothing more."""
    robot = FakeM20(motion_state=RL)
    robot.FULL_SCALE = {'X': 20.0, 'Y': 1.0, 'Yaw': 1.5}      # 0.1 -> 2 m/s
    rig = start(ros, robot)
    assert wait_for(lambda: rig.state(connected='true', usage_mode='regular'))
    thread = rig.stream_in_background(twist(0.5), 3.0)
    assert wait_for(lambda: rig.state(velocity='disarmed:overspeed'), timeout=3.0)
    begin = time.monotonic()
    thread.join()
    assert [x for x in rig.x_since(begin) if x != 0.0] == []


# ---------------------------------------------------------------- driver contract


def driver_status(rig, **expected):
    """Return the latest <ns>/driver diagnostics status whose values include expected."""
    name = rig.node.get_namespace().strip('/') + '/driver'
    for array in reversed(list(rig.got['diag'])):
        for status in array.status:
            values = values_of(status)
            if status.name == name and all(values.get(k) == v for k, v in expected.items()):
                return status
    return None


def test_diagnostics_driver_status_has_the_contract_keys(ros):
    """<ns>/driver: connected, control, mode, faults, model, firmware; a fault is an ERROR."""
    rig = driving_rig(ros)
    assert wait_for(lambda: driver_status(rig, connected='true', control='held'))
    status = driver_status(rig, connected='true', control='held')
    values = values_of(status)
    for key in ('connected', 'control', 'mode', 'faults', 'model', 'firmware'):
        assert key in values, key
    assert values['mode'] == 'regular mode, rl_control'
    assert values['model'] == 'Lynx M20' and 'LeftFrontHipX' in values['faults']
    assert status.level == diagnostic_msgs.DiagnosticStatus.ERROR     # the robot reports 0x8001
    rig.robot.errors = []
    assert wait_for(lambda: driver_status(rig, faults=''))
    assert driver_status(rig, faults='').level == diagnostic_msgs.DiagnosticStatus.OK


def test_diagnostics_control_not_held_in_another_usage_mode(ros):
    """Navigation mode (the remote's app took it): control not held, WARN."""
    robot = FakeM20(motion_state=RL)
    robot.errors = []
    robot.usage_mode = p.USAGE_NAVIGATION
    rig = start(ros, robot)
    assert wait_for(lambda: driver_status(rig, connected='true', control='not held'))
    status = driver_status(rig, connected='true', control='not held')
    assert status.level == diagnostic_msgs.DiagnosticStatus.WARN
    assert 'control_right' in values_of(status)['control_detail']


def test_diagnostics_without_a_robot_say_not_connected(ros):
    """No robot: diagnostics at 1 Hz, connected false, ERROR; nothing crashes."""
    rig = start(ros, port=9)                         # discard port: nothing answers
    assert wait_for(lambda: driver_status(rig, connected='false'), timeout=4.0)
    status = driver_status(rig, connected='false')
    assert status.level == diagnostic_msgs.DiagnosticStatus.ERROR
    assert values_of(status)['control'] == 'not held'


def test_invalid_parameters_still_publish_diagnostics(ros):
    """An invalid value: the <ns>/driver status is an ERROR naming it."""
    rig = start(ros, cmd_rate_hz=0.0)
    assert wait_for(lambda: driver_status(rig, connected='false'))
    status = driver_status(rig, connected='false')
    assert status.level == diagnostic_msgs.DiagnosticStatus.ERROR
    assert 'cmd_rate_hz' in status.message


def test_control_right_takes_back_a_takeover(ros):
    """Takeover to navigation mode: control_right asks for regular mode, control held again."""
    robot = FakeM20(motion_state=RL)
    robot.errors = []
    rig = start(ros, robot)
    assert wait_for(lambda: rig.state(connected='true', usage_mode='regular'))
    robot.usage_mode = p.USAGE_NAVIGATION                       # the app takes over
    assert wait_for(lambda: driver_status(rig, control='not held'))
    assert rig.state(usage_mode='navigation') is not None
    start_time = time.monotonic()
    response = rig.call('control_right')
    assert response.success, response.message
    assert 'control held' in response.message
    assert [items['Mode'] for items in robot.since(start_time, p.USAGE_MODE)] == [0]
    assert wait_for(lambda: driver_status(rig, control='held'))
    assert rig.call('control_right').success                    # held: nothing sent
    assert len(robot.since(start_time, p.USAGE_MODE)) == 1


def test_control_right_fails_without_a_robot(ros):
    """No reports: control_right says so."""
    rig = start(ros, port=9)
    response = rig.call('control_right')
    assert not response.success and 'no reports' in response.message


def test_odom_at_its_own_rate_between_reports(ros):
    """odom_rate_hz 50 with motion reports at 20 Hz: about 50 Hz, the pose moving smoothly."""
    rig = driving_rig(ros, odom_rate_hz=50.0)
    rig.got['odom'].clear()
    begin = time.monotonic()
    time.sleep(2.0)
    count = len(rig.got['odom'])
    assert count >= 0.85 * 50.0 * (time.monotonic() - begin), count
    odom = rig.got['odom'][-1]
    assert odom.pose.covariance[0] > 0.0 and odom.twist.covariance[0] > 0.0


def test_odom_stops_when_the_reports_stop(ros):
    """The robot goes silent: no odom after state_timeout_sec."""
    rig = driving_rig(ros)
    rig.server.close()
    time.sleep(1.5)
    rig.got['odom'].clear()
    time.sleep(0.5)
    assert rig.got['odom'] == []


def test_dock_undock_and_charge_state(ros):
    """The dock service is charge_start, undock cancels or stops it; charge_state is latched."""
    robot = FakeM20(motion_state=RL)
    rig = start(ros, robot)
    states = []
    qos_mod = pytest.importorskip('rclpy.qos')
    qos = qos_mod.QoSProfile(depth=1, reliability=qos_mod.ReliabilityPolicy.RELIABLE,
                             durability=qos_mod.DurabilityPolicy.TRANSIENT_LOCAL)
    std_msgs = pytest.importorskip('std_msgs.msg')
    rig.listener.create_subscription(std_msgs.String, 'charge_state',
                                     lambda msg: states.append(msg.data), qos)
    assert wait_for(lambda: states and states[-1] == 'idle')
    begin = time.monotonic()
    response = rig.call('dock')
    assert response.success, response.message
    assert [items['Charge'] for items in robot.since(begin, p.CHARGE)] == [p.CHARGE_START]
    assert 'charge_start' in rig.node._gate.holds
    assert wait_for(lambda: states[-1] == 'docking')
    assert rig.call('undock').success                           # docking: cancel
    assert robot.since(begin, p.CHARGE)[-1]['Charge'] == p.CHARGE_CANCEL
    assert wait_for(lambda: states[-1] == 'idle')
    robot.charge = 2                                            # on the dock, charging
    assert wait_for(lambda: states[-1] == 'charging')
    assert wait_for(lambda: rig.got['battery'] and rig.got['battery'][-1].power_supply_status
                    == sensor_msgs.BatteryState.POWER_SUPPLY_STATUS_CHARGING)
    assert rig.got['battery'][-1].present
    assert rig.call('undock').success                           # charging: leave the dock
    assert robot.since(begin, p.CHARGE)[-1]['Charge'] == p.CHARGE_STOP
    assert wait_for(lambda: states[-1] == 'undocking')
    late = []                                                   # a late subscriber gets it
    rig.listener.create_subscription(std_msgs.String, 'charge_state',
                                     lambda msg: late.append(msg.data), qos)
    assert wait_for(lambda: late == [states[-1]])


def test_imu_relays_the_robots_imu_topic(ros):
    """imu_source topic: imu appears with the first /IMU message, in imu_link, at its rate."""
    topic = f'/imu_in_{os.getpid()}_{next(RIGS)}'
    rig = driving_rig(ros, imu_source='topic', imu_input_topic=topic)
    time.sleep(0.5)
    assert rig.got['imu'] == []
    assert not rig.node.count_publishers(rig.node.get_namespace() + '/imu')
    source = rig.listener.create_publisher(sensor_msgs.Imu, topic, 10)
    msg = sensor_msgs.Imu()
    msg.header.frame_id = 'vendor_imu'
    msg.angular_velocity.z = 0.25
    begin = time.monotonic()
    while time.monotonic() - begin < 1.0:
        source.publish(msg)
        time.sleep(0.01)
    assert wait_for(lambda: len(rig.got['imu']) > 30)
    imu = rig.got['imu'][-1]
    assert imu.header.frame_id == 'imu_link' and imu.angular_velocity.z == 0.25
    assert imu.header.stamp.sec != 0


def test_imu_source_is_checked(ros):
    """An unknown imu_source stops the driver before it contacts the robot."""
    rig = start(ros, imu_source='vendor')
    assert rig.node.invalid and rig.server.heartbeats == 0


def test_contract_parameter_names_win(ros):
    """cmd_timeout and control_frequency (contract names) set the watchdog and the rate."""
    rig = start(ros, cmd_timeout=0.3, control_frequency=25.0)
    assert not rig.node.invalid
    assert rig.node._gate.config.cmd_timeout_sec == pytest.approx(0.3)
    assert rig.node.get_parameter('cmd_timeout_sec').value == pytest.approx(0.5)  # as declared
    assert rig.node._v['cmd_rate_hz'] == pytest.approx(25.0)
    rig = start(ros)
    assert rig.node.get_parameter('cmd_timeout').value == pytest.approx(0.5)      # the one in use
    assert rig.node.get_parameter('control_frequency').value == pytest.approx(20.0)
    assert start(ros, cmd_timeout=-1.0).node.invalid


def driver_process(port: int, *extra: str):
    """Start the installed driver as its own process against the fake robot."""
    import subprocess
    import sys
    args = [sys.executable, '-m', 'm20_driver.driver_node', '--ros-args',
            '-r', f'__ns:=/m20_proc_{os.getpid()}_{next(RIGS)}',
            '-p', 'robot_ip:=127.0.0.1', '-p', f'robot_port:={port}',
            '-p', 'local_ip:=127.0.0.1', '-p', 'imu_source:=protocol'] + list(extra)
    return subprocess.Popen(args, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


@pytest.mark.parametrize('sig', ['SIGTERM', 'SIGINT'])
def test_signal_sends_zeros_and_exits_within_2_s(sig):
    """SIGTERM or SIGINT while driving and a service blocks: zeros out, exit within 2 s."""
    import signal
    robot = FakeM20(motion_state=RL)
    server = FakeServer(robot, rate_scale=2.0)
    process = driver_process(server.port, '-p', 'response_timeout_sec:=5.0')
    try:
        assert wait_for(lambda: server.heartbeats > 0, timeout=10.0)
        # drive through the protocol: the driver's own cmd_vel needs a ROS publisher
        rclpy.init()
        node = rclpy.create_node('m20_signal_test')
        ns = process.args[process.args.index('-r') + 1].split(':=')[1]
        pub = node.create_publisher(geometry_msgs.Twist, f'{ns}/cmd_vel', 10)
        client = node.create_client(Trigger, f'{ns}/lights_on')
        assert client.wait_for_service(timeout_sec=10.0)
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            pub.publish(twist())
            time.sleep(0.05)
        moving = time.monotonic()
        while not any(i['X'] != 0.0 for i in robot.since(moving, p.AXIS)):
            pub.publish(twist(0.5))
            time.sleep(0.05)
            assert time.monotonic() - moving < 10.0, 'never drove'
        server.respond = False
        client.call_async(Trigger.Request())             # blocks a service thread for 5 s
        time.sleep(0.2)
        pub.publish(twist(0.5))
        stop = time.monotonic()
        process.send_signal(getattr(signal, sig))
        process.wait(timeout=5.0)
        took = time.monotonic() - stop
        node.destroy_node()
        rclpy.shutdown()
        assert took < 2.0, took
        after = [items['X'] for items in robot.since(stop, p.AXIS)]
        assert after and after[-1] == 0.0
    finally:
        if process.poll() is None:
            process.kill()
        server.close()


# ---------------------------------------------------------------- velocity_via nav_cmd


def nav_cmd_rig(ros, robot=None, **kwargs):
    """Return a nav_cmd rig and the list of NavCmd messages it publishes."""
    drdds = pytest.importorskip('drdds.msg')
    topic = f'/nav_cmd_{os.getpid()}_{next(RIGS)}'
    rig = start(ros, robot, velocity_via='nav_cmd', nav_cmd_topic=topic, **kwargs)
    got = []
    rig.listener.create_subscription(drdds.NavCmd, topic, got.append, 10)
    return rig, got


def test_nav_cmd_publishes_velocities_in_navigation_mode(ros):
    """velocity_via nav_cmd: cmd_vel in m/s on /NAV_CMD at 10 Hz, zeros after, no axis."""
    robot = FakeM20(motion_state=RL)
    robot.usage_mode = p.USAGE_NAVIGATION
    rig, got = nav_cmd_rig(ros, robot)
    assert wait_for(lambda: rig.state(connected='true', usage_mode='navigation'))
    assert wait_for(lambda: driver_status(rig, control='held'))
    rig.stream(twist(), 0.3)
    begin = time.monotonic()
    rig.stream(twist(0.3, -0.1, 0.4), 2.0)
    moving = [m for m in got if m.data.x_vel != 0.0]
    assert moving, 'no NavCmd'
    last = moving[-1]
    assert last.data.x_vel == pytest.approx(0.3) and last.data.y_vel == pytest.approx(-0.1)
    assert last.data.yaw_vel == pytest.approx(0.4) and last.header.timestamp.sec > 0
    assert 15 <= len(moving) <= 25, len(moving)                    # about 10 Hz for 2 s
    assert [i for i in robot.since(begin, p.AXIS)] == []           # no axis command at all
    time.sleep(1.5)
    assert got[-1].data.x_vel == 0.0                               # the stop burst
    count = len(got)
    time.sleep(0.5)
    assert len(got) == count                                       # then silence


def test_nav_cmd_regular_mode_is_a_takeover_and_control_right_asks_navigation(ros):
    """With nav_cmd the needed mode is navigation: regular latches, control_right fixes it."""
    robot = FakeM20(motion_state=RL)
    robot.usage_mode = p.USAGE_NAVIGATION
    robot.errors = []
    rig, got = nav_cmd_rig(ros, robot)
    assert wait_for(lambda: driver_status(rig, control='held'))
    robot.usage_mode = p.USAGE_REGULAR
    assert wait_for(lambda: driver_status(rig, control='not held'))
    assert wait_for(lambda: rig.state(velocity='takeover (regular mode): hand back in the '
                                      'app/remote or call navigation_mode'))
    begin = time.monotonic()
    response = rig.call('control_right')
    assert response.success, response.message
    assert [items['Mode'] for items in robot.since(begin, p.USAGE_MODE)] == [p.USAGE_NAVIGATION]
    response = rig.call('regular_mode')                            # leaves navigation: a hold
    assert response.success
    assert 'regular_mode' in rig.node._gate.holds
    assert rig.call('navigation_mode').success
    assert 'regular_mode' not in rig.node._gate.holds


def test_nav_cmd_without_drdds_does_not_start(ros):
    """velocity_via nav_cmd where no drdds is installed: invalid, the robot is not contacted."""
    try:
        import drdds.msg  # noqa: F401
    except ImportError:
        pass
    else:
        pytest.skip('drdds is installed here')
    rig = start(ros, velocity_via='nav_cmd')
    assert rig.node.invalid and any('drdds' in text for text in rig.node.invalid)
    assert rig.server.heartbeats == 0


def test_velocity_via_is_checked(ros):
    """An unknown velocity_via stops the driver."""
    rig = start(ros, velocity_via='protocol')
    assert rig.node.invalid and rig.server.heartbeats == 0

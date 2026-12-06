from houston_pkg.houston_functions import scale_controller_input, publish_boolean, _scale_to_unit, parse_joystick, joy_arm_callback, publish_twist_get_msg, publish_arm_commands, set_button_enabled, check_if_stale_and_set_msg, publish_loop, try_parse_joystick_publish
from geometry_msgs.msg import Twist
from rclpy.time import Time
import pytest
import numpy as np

def test_scale_controller_input():
    np.testing.assert_allclose(scale_controller_input(0.5), 0.2685281070883853, atol=1e-6)
    np.testing.assert_allclose(scale_controller_input(0.25), 0.1142138192803201, atol=1e-6)
    np.testing.assert_allclose(scale_controller_input(0.98387), 0.9572620235040501, atol=1e-6)

def test_publish_boolean():
    class MockPub:
        def __init__(self):
            self.msg = None
        def publish(self, msg):
            self.msg = msg

    mock_pub = MockPub()
    publish_boolean(True, mock_pub)
    assert mock_pub.msg == Bool(True)
    publish_boolean(False, mock_pub)
    assert mock_pub.msg == Bool(False)

def test_scale_to_unit():
    np.testing.assert_allclose(_scale_to_unit(1, 1, 1), (1, 1, 1), atol=1e-6)
    np.testing.assert_allclose(_scale_to_unit(.847, .193, .957), (.847, .193, .957), atol=1e-6)
    np.testing.assert_allclose(_scale_to_unit(1, 13, 5), (0.07692307692307693, 1.0, 0.38461538461538464), atol=1e-6)
    np.testing.assert_allclose(_scale_to_unit(28, 44, 44) ,(0.6363636363636364, 1.0, 1.0), atol=1e-6)


def test_parse_joystick():
    pass
    #assert parse_joystick(mock cfg_list : not a list, mock msg : any, expo_enabled : Boolean) is {"axis": {}, "button": {}}
    #assert parse_joystick(mock cfg_list : list, mock msg : any, expo_enabled : Boolean) is {"axis": (expected axis values), "button": (expected button values)}

def test_joy_arm_callback():
    pass
    # assert joy_arm_callback(mock msg : any) is (expected return_map)

def test_publish_twist_get_msg():
    pass
    # assert publish_twist_get_msg(mock axis_values : any, mock button_values : any) is (expected returned msg : Twist)

def test_publish_arm_commands():
    axis_values = {
        'base_yaw_input': 0.5,
        'base_pitch_input': -0.25,
        'elbow_pitch_input': 1.0,
        'wrist_yaw_input': 0.0,
        'wrist_up_input': 0.8,
        'wrist_down_input': 0.2,
        }
    button_values = {
        'claw_open_input': 1,
        'claw_close_input': 0,
    }
    expected = [0.5, -0.25, 1.0, 0.0, 0.3, 1.0]
    msg = publish_arm_commands(axis_values, button_values)
    assert list(msg.data) == pytest.approx(expected)
    # assert publish_arm_commands(mock axis_values : any, mock button_values : any) is (expected returned msg : Float32MultiArray)

class MockEnabled:
    def __init__(self):
        self.calls = []
    def set_enabled(self, enabled, source):
        self.calls.append((enabled, source))

def test_set_button_enabled():
    mock_enabled = MockEnabled()
    set_button_enabled({'stabilize_toggle': 1}, 'stabilize_toggle', 0, mock_enabled.set_enabled, False)
    assert mock_enabled.calls == [(True, 'controller')]

    mock_enabled = MockEnabled()
    set_button_enabled({'stabilize_toggle': 1}, 'stabilize_toggle', 0, mock_enabled.set_enabled, True)
    assert mock_enabled.calls == [(False, 'controller')]

    mock_enabled = MockEnabled()
    set_button_enabled({'stabilize_toggle': 1}, 'stabilize_toggle', 1, mock_enabled.set_enabled, False)
    assert mock_enabled.calls == []

    mock_enabled = MockEnabled()
    set_button_enabled({}, 'stabilize_toggle', 0, mock_enabled.set_enabled, True)
    assert mock_enabled.calls == []

class MockLogger:
    def __init__(self):
        self.warning = None
        self.information = None
        self.error_msg = None
    def warn(self, warnmsg):
        self.warning = warnmsg
    def info(self, infomsg):
        self.information = infomsg
    def error(self, errmsg):
        self.error_msg = errmsg

class MockClock:
    def __init__(self, seconds):
        self.seconds = seconds
    def now(self):
        return Time(seconds=self.seconds)
    
def test_check_if_stale_and_set_msg():
    stabilizer_twist = Twist()
    stabilizer_twist.linear.x = 0.6
    stabilizer_twist.angular.z = 0.1

    def run(last_stabilizer_time):
        mock_enabled = MockEnabled()
        mock_logger = MockLogger()
        msg = Twist()
        msg.linear.x = 0.8
        msg.angular.z = 0.2
        check_if_stale_and_set_msg(MockClock(1.0), last_stabilizer_time, stabilizer_twist, 0.5, mock_enabled.set_enabled, mock_logger, msg)
        return mock_enabled.calls, mock_logger.warning, msg

    # Stale: last data 1.0s ago, timeout 0.5s -> turn off, warn, msg untouched
    calls, warning, msg = run(Time(seconds=0.0))
    assert calls == [(False, 'stale_data')]
    assert warning == "Stabilizer messages stale; stabilization disabled"
    assert msg.linear.x == pytest.approx(0.8)
    assert msg.angular.z == pytest.approx(0.2)

    # Fresh: last data 0.1s ago -> corrections added in
    calls, warning, msg = run(Time(seconds=0.9))
    assert calls == []
    assert warning is None
    assert msg.linear.x == pytest.approx(1.0)   # 0.8 + 0.6 = 1.4, scaled down to 1.0
    assert msg.angular.z == pytest.approx(0.3)  # 0.2 + 0.1 = 0.3, already under 1

    # No stabilizer data yet -> nothing happens
    calls, warning, msg = run(None)
    assert calls == []
    assert warning is None
    assert msg.linear.x == pytest.approx(0.8)
    assert msg.angular.z == pytest.approx(0.2)

    # First test condition where stale
    # check_if_stale_and_set_msg(mock clock : any, test-specific last_stabilizer_time : any, test-specific last_stabilizer_twist : any, mock stabilizer_timeout : any, mock_stabilize_enabler.set_stabilize_enabled, mock_logger, mock_msg)
    # assert mock_logger.warning is "Stabilizer messages stale; stabilization disabled"
    # assert mock_stabilize_enabler.ran_stabilize_enabler is true
    
    # then test condition where not stale
    # check_if_stale_and_set_msg(mock clock : any, test-specific last_stabilizer_time : any, test-specific last_stabilizer_twist : any, mock stabilizer_timeout : any, mock_stabilize_enabler.set_stabilize_enabled, mock_logger, mock_msg)
    # assert mock_msg has established values

class MockTwistPub:
        def __init__(self):
            self.published = None
        def publish(self, twist):
            self.published = twist

def test_publish_loop():
    def run(joy_msg, last_joy_time, was_stale):
        mock_logger = MockLogger()
        mock_twist_pub = MockTwistPub()
        result = publish_loop(joy_msg, MockClock(1.0), last_joy_time, 0.5, was_stale, mock_logger, mock_twist_pub)
        return result, mock_logger, mock_twist_pub.published

    joy_msg = 'some joystick message'

    # No joystick message yet -> nothing happens
    result, logger, published = run(None, None, False)
    assert result is None
    assert published is None

    # Just went stale -> stop the robot and warn
    result, logger, published = run(joy_msg, Time(seconds=0.0), False)
    assert result is True
    assert published == Twist()
    assert logger.warning == "Thruster joystick input stale; publishing neutral twist"

    # Still stale -> keep stopping, but don't warn again
    result, logger, published = run(joy_msg, Time(seconds=0.0), True)
    assert result is True
    assert published == Twist()
    assert logger.warning is None

    # Came back after being stale -> log restored
    result, logger, published = run(joy_msg, Time(seconds=0.9), True)
    assert result is False
    assert published is None
    assert logger.information == "Thruster joystick input restored"

    # Normal -> nothing published, nothing logged
    result, logger, published = run(joy_msg, Time(seconds=0.9), False)
    assert result is False
    assert published is None
    assert logger.warning is None
    assert logger.information is None

    # assert #publish_loop(None, mock clock, sample last_joy_thruster_time, sample joy_thruster_timeout, sample joy_thruster_stale : boolean, mock_logger, mock_twist_pub) is None
    #(other tests based on ROS-run expectations)
    # assert publish_loop(last_joy_thruster_msg : sample msg, mock clock, sample last_joy_thruster_time, sample joy_thruster_timeout, sample joy_thruster_stale : boolean, mock_logger, mock_twist_pub) is True
    # assert publish_loop(last_joy_thruster_msg : sample msg, mock clock, sample last_joy_thruster_time, sample joy_thruster_timeout, sample joy_thruster_stale : boolean, mock_logger, mock_twist_pub) is False

def test_try_parse_joystick_publish():
    received = {}

    def fake_parse(msg, cfg_type):
        received['msg'] = msg
        received['cfg_type'] = cfg_type
        return {"axis": {'yaw': 0.5}, "button": {'roll_left': 1}}

    def fake_publish(axis_values, button_values):
        received['axis'] = axis_values
        received['button'] = button_values

    # Normal: message goes to parse, parsed result goes to publish
    mock_logger = MockLogger()
    try_parse_joystick_publish('joy msg', fake_parse, fake_publish, mock_logger)
    assert received == {
        'msg': 'joy msg',
        'cfg_type': 'thruster_control',
        'axis': {'yaw': 0.5},
        'button': {'roll_left': 1},
    }
    assert mock_logger.error_msg is None

    # Parse fails: error is logged instead of crashing
    def broken_parse(msg, cfg_type):
        raise ValueError("bad config")

    mock_logger = MockLogger()
    try_parse_joystick_publish('joy msg', broken_parse, fake_publish, mock_logger)
    assert mock_logger.error_msg == "Error processing thruster joystick input: bad config"
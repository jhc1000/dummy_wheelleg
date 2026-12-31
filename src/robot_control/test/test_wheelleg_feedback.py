from types import SimpleNamespace

from robot_control.WheellegController.wheelleg_feedback import WheellegFeedbackHealth


def motor(name='wheelleg_q1', online=True, error=0, sec=10):
    return SimpleNamespace(name=name, online=online, error_code=error,
                           header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=0)))


def test_requires_online_recent_nonfaulted_motor_frames():
    health = WheellegFeedbackHealth(['wheelleg_q1'], 0.5)
    assert not health.valid(10_000_000_000)
    health.update(SimpleNamespace(motors=[motor()]))
    assert health.valid(10_100_000_000)
    assert not health.valid(11_000_000_000)
    for state in (motor(online=False), motor(error=1), motor(sec=0)):
        health.update(SimpleNamespace(motors=[state]))
        assert not health.valid(10_100_000_000)


def test_missing_motor_is_invalid():
    health = WheellegFeedbackHealth(['wheelleg_q1', 'wheelleg_q2'], 0.5)
    health.update(SimpleNamespace(motors=[motor()]))
    assert not health.valid(10_100_000_000)

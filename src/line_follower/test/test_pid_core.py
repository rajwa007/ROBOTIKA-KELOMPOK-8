from line_follower.pid_core import PID, line_error


def test_line_error_cases():
    assert line_error(False, False, False) is None
    assert line_error(False, True, False) == 0.0
    assert line_error(True, False, False) == -1.0
    assert line_error(False, False, True) == 1.0
    assert line_error(True, True, False) == -0.5
    assert line_error(False, True, True) == 0.5
    assert line_error(True, True, True) == 0.0


def test_pid_proportional_and_output_limit():
    pid = PID(2.0, 0.0, 0.0, output_limit=1.0)
    assert pid.compute(0.25, 0.05) == 0.5
    assert pid.compute(5.0, 0.05) == 1.0


def test_pid_integral_is_clamped():
    pid = PID(0.0, 1.0, 0.0, integral_limit=0.2, output_limit=10.0)
    for _ in range(100):
        out = pid.compute(1.0, 0.1)
    assert abs(out - 0.2) < 1e-9


def test_pid_no_derivative_kick_on_first_call():
    pid = PID(0.0, 0.0, 1.0, output_limit=100.0)
    assert pid.compute(1.0, 0.1) == 0.0
    assert abs(pid.compute(2.0, 0.1) - 10.0) < 1e-9

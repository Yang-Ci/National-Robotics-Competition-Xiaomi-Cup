import pytest

from cup.interaction import Inputs, StartGate, local_inputs
from cup.route import Step


def test_requires_wired_arming_and_stable_disconnect():
    inputs = Inputs()
    gate = StartGate(0.0)

    def feed(connected, stamp, ready=True):
        inputs.update_power(connected, stamp)
        return gate.check(stamp, inputs.snapshot()[0], ready)

    assert feed(False, 0.1) is None
    assert feed(False, 0.4) is None
    assert feed(True, 1.0) is None
    assert feed(True, 1.4, False) is None
    assert not gate.armed
    assert feed(True, 1.6) is None and gate.armed
    assert feed(False, 2.0) is None
    assert feed(False, 2.25) == 2.0


def test_cannot_arm_after_loss():
    inputs = Inputs()
    gate = StartGate(0.0)
    inputs.update_power(True, 1.0)
    inputs.update_power(True, 1.5)
    gate.check(1.5, inputs.snapshot()[0], True)
    assert gate.armed
    gate.check(5.0, inputs.snapshot()[0], True)
    assert not gate.armed
    with pytest.raises(RuntimeError):
        gate.check(121.0, None, True)


def test_local_touch_only_in_bay():
    inputs = Inputs()
    inputs.update_power(False, 1.0)
    inputs.touch(1.1)
    wait = Step("wait", "bay")
    assert local_inputs(inputs, wait, 1.2, 1.3) == (False, False)
    inputs.touch(1.4)
    assert local_inputs(inputs, wait, 1.2, 1.5) == (True, False)
    assert local_inputs(inputs, Step("walk", "road"), 1.2, 1.5) == (False, False)
    assert local_inputs(inputs, wait, 1.2, 2.1) == (False, False)
    with pytest.raises(RuntimeError):
        local_inputs(inputs, wait, 1.2, 4.0)
    inputs.update_power(True, 4.2)
    with pytest.raises(RuntimeError):
        local_inputs(inputs, wait, 4.0, 4.3)
    inputs.update_power(True, 4.5)
    assert local_inputs(inputs, Step("charge", "dock"), 4.0, 4.6) == (False, True)

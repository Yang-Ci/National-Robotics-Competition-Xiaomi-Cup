import pytest

from cup.benchmark import trial
from cup.config import load_config


@pytest.mark.parametrize("reverse", [False, True])
def test_closed_loop_rgb(reverse):
    m = trial(load_config(), reverse, noise=True)
    assert m.seconds < 120.0
    assert m.max_error < 0.10 and m.rms_error < 0.04
    assert m.paired > 50 and m.single > 50

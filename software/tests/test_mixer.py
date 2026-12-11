import pytest
from rov import config, mixer

FL, FR, RL, RR, VL, VR = range(6)


def test_zero_in_zero_out():
    assert mixer.mix() == [0.0] * 6


def test_pure_surge_drives_all_horizontal_forward():
    m = mixer.mix(surge=0.5)
    assert m[:4] == [0.5] * 4 and m[4:] == [0.0, 0.0]


def test_pure_sway_left_signs():
    m = mixer.mix(sway=0.5)
    assert m[FR] > 0 and m[RL] > 0 and m[FL] < 0 and m[RR] < 0


def test_pure_yaw_ccw_signs():
    m = mixer.mix(yaw=0.5)
    assert m[FR] > 0 and m[RR] > 0 and m[FL] < 0 and m[RL] < 0


def test_heave_uses_only_vertical():
    m = mixer.mix(heave=0.4)
    assert m[:4] == [0.0] * 4 and m[VL] == m[VR] == 0.4


def test_roll_is_differential_vertical():
    m = mixer.mix(roll=0.3)
    assert m[VL] == pytest.approx(0.3) and m[VR] == pytest.approx(-0.3)


def test_pure_motions_produce_no_net_cross_force():
    # Sway must cancel in surge: the four horizontal surge components sum to zero net surge demand per pair.
    m = mixer.mix(sway=0.6)
    assert sum(m[:4]) == pytest.approx(0.0)
    m = mixer.mix(yaw=0.6)
    assert sum(m[:4]) == pytest.approx(0.0)


def test_saturation_scales_and_keeps_direction():
    m = mixer.mix(surge=1.0, sway=1.0, yaw=1.0)
    assert max(abs(v) for v in m) == pytest.approx(1.0)
    raw = [1 - 1 - 1, 1 + 1 + 1, 1 + 1 - 1, 1 - 1 + 1]  # FL FR RL RR before scaling
    ratio = m[FR] / raw[1]
    assert m[FL] == pytest.approx(raw[0] * ratio)
    assert m[RL] == pytest.approx(raw[2] * ratio)


def test_inputs_are_clamped():
    assert mixer.mix(surge=5.0)[:4] == [1.0] * 4


def test_microseconds_neutral_range_and_clamp():
    assert mixer.to_microseconds([0.0] * 6) == [1500] * 6
    assert mixer.to_microseconds([1.0] * 6) == [1900] * 6
    assert mixer.to_microseconds([-1.0] * 6) == [1100] * 6


def test_deadband_and_polarity():
    assert mixer.to_microseconds([0.02] * 6) == [1500] * 6
    out = mixer.to_microseconds([0.5] * 6, polarity=(1, -1, 1, 1, 1, 1))
    assert out[0] == 1700 and out[1] == 1300

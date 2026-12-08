import pytest

from fastrak_control.mixer import mix_twist


def test_forward():
    cmd = mix_twist(0.1, 0.0, 1.2, 0.2)
    assert cmd.left == 500
    assert cmd.right == 500


def test_spin():
    cmd = mix_twist(0.0, 0.2, 1.0, 0.2)
    assert cmd.left == -500
    assert cmd.right == 500


def test_saturation_preserves_ratio():
    cmd = mix_twist(1.0, 0.0, 1.0, 0.2)
    assert cmd.left == 1000
    assert cmd.right == 1000


def test_saturation_preserves_turn_radius():
    """Scaling both wheels equally keeps the commanded curvature.

    A per-wheel clamp would cut the corner instead of just slowing down, which
    is the difference between arriving late and leaving the intended path.
    """
    unsaturated = mix_twist(0.10, 0.20, 1.0, 0.5)
    saturated = mix_twist(1.00, 2.00, 1.0, 0.5)
    assert saturated.left / saturated.right == pytest.approx(
        unsaturated.left / unsaturated.right
    )


def test_zero_command_is_exactly_neutral():
    cmd = mix_twist(0.0, 0.0, 1.2, 0.25)
    assert cmd.left == 0
    assert cmd.right == 0


@pytest.mark.parametrize(
    "track,max_wheel", [(0.0, 1.0), (-1.0, 1.0), (1.0, 0.0), (1.0, -1.0)]
)
def test_rejects_impossible_geometry(track, max_wheel):
    with pytest.raises(ValueError):
        mix_twist(0.0, 0.0, track, max_wheel)


@pytest.mark.parametrize("linear, angular", [
    (float("nan"), 0.0),
    (0.0, float("nan")),
    (float("inf"), 0.0),
    (0.0, float("-inf")),
])
def test_non_finite_input_commands_zero(linear, angular):
    cmd = mix_twist(linear, angular, 1.2, 0.25)
    assert (cmd.left, cmd.right) == (0, 0)

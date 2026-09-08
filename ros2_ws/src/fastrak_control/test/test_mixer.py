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


def test_bad_geometry():
    try:
        mix_twist(0.0, 0.0, 0.0, 1.0)
        assert False
    except ValueError:
        pass

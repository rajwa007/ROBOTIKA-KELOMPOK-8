from ir_logic import classify_black


def test_black_mark_maps_to_one():
    assert classify_black([0.1], 0.25) == (1, 0.1)


def test_white_background_maps_to_zero():
    assert classify_black([0.9], 0.25) == (0, 0.9)


def test_multiple_rays_use_mean_intensity():
    assert classify_black([0.1, 0.2], 0.25) == (1, 0.15)


def test_missing_intensity_returns_none():
    assert classify_black([], 0.25) is None

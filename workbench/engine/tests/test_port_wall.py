from build123d import Box, Pos

from tcad.port_wall import check_port_wall


def test_connector_on_both_end_walls_requires_a_clear_opening_and_full_frame():
    case = Pos(0, 0, 7.5) * Box(56, 38, 15) - Pos(0, 0, 9) * Box(52, 32.4, 14)
    for sign, entry in ((-1, "-x"), (1, "+x")):
        def check(part, height=7, z=8, depth=2):
            return check_port_wall(part, (sign * 28, 6, z), entry, (13, height), depth, 2)

        good = case - Pos(sign * 27, 6, 8) * Box(4, 13, 7)
        assert check(good)[0] == "pass"
        assert check(good, depth=2.1)[0] == "fail"
        assert check(case - Pos(sign * 27, 0, 8) * Box(4, 13, 7))[0] == "fail"
        assert check(case - Pos(sign * 27, 6, 8) * Box(4, 12, 7))[0] == "fail"
        assert check(case - Pos(sign * 27, 6, 8) * Box(4, 14, 7))[0] == "fail"
        # Even with the larger opening declared, there is only 0.5 mm above it.
        thin = case - Pos(sign * 27, 6, 9.5) * Box(4, 13, 10)
        assert check(thin, height=10, z=9.5)[0] == "fail"
        # An intact outer silhouette can hide an interrupted frame near the back.
        assert check(good - Pos(sign * 26.2, 13, 8) * Box(0.5, 0.5, 1))[0] == "fail"


def test_flush_blind_floor_and_buried_mouth_are_not_through_ports():
    stock = Box(30, 20, 6)
    blind = stock - Pos(0, 0, 2) * Box(13, 7, 2)
    assert check_port_wall(blind, (0, 0, 3), "+z", (13, 7), 2, 2)[0] == "fail"
    through = stock - Box(13, 7, 8)
    assert check_port_wall(through, (0, 0, 2), "+z", (13, 7), 2, 2)[0] == "fail"
    assert check_port_wall(through, (0, 0, 3), "+z", (13, 7), 6, 2)[0] == "pass"


def test_unclaimed_side_windows_need_review_but_a_blind_recess_is_not_a_port():
    from tcad.connector import _side_windows

    case = Pos(0, 0, 7.5) * Box(56, 38, 15) - Pos(0, 0, 9) * Box(52, 32.4, 14)
    shallow = case - Pos(-28, 6, 8) * Box(2, 13, 7)
    assert not list(_side_windows(shallow, {2}))
    opened = case - Pos(-27, 6, 8) * Box(4, 13, 7)
    assert list(_side_windows(opened, {2})) == [("-x", (-28, 6, 8), (13, 7))]

import pytest

from himat_simtools.mavlink_lite import landing_target_v2, param_set_v2

mav = pytest.importorskip("pymavlink.dialects.v20.ardupilotmega")


@pytest.mark.parametrize("name,value,seq", [("SIM_GPS_GLITCH_X", 4.05e-6, 0), ("SIM_GPS_GLITCH_Y", -1.2e-5, 77),
                                            ("SIM_GPS_ACC", 0.45, 255), ("SIM_GPS_GLITCH_X", 0.0, 3)])
def test_matches_pymavlink(name, value, seq):
    m = mav.MAVLink(None, srcSystem=250, srcComponent=190)
    m.seq = seq
    ref = m.param_set_encode(1, 1, name.encode(), value, mav.MAV_PARAM_TYPE_REAL32).pack(m)
    assert param_set_v2(seq, 250, 190, 1, 1, name, value) == ref


def test_landing_target_matches_pymavlink():
    m = mav.MAVLink(None, srcSystem=1, srcComponent=197)
    m.seq = 9
    ref = m.landing_target_encode(123456789, 0, mav.MAV_FRAME_BODY_FRD, 0.0, 0.0, 2.95, 0.0, 0.0,
                                  0.012, -0.034, 2.95, [1, 0, 0, 0], mav.LANDING_TARGET_TYPE_VISION_FIDUCIAL,
                                  1).pack(m)
    assert landing_target_v2(9, 1, 197, 123456789, 0.012, -0.034, 2.95, 2.95) == ref

"""MavLink (field/himat_field/mav.py) against a fake vehicle over UDP with real pymavlink packets.

The field drone is SYSID_THISMAV 13 (backup 2026-11-29): the link must take its target ids from the vehicle heartbeat,
ignore a GCS (system 255) on the same link, never assume system 1, and never send before it knows the target.
"""
import socket
import sys
import time
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "field"))
mavutil = pytest.importorskip("pymavlink.mavutil")


def free_port():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


def wait_for(fn, timeout=3.0):
    t = time.monotonic() + timeout
    while time.monotonic() < t:
        if fn():
            return True
        time.sleep(0.02)
    return False


def recv_types(conn, types, timeout=3.0):
    got = []
    t = time.monotonic() + timeout
    while time.monotonic() < t:
        m = conn.recv_match(type=types, blocking=True, timeout=0.2)
        if m is not None:
            got.append(m)
    return got


@pytest.fixture
def link_and_vehicle():
    from himat_field.mav import MavLink
    port = free_port()
    link = MavLink(f"udpin:127.0.0.1:{port}")
    link.start()
    veh = mavutil.mavlink_connection(f"udpout:127.0.0.1:{port}", source_system=13, source_component=1,
                                     dialect="ardupilotmega")
    gcs = mavutil.mavlink_connection(f"udpout:127.0.0.1:{port}", source_system=255, source_component=190,
                                     dialect="ardupilotmega")
    yield link, veh, gcs
    link.stop()


def vehicle_hb(veh, custom_mode=0, armed=False):
    m = mavutil.mavlink
    veh.mav.heartbeat_send(m.MAV_TYPE_QUADROTOR, m.MAV_AUTOPILOT_ARDUPILOTMEGA,
                           m.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED | (m.MAV_MODE_FLAG_SAFETY_ARMED if armed else 0),
                           custom_mode, m.MAV_STATE_STANDBY)


def test_target_from_heartbeat_system_13(link_and_vehicle):
    link, veh, gcs = link_and_vehicle
    m = mavutil.mavlink
    with pytest.raises(RuntimeError):                         # nothing is sent before a vehicle heartbeat
        link.command_long(400, 1)
    gcs.mav.heartbeat_send(m.MAV_TYPE_GCS, m.MAV_AUTOPILOT_INVALID, 0, 0, 0)          # GCS first: ignored
    gcs.mav.local_position_ned_send(0, 9, 9, 9, 0, 0, 0)
    time.sleep(0.2)
    assert link.target is None and link.pos_ned is None
    vehicle_hb(veh, custom_mode=4)                            # GUIDED
    assert wait_for(lambda: link.target == (13, 1))
    assert wait_for(lambda: link.mode == "GUIDED")
    veh.mav.local_position_ned_send(0, 1.0, 2.0, -3.0, 0, 0, 0)
    veh.mav.attitude_send(0, 0.0, 0.0, 0.5, 0, 0, 0)
    gcs.mav.local_position_ned_send(0, 9, 9, 9, 0, 0, 0)    # another system: must not overwrite
    assert wait_for(lambda: link.pos_ned is not None and link.att is not None)
    time.sleep(0.2)
    assert list(link.pos_ned) == pytest.approx([1.0, 2.0, -3.0])
    # commands go to 13/1, from our companion ids (245/191), never to system 1
    link.command_long(400, 1)
    link.set_mode("LOITER")
    link.request_streams(25, 25)
    link.send_vel_yaw([0.1, 0.0, 0.0], 0.0)
    got = recv_types(veh, ["COMMAND_LONG", "SET_MODE", "SET_POSITION_TARGET_LOCAL_NED"], timeout=1.5)
    assert len(got) >= 6
    for g in got:
        assert g.target_system == 13
        assert (g.get_srcSystem(), g.get_srcComponent()) == (245, 191)
        if g.get_type() in ("COMMAND_LONG", "SET_POSITION_TARGET_LOCAL_NED"):
            assert g.target_component == 1
    ivals = [g for g in got if g.get_type() == "COMMAND_LONG" and g.command == 511]
    assert {int(g.param1) for g in ivals} == {32, 30, 33} and any(int(g.param2) == 40000 for g in ivals)


def test_gcs_source_id_refused():
    from himat_field.mav import MavLink
    with pytest.raises(ValueError):
        MavLink(f"udpin:127.0.0.1:{free_port()}", source_system=255)


def test_statustext_and_rx_rates(link_and_vehicle):
    link, veh, gcs = link_and_vehicle
    with pytest.raises(RuntimeError):                     # nothing before the vehicle heartbeat
        link.send_statustext("HiMAT active")
    vehicle_hb(veh)
    assert wait_for(lambda: link.target == (13, 1))
    for i in range(11):
        veh.mav.local_position_ned_send(i * 40, 0, 0, 0, 0, 0, 0)
        time.sleep(0.04)
    link.send_statustext("HiMAT OVERRIDE (LOITER)", 4)
    got = recv_types(veh, ["STATUSTEXT"], timeout=1.0)
    assert len(got) == 1 and got[0].text == "HiMAT OVERRIDE (LOITER)" and got[0].severity == 4
    assert (got[0].get_srcSystem(), got[0].get_srcComponent()) == (245, 191)
    r = link.rx_rates()["LOCAL_POSITION_NED"]
    assert 15 < r < 35                                     # ~25 Hz sent

"""Fake GCS on SITL SERIAL2 (tcp 5763): sends GCS heartbeats, records STATUSTEXT forwarded by ArduPilot."""
import json, sys, time
from pymavlink import mavutil
out, t_end = sys.argv[1], time.time() + float(sys.argv[2])
got = []
while time.time() < t_end:
    try:
        c = mavutil.mavlink_connection("tcp:127.0.0.1:5763", source_system=255, source_component=190, autoreconnect=False)
    except Exception:
        time.sleep(1.0); continue
    last_hb = 0
    try:
        while time.time() < t_end:
            if time.time() - last_hb > 1:
                c.mav.heartbeat_send(6, 8, 0, 0, 0); last_hb = time.time()
            m = c.recv_match(type="STATUSTEXT", blocking=True, timeout=0.5)
            if m is not None:
                got.append({"t": time.time(), "src": [m.get_srcSystem(), m.get_srcComponent()], "sev": m.severity, "text": m.text})
                json.dump(got, open(out, "w"), indent=1)
    except Exception:
        time.sleep(1.0)
json.dump(got, open(out, "w"), indent=1)

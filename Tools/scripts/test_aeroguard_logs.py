#!/usr/bin/env python3
"""Validate AeroGuard log joins and derived fields in a supplied DataFlash BIN.

AP_FLAKE8_CLEAN
"""

import argparse
import math

from pymavlink import mavutil


def validate(path):
    source = mavutil.mavlink_connection(path)
    frames = {}
    tracks = {}
    qualities = {}
    derived = {}
    status_count = 0
    try:
        while True:
            msg = source.recv_msg()
            if msg is None:
                break
            name = msg.get_type()
            if name == "AGFR":
                assert msg.TimeUS not in frames, "Duplicate snapshot timestamp"
                frames[msg.TimeUS] = msg
            elif name in ("AGTR", "AGQL", "AGTG"):
                target = {"AGTR": tracks, "AGQL": qualities, "AGTG": derived}[name]
                target.setdefault(msg.TimeUS, []).append(msg)
            elif name == "AGST":
                status_count += 1
                if msg.Flags & 8:
                    assert msg.Flags & 1 and msg.Flags & 2 and msg.Flags & 4
                    assert all(math.isfinite(x) for x in (msg.Bearing, msg.Pitch, msg.Dist))
                else:
                    assert all(math.isnan(x) for x in (msg.Bearing, msg.Pitch, msg.Dist))
                if msg.Age == 4294967295 or msg.Age >= 1000:
                    assert not (msg.Flags & 1 or msg.Flags & 8)
    finally:
        source.close()

    assert frames and status_count, "Missing radar snapshots or AGST status"
    assert tracks.keys() == qualities.keys() == derived.keys()
    assert not (tracks.keys() - frames.keys())
    count = 0
    for time_us, frame in frames.items():
        raw_rows = tracks.get(time_us, [])
        quality_rows = qualities.get(time_us, [])
        derived_rows = derived.get(time_us, [])
        assert len(raw_rows) == len(quality_rows) == len(derived_rows) == frame.N
        for raw, quality, result in zip(raw_rows, quality_rows, derived_rows):
            assert raw.ID == quality.ID == result.ID
            horizontal = math.hypot(raw.X, raw.Y) * 0.01
            slant = math.hypot(horizontal, raw.Z * 0.01)
            speed = math.sqrt(raw.VX ** 2 + raw.VY ** 2 + raw.VZ ** 2) * 0.01
            lag = (frame.UploadMS - raw.UpdateMS) * 0.001
            if raw.UpdateMS <= 0 or frame.UploadMS < raw.UpdateMS:
                lag = -1.0
            for actual, expected in ((result.Horiz, horizontal), (result.Slant, slant),
                                     (result.Speed, speed), (result.Lag, lag)):
                assert math.isclose(actual, expected, rel_tol=1e-6, abs_tol=1e-5)
            count += 1
    print("Validated %u snapshots, %u observations and %u status rows" %
          (len(frames), count, status_count))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", help="DataFlash BIN containing AGTG and AGST")
    validate(parser.parse_args().log)

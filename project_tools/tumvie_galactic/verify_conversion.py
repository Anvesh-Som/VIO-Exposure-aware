#!/usr/bin/env python3
"""Check a converted bag against exposure.csv using Galactic message deserialization."""
import argparse
import csv
import json
import sqlite3
from pathlib import Path


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("output", type=Path)
    args = p.parse_args()
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Image, Imu
    output = args.output
    manifest = json.loads((output / "conversion.json").read_text())
    if not manifest["complete"]:
        raise ValueError("Conversion is incomplete or was run with --prepare-only")
    with (output / "exposure.csv").open() as stream:
        entries = list(csv.DictReader(stream))
    exposures = {int(row["timestamp_ns"]): int(row["exposure_ns"]) for row in entries}
    if len(exposures) != len(entries):
        raise ValueError("duplicate exposure keys")
    counts = {"/cam0/image_raw": 0, "/imu0": 0}
    image_times, imu_times = [], []
    previous = -1
    for db in sorted((output / "bag").glob("*.db3")):
        with sqlite3.connect(str(db)) as con:
            for name, timestamp, data in con.execute(
                    "SELECT t.name,m.timestamp,m.data FROM messages m JOIN topics t ON t.id=m.topic_id "
                    "ORDER BY m.timestamp,m.id"):
                if name not in counts:
                    raise ValueError("unexpected topic " + name)
                msg = deserialize_message(data, Image if name == "/cam0/image_raw" else Imu)
                stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
                if stamp != timestamp or stamp < previous:
                    raise ValueError("bag time/header time mismatch or unordered records")
                previous = stamp
                counts[name] += 1
                if name == "/cam0/image_raw":
                    if stamp not in exposures or msg.encoding != "mono8" or len(msg.data) != msg.height * msg.step:
                        raise ValueError("invalid image or missing exposure")
                    image_times.append(stamp)
                else:
                    imu_times.append(stamp)
    if len(set(image_times)) != len(image_times) or set(image_times) != set(exposures):
        raise ValueError("image timestamps and exposure CSV are not one-to-one")
    if counts["/cam0/image_raw"] != manifest["images"] or counts["/imu0"] != manifest["imu"]:
        raise ValueError("message counts do not match conversion manifest")
    if any(b <= a for a, b in zip(imu_times, imu_times[1:])):
        raise ValueError("IMU messages are not strictly increasing")
    offset = round(manifest["camera_imu_offset_seconds"] * 10**9)
    for t in image_times:
        e = exposures[t]
        if 2 * (t + offset - imu_times[0]) < e or 2 * (imu_times[-1] - t - offset) < e:
            raise ValueError("an exposure is not bracketed by IMU")
    print("PASS: {} left images, {} IMU messages, {} matching exposures".format(
          len(image_times), len(imu_times), len(exposures)))


if __name__ == "__main__":
    main()

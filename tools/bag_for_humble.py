#!/usr/bin/env python3
"""A copy of a run's bag that ROS 2 Humble can play: for the x86 Docker image (Humble) and runs recorded on the
Jetson (Jazzy). Humble's rosbag2 can't parse a Jazzy bag's metadata.yaml (version 9) and its player can't parse the
QoS profiles Jazzy records (enum names such as `reliability: reliable` where Humble expects numbers). This writes
<out> with the same messages: the sqlite3 files copied, their topics' QoS profiles in Humble's form, and a version 5
metadata.yaml. The bag it reads is left as it is. Python's sqlite3 and PyYAML only: no ROS needed.

  tools/bag_for_humble.py --bag ~/holybro_vio/data/<run>/bag --out ~/holybro_vio/data/<run>_humble/bag [--dry-run]

Then replay <run>_humble in the Docker image (README "Docker"). Only sqlite3 bags (record.storage sqlite3); a bag that
is already version 5 or older is refused (Humble plays it as it is)."""
import argparse
import os
import shutil
import sqlite3
import sys

import yaml

# Jazzy's QoS policy names -> Humble's rmw enum values (rmw/types.h, Humble)
POLICIES = {
    "history": {"system_default": 0, "keep_last": 1, "keep_all": 2, "unknown": 3},
    "reliability": {"system_default": 0, "reliable": 1, "best_effort": 2, "unknown": 3},
    "durability": {"system_default": 0, "transient_local": 1, "volatile": 2, "unknown": 3},
    "liveliness": {"system_default": 0, "automatic": 1, "manual_by_node": 2, "manual_by_topic": 3, "unknown": 4},
}
DURATIONS = ("deadline", "lifespan", "liveliness_lease_duration")


def fail(msg, *args):
    print("bag_for_humble: " + (msg % args if args else msg), file=sys.stderr)
    sys.exit(1)


def humble_qos(profiles, where):
    """Jazzy's offered_qos_profiles (a YAML list, or a string holding one) as Humble's string"""
    if isinstance(profiles, str):
        profiles = yaml.safe_load(profiles) if profiles.strip() else []
    out = []
    for p in profiles or []:
        q = {}
        for key in ("history", "depth", "reliability", "durability", "deadline", "lifespan", "liveliness",
                    "liveliness_lease_duration", "avoid_ros_namespace_conventions"):
            if key not in p:
                fail("%s: QoS profile without %s: %s", where, key, p)
            value = p[key]
            if key in POLICIES:
                if isinstance(value, int):          # already Humble's form
                    pass
                elif value not in POLICIES[key]:
                    fail("%s: %s %s has no Humble equivalent", where, key, value)
                else:
                    value = POLICIES[key][value]
            elif key in DURATIONS:
                value = {"sec": int(value["sec"]), "nsec": int(value["nsec"])}
            q[key] = value
        out.append(q)
    return yaml.safe_dump(out, default_flow_style=False, sort_keys=False).rstrip("\n") if out else ""


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bag", required=True, help="the Jazzy bag folder (metadata.yaml + .db3 files)")
    ap.add_argument("--out", required=True, help="the new bag folder (must not exist)")
    ap.add_argument("--dry-run", action="store_true", help="say what would be written, write nothing")
    a = ap.parse_args()
    bag, out = os.path.expanduser(a.bag), os.path.expanduser(a.out)

    meta_path = os.path.join(bag, "metadata.yaml")
    if not os.path.isfile(meta_path):
        fail("--bag %s: no metadata.yaml (a bag that wasn't closed: ros2 bag reindex it on Jazzy first)", bag)
    if os.path.exists(out):
        fail("--out %s exists already", out)
    with open(meta_path) as f:
        info = yaml.safe_load(f)["rosbag2_bagfile_information"]
    if info["storage_identifier"] != "sqlite3":
        fail("%s: storage %s; only sqlite3 bags", bag, info["storage_identifier"])
    if info["version"] <= 5:
        fail("%s: metadata version %d: Humble plays it as it is", bag, info["version"])
    if info.get("compression_format"):
        fail("%s: compressed (%s): not handled", bag, info["compression_format"])
    files = info["relative_file_paths"]

    topics = []
    for t in info["topics_with_message_count"]:
        m = t["topic_metadata"]
        topics.append({"topic_metadata": {
            "name": m["name"], "type": m["type"], "serialization_format": m["serialization_format"],
            "offered_qos_profiles": humble_qos(m.get("offered_qos_profiles", []), "metadata.yaml " + m["name"])},
            "message_count": t["message_count"]})
    meta = {"rosbag2_bagfile_information": {
        "version": 5,
        "storage_identifier": "sqlite3",
        "duration": {"nanoseconds": info["duration"]["nanoseconds"]},
        "starting_time": {"nanoseconds_since_epoch": info["starting_time"]["nanoseconds_since_epoch"]},
        "message_count": info["message_count"],
        "topics_with_message_count": topics,
        "compression_format": "",
        "compression_mode": "",
        "relative_file_paths": files,
        "files": [{"path": f["path"],
                   "starting_time": {"nanoseconds_since_epoch": f["starting_time"]["nanoseconds_since_epoch"]},
                   "duration": {"nanoseconds": f["duration"]["nanoseconds"]},
                   "message_count": f["message_count"]} for f in info["files"]]}}

    size = sum(os.path.getsize(os.path.join(bag, f)) for f in files)
    print("bag_for_humble: %s (metadata version %d, %d topics, %d messages, %.1f MB) -> %s" % (
        bag, info["version"], len(topics), info["message_count"], size / 1e6, out))
    if a.dry_run:
        for t in topics:
            print("  %s: %s" % (t["topic_metadata"]["name"], t["topic_metadata"]["type"]))
        print("bag_for_humble: dry run, nothing written")
        return

    os.makedirs(out)
    for f in files:
        shutil.copyfile(os.path.join(bag, f), os.path.join(out, f))
        db = sqlite3.connect(os.path.join(out, f))
        rows = db.execute("SELECT id, name, offered_qos_profiles FROM topics").fetchall()
        for topic_id, name, qos in rows:
            db.execute("UPDATE topics SET offered_qos_profiles = ? WHERE id = ?",
                       (humble_qos(qos, "%s %s" % (f, name)), topic_id))
        db.commit()
        db.close()
    with open(os.path.join(out, "metadata.yaml"), "w") as f:
        yaml.safe_dump(meta, f, default_flow_style=False, sort_keys=False)
    print("bag_for_humble: written %s (version 5, Humble's QoS form)" % out)


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Extract a timestamp-ordered, replayable sensor bag from a split raw bag.

This is deliberately read-only with respect to the source bag.  It skips the
known malformed tail shard and writes only sensor/state inputs required by the
LIO pipeline; no navigation or vehicle command topic is copied.
"""

import argparse
import glob
import heapq
import os
import sqlite3

import rosbag2_py


TOPICS = {
    "/imu",
    "/rslidar_Pointcloud2",
    "/vehicle_status",
    "/tf_static",
}


def shard_number(path):
    return int(path.rsplit("_", 1)[1].split(".", 1)[0])


def open_shards(source):
    opened = []
    topic_types = {}
    for path in sorted(glob.glob(os.path.join(source, "*.db3")), key=shard_number):
        if os.path.getsize(path) == 0:
            continue
        try:
            connection = sqlite3.connect(
                "file:" + os.path.abspath(path) + "?mode=ro", uri=True)
            connection.execute("SELECT count(*) FROM messages").fetchone()
        except sqlite3.DatabaseError as error:
            print(f"skip_unreadable_shard path={path} error={error}", flush=True)
            try:
                connection.close()
            except Exception:
                pass
            continue
        topic_ids = {}
        for topic_id, name, type_name in connection.execute(
                "SELECT id,name,type FROM topics"):
            if name in TOPICS:
                topic_ids[topic_id] = name
                topic_types[name] = type_name
        opened.append((path, connection, topic_ids))
    return opened, topic_types


def find_latest_static(opened, start_ns):
    latest = None
    for _, connection, topic_ids in opened:
        static_ids = [topic_id for topic_id, name in topic_ids.items()
                      if name == "/tf_static"]
        for topic_id in static_ids:
            row = connection.execute(
                "SELECT timestamp,data FROM messages "
                "WHERE topic_id=? AND timestamp<? "
                "ORDER BY timestamp DESC LIMIT 1",
                (topic_id, start_ns),
            ).fetchone()
            if row is not None and (latest is None or row[0] > latest[0]):
                latest = row
    return latest


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("source")
    parser.add_argument("destination")
    parser.add_argument("--start", type=float, required=True,
                        help="epoch seconds, based on recorder timestamps")
    parser.add_argument("--end", type=float, required=True,
                        help="epoch seconds, based on recorder timestamps")
    args = parser.parse_args()
    start_ns = int(args.start * 1e9)
    end_ns = int(args.end * 1e9)
    if end_ns <= start_ns:
        raise SystemExit("end must be after start")
    if os.path.exists(args.destination):
        raise SystemExit(f"refusing to overwrite {args.destination}")

    opened, topic_types = open_shards(args.source)
    missing = TOPICS - set(topic_types)
    if missing:
        raise SystemExit(f"missing input topics: {sorted(missing)}")

    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(uri=args.destination, storage_id="sqlite3"),
        rosbag2_py.ConverterOptions("cdr", "cdr"),
    )
    for name in sorted(TOPICS):
        writer.create_topic(rosbag2_py.TopicMetadata(
            name=name,
            type=topic_types[name],
            serialization_format="cdr",
            offered_qos_profiles="",
        ))

    counts = {name: 0 for name in TOPICS}
    latest_static = find_latest_static(opened, start_ns)
    if latest_static is not None:
        writer.write("/tf_static", latest_static[1], start_ns)
        counts["/tf_static"] += 1

    heap = []
    cursors = []
    for shard_index, (_, connection, topic_ids) in enumerate(opened):
        wanted_ids = [topic_id for topic_id, name in topic_ids.items()
                      if name != "/tf_static"]
        if not wanted_ids:
            continue
        placeholders = ",".join("?" for _ in wanted_ids)
        cursor = connection.execute(
            "SELECT timestamp,topic_id,data FROM messages "
            f"WHERE timestamp>=? AND timestamp<=? AND topic_id IN ({placeholders}) "
            "ORDER BY timestamp",
            (start_ns, end_ns, *wanted_ids),
        )
        cursors.append((cursor, topic_ids))
        row = cursor.fetchone()
        if row is not None:
            heapq.heappush(heap, (row[0], len(cursors) - 1, row))

    while heap:
        timestamp, cursor_index, row = heapq.heappop(heap)
        cursor, topic_ids = cursors[cursor_index]
        _, topic_id, data = row
        name = topic_ids[topic_id]
        writer.write(name, data, timestamp)
        counts[name] += 1
        next_row = cursor.fetchone()
        if next_row is not None:
            heapq.heappush(
                heap, (next_row[0], cursor_index, next_row))

    del writer
    for _, connection, _ in opened:
        connection.close()
    print({
        "source": args.source,
        "destination": args.destination,
        "start": args.start,
        "end": args.end,
        "counts": counts,
    }, flush=True)


if __name__ == "__main__":
    main()

"""
Filter topics in a ROS1 bag — keep or drop by name or pattern.

Usage:
    # keep only specific topics
    python filter_bag.py input.bag output.bag --keep /cam0 /imu

    # drop specific topics
    python filter_bag.py input.bag output.bag --drop /livox/lidar /livox/imu

    # drop by prefix
    python filter_bag.py input.bag output.bag --drop-prefix /dji_osdk_ros /livox

    # list topics without writing
    python filter_bag.py input.bag --list

Flags can be combined: --drop and --drop-prefix work together.
--keep takes priority over --drop / --drop-prefix.
"""

import argparse
import sys
from rosbags.rosbag1 import Reader, Writer


def select_topics(
    connections,
    keep: list[str] | None,
    drop: list[str] | None,
    drop_prefix: list[str] | None,
) -> set[str]:
    all_topics = {c.topic for c in connections}

    if keep:
        missing = set(keep) - all_topics
        if missing:
            print(f"[warn] topics not found in bag: {sorted(missing)}")
        return set(keep) & all_topics

    excluded = set(drop or [])
    for topic in all_topics:
        for prefix in drop_prefix or []:
            if topic.startswith(prefix):
                excluded.add(topic)
                break

    return all_topics - excluded


def filter_bag(
    src: str,
    dst: str,
    keep: list[str] | None,
    drop: list[str] | None,
    drop_prefix: list[str] | None,
) -> None:
    with Reader(src) as reader:
        connections = list(reader.connections)
        selected = select_topics(connections, keep, drop, drop_prefix)
        dropped = {c.topic for c in connections} - selected

        print(f"Input:  {src}")
        print(f"Output: {dst}")
        print(f"Keeping ({len(selected)}): {sorted(selected)}")
        print(f"Dropping ({len(dropped)}): {sorted(dropped)}")

        active_conns = [c for c in connections if c.topic in selected]
        total = sum(c.msgcount for c in active_conns)

        with Writer(dst) as writer:
            conn_map: dict[int, object] = {}
            for conn in active_conns:
                out_conn = writer.add_connection(
                    conn.topic,
                    conn.msgtype,
                    msgdef=conn.msgdef.data,
                    md5sum=conn.digest,
                )
                conn_map[conn.id] = out_conn

            done = 0
            for conn, timestamp, rawdata in reader.messages(connections=active_conns):
                writer.write(conn_map[conn.id], timestamp, rawdata)
                done += 1
                if done % 1000 == 0:
                    print(f"  {done}/{total} ({100*done//total}%)", end="\r")

        print(f"\nDone — {done} messages written.")


def list_topics(src: str) -> None:
    with Reader(src) as reader:
        conns = sorted(reader.connections, key=lambda c: -c.msgcount)
        print(f"\n{src}")
        for c in conns:
            print(f"  {c.msgcount:7d} msgs  {c.topic}  [{c.msgtype}]")


def main() -> None:
    parser = argparse.ArgumentParser(description="Filter topics in a ROS1 bag.")
    parser.add_argument("src", help="Input .bag file")
    parser.add_argument("dst", nargs="?", help="Output .bag file (omit with --list)")
    parser.add_argument("--list", action="store_true", help="List topics and exit")
    parser.add_argument("--keep", nargs="+", metavar="TOPIC",
                        help="Keep only these topics (mutually exclusive with --drop)")
    parser.add_argument("--drop", nargs="+", metavar="TOPIC",
                        help="Drop these exact topics")
    parser.add_argument("--drop-prefix", nargs="+", metavar="PREFIX",
                        help="Drop all topics starting with these prefixes")
    args = parser.parse_args()

    if args.list:
        list_topics(args.src)
        return

    if not args.dst:
        sys.exit("Output path required unless --list is used.")
    if args.keep and (args.drop or args.drop_prefix):
        sys.exit("--keep cannot be combined with --drop / --drop-prefix.")
    if not args.keep and not args.drop and not args.drop_prefix:
        sys.exit("Specify --keep, --drop, or --drop-prefix.")

    filter_bag(args.src, args.dst, args.keep, args.drop, args.drop_prefix)


if __name__ == "__main__":
    main()

"""
strip_bags.py — Keep only image + IMU topics in all ROS1 bags.

Rewrites each bag in-place (writes .tmp, replaces original).
Run from py_utils/:
    python strip_bags.py
"""

import sys
from pathlib import Path
from rosbags.rosbag1 import Reader, Writer

BAGS_DIR = Path("../datasets/ros1")

GROUPS = [
    # UZH-FPV DAVIS bags
    {
        "bags": [
            "of_1_davis.bag", "of_3_davis.bag", "of_5_davis.bag", "o45_1_davis.bag",
            "if_3_davis.bag", "if_6_davis.bag", "if_9_davis.bag", "if_10_davis.bag",
        ],
        "keep": ["/dvs/image_raw", "/dvs/imu"],
    },
    # EEE / SBS stereo bags
    {
        "bags": ["eee_02.bag", "eee_03.bag", "sbs_02.bag", "sbs_03.bag"],
        "keep": ["/left/image_raw", "/right/image_raw", "/imu/imu"],
    },
    # EuRoC + TUM-VI
    {
        "bags": [
            "MH_01_easy.bag", "MH_02_easy.bag", "MH_03_medium.bag",
            "MH_04_difficult.bag", "MH_05_difficult.bag",
            "V1_01_easy.bag", "V1_02_medium.bag", "V1_03_difficult.bag",
            "V2_01_easy.bag", "V2_02_medium.bag", "V2_03_difficult.bag",
            "dataset-room1_512_16.bag", "dataset-room2_512_16.bag",
            "dataset-room3_512_16.bag", "dataset-room4_512_16.bag",
            "dataset-room5_512_16.bag", "dataset-room6_512_16.bag",
        ],
        "keep": ["/cam0/image_raw", "/cam1/image_raw", "/imu0"],
    },
]


def filter_bag(src: Path, keep: list[str]) -> None:
    tmp = src.with_suffix(".tmp.bag")
    with Reader(str(src)) as reader:
        all_topics = {c.topic for c in reader.connections}
        missing = set(keep) - all_topics
        if missing:
            print(f"  [warn] topics not in bag: {sorted(missing)}")
        selected = set(keep) & all_topics
        dropped = all_topics - selected
        active = [c for c in reader.connections if c.topic in selected]
        total = sum(c.msgcount for c in active)
        before_mb = src.stat().st_size / 1e6

        print(f"  keeping: {sorted(selected)}")
        print(f"  dropping: {sorted(dropped)}")

        with Writer(str(tmp)) as writer:
            conn_map = {}
            for conn in active:
                out = writer.add_connection(
                    conn.topic, conn.msgtype,
                    msgdef=conn.msgdef.data, md5sum=conn.digest,
                )
                conn_map[conn.id] = out
            done = 0
            for conn, ts, raw in reader.messages(connections=active):
                writer.write(conn_map[conn.id], ts, raw)
                done += 1
                if done % 5000 == 0:
                    print(f"  {done}/{total} ({100*done//total}%)", end="\r", flush=True)

    after_mb = tmp.stat().st_size / 1e6
    print(f"  {done} msgs  {before_mb:.0f} MB -> {after_mb:.0f} MB  ({-100*(1-after_mb/before_mb):.0f}% smaller)")
    src.unlink()
    tmp.rename(src)
    print(f"  replaced: {src.name}")


def main():
    ok = fail = 0
    for group in GROUPS:
        for bag_name in group["bags"]:
            src = BAGS_DIR / bag_name
            if not src.exists():
                print(f"[skip] {bag_name} — not found")
                continue
            print(f"\n=== {bag_name} ===")
            try:
                filter_bag(src, group["keep"])
                ok += 1
            except Exception as e:
                print(f"  [error] {e}")
                tmp = src.with_suffix(".tmp.bag")
                if tmp.exists():
                    tmp.unlink()
                fail += 1

    print(f"\nDone — {ok} ok, {fail} failed.")


if __name__ == "__main__":
    main()

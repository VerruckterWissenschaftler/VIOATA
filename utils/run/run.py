"""
run.py — VIO run dispatcher.

Usage:
    python run/run.py --algo svo      --yaml datasets_pi/pi5/of_1.yaml
    python run/run.py --algo vinsmono --yaml datasets_pi/pi5/eee_02.yaml --host pi4
    python run/run.py --algo openvins --yaml datasets_pi/pi5/of_1.yaml   --host pi4
    python run/run.py --algo svo      --local --yaml datasets_pi/pc/eee_02.yaml

All flags after --algo are forwarded unchanged to the selected algorithm script.
"""

import sys
import argparse


def main():
    p = argparse.ArgumentParser(
        description="VIO run dispatcher",
        add_help=False,
    )
    p.add_argument("--algo", choices=["svo", "vinsmono", "openvins"], required=True,
                   help="which VIO algorithm to run")
    args, remaining = p.parse_known_args()

    # Rewrite sys.argv so the algorithm's own argparse sees only the remaining args
    sys.argv = [sys.argv[0]] + remaining

    if args.algo == "svo":
        from run_svo import main as _main
    elif args.algo == "vinsmono":
        from run_vinsmono import main as _main
    else:
        from run_openvins import main as _main

    _main()


if __name__ == "__main__":
    main()

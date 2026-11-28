#!/usr/bin/env python3
"""Generate the exact printed board used by the landing camera detector."""
import argparse
from pathlib import Path

from gazebo_landing import write_board


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path,
                        default=Path(__file__).resolve().parents[1] / 'simulation/gazebo/aruco-landing-80cm.svg')
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    write_board(args.output)
    print(args.output)


if __name__ == '__main__':
    main()

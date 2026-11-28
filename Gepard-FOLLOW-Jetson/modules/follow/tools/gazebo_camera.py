#!/usr/bin/env python3
"""Optional GUI camera helper, isolated from target publication and flight control."""
import argparse
import json
from pathlib import Path
import shutil
import sys
import time

sys.path.append('/usr/lib/python3/dist-packages')
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.cameratrack_pb2 import CameraTrack
from gz.msgs10.stringmsg_pb2 import StringMsg
from gz.transport13 import Node


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--target', default='follow_car', choices=('follow_car', 'iris'))
    args = parser.parse_args()
    args.output = args.output.resolve()
    args.output.mkdir(parents=True, exist_ok=True)
    result = {}
    try:
        node = Node()
        publisher = node.advertise('/gui/track', CameraTrack)
        msg = CameraTrack()
        msg.track_mode = CameraTrack.FOLLOW
        msg.follow_target.name = args.target
        msg.follow_offset.x, msg.follow_offset.y, msg.follow_offset.z = (
            (-10, -10, 7) if args.target == 'iris' else (-15, -15, 14))
        msg.follow_pgain = msg.track_pgain = 0.25
        # Allow discovery, then repeat a few times; do not continually override
        # a user's subsequent camera adjustment.
        time.sleep(0.5)
        for _ in range(3):
            publisher.publish(msg)
            time.sleep(0.2)
        result['follow_camera_requested'] = True
        time.sleep(2)
        before = set(args.output.glob('*.png'))
        ok, reply = node.request('/gui/screenshot', StringMsg(data=str(args.output)),
                                 StringMsg, Boolean, 2000)
        result['screenshot_ack'] = bool(ok and reply.data)
        deadline = time.monotonic() + 4
        while time.monotonic() < deadline:
            images = set(args.output.glob('*.png')) - before
            if images:
                source = max(images, key=lambda p: p.stat().st_mtime)
                # Gazebo uses colon characters in filenames, incompatible with
                # Windows applications; preserve an accessible copy for WSL users.
                shutil.copyfile(source, args.output / 'live-view.png')
                result['screenshot'] = 'live-view.png'
                break
            time.sleep(0.1)
    except Exception as exc:
        result['error'] = str(exc)
    (args.output / 'camera-result.json').write_text(json.dumps(result, indent=2))
    print(json.dumps(result), flush=True)
    return 0 if result.get('screenshot') else 1


if __name__ == '__main__':
    raise SystemExit(main())

#!/usr/bin/env python3
"""Run the unchanged centered-landing trial with a physically damaged print.

This simulation-only adapter replaces the harness's world factory for one run.
The existing detector, controller, flight configuration and evaluator are used
unchanged. Damage is attached to the deck in Gazebo before any images are made;
it is never an overlay following the detected marker or an input to control.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, add_help=False)
    parser.add_argument('--damage', choices=('clean', 'worn', 'cut', 'severe'), default='worn')
    parser.add_argument('--damage-seed', type=int, default=17)
    parser.add_argument('--help', action='store_true')
    args, forwarded = parser.parse_known_args(argv)
    if args.help:
        parser.print_help()
        print('\nAdditional options from run_centered_landing.py:')
        import run_centered_landing as harness
        return harness.main(['--help'])
    if not 0 <= args.damage_seed <= 2**32-1:
        parser.error('damage-seed must be a uint32 integer')
    import cv2
    import landing_board_damage as damage
    import run_centered_landing as harness

    original_factory = harness.make_world
    runtime = None
    experiment = None
    extra_sources = {str(path.relative_to(ROOT)): digest(path) for path in
                     (Path(__file__).resolve(), Path(damage.__file__).resolve())}

    def world_factory(source, destination, **kwargs):
        nonlocal runtime, experiment
        world = original_factory(source, destination, **kwargs)
        runtime = Path(destination).parent
        if not kwargs.get('board_visible', True):
            raise ValueError('Damaged-print trials need a visible board; do not use --scenario absent')
        experiment = damage.apply_world_damage(world, args.damage, args.damage_seed)
        experiment.update(profile=args.damage, seed=args.damage_seed,
            method='Static deck-attached visual geometry; real Gazebo RGB before the unchanged detector',
            source_sha256=extra_sources, detector_and_controller_modified=False)
        preview = runtime/'landing-damage-board.png'
        if not cv2.imwrite(str(preview), damage.render_board(args.damage, args.damage_seed)):
            raise RuntimeError('Cannot write damaged-board reference image')
        experiment['reference_image_sha256'] = digest(preview)
        (runtime/'board-damage.json').write_text(json.dumps(experiment, indent=2), encoding='utf-8')
        return world

    # The base harness deliberately stays byte-identical to the clean trials.
    # It is imported only in this dedicated process, so no other run is changed.
    harness.make_world = world_factory
    try:
        result = harness.main(forwarded)
    finally:
        harness.make_world = original_factory
        if runtime is not None and experiment is not None:
            experiment['world_sha256'] = digest(runtime/'landing.sdf')
            changed = [name for name, expected in extra_sources.items()
                       if digest(ROOT/name) != expected]
            if changed:
                experiment['error'] = 'Damage sources changed during the trial: '+', '.join(changed)
            (runtime/'board-damage.json').write_text(json.dumps(experiment, indent=2), encoding='utf-8')
            for name in ('session.json', 'result.json'):
                path = runtime/name
                if not path.is_file():
                    continue
                report = json.loads(path.read_text(encoding='utf-8'))
                report['board_damage'] = experiment
                report.setdefault('source_sha256', {}).update(extra_sources)
                if changed:
                    report['passed'] = False
                    report['error'] = experiment['error']
                path.write_text(json.dumps(report, indent=2), encoding='utf-8')
    if runtime is not None and (runtime/'result.json').is_file():
        report = json.loads((runtime/'result.json').read_text(encoding='utf-8'))
        print(json.dumps({'damaged_trial': str(runtime), 'profile': args.damage,
                          'passed': report.get('passed'), 'error': report.get('error')}, indent=2), flush=True)
        return 0 if report.get('passed') is True else 1
    return result


if __name__ == '__main__':
    raise SystemExit(main())

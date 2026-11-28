#!/usr/bin/env python3
"""Paired image-only benchmark of the unchanged landing detector on worn boards.

Ground truth creates pixels and scores observations; it never enters detect().
The output is not a closed-loop flight or a calibrated camera qualification.
"""
from __future__ import annotations

import argparse
from collections import Counter
import csv
from datetime import datetime, timezone
import hashlib
import html
import json
import math
from pathlib import Path
import sys
import tomllib

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from gepard_landing.vision import MarkerSpec, RelativeLandingVision
from gepard_vision.geolocation import CameraCalibration
from gepard_vision.image_effects import ImageEffects
from landing_board_damage import render_board

PROFILES = ("clean", "worn", "cut", "severe")
HEIGHTS = (30., 20., 10., 5., 2., 1.)
LABELS = {"clean": "Czysta", "worn": "Brud i rysy", "cut": "Przecięta", "severe": "Silnie uszkodzona"}


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def rotation(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                     [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
                     [-sp, cp*sr, cp*cr]])


def project_board(camera, height, forward, right, roll, pitch, heading, size=.8):
    """Independent flat-board geometry; height is camera-to-plane vertical m.

    Printed right/top/normal = level-frame right/forward/up. The camera mount
    follows the tilted body. The vector origin is the optical center, not CG.
    """
    theta = camera.pitch_down_rad
    optical_from_body = np.array([[0., 1., 0.], [-math.sin(theta), 0., math.cos(theta)],
                                  [math.cos(theta), 0., math.sin(theta)]])
    body_from_level = rotation(roll, pitch, 0).T
    printed_in_level = rotation(0, 0, heading) @ np.array([[0., 1., 0.], [1., 0., 0.], [0., 0., -1.]])
    board_to_optical = optical_from_body @ body_from_level @ printed_in_level
    center_body = body_from_level @ np.array([forward, right, height])
    center_optical = optical_from_body @ center_body
    h = size/2
    points = np.array([[-h, h, 0.], [h, h, 0.], [h, -h, 0.], [-h, -h, 0.]])
    xyz = (board_to_optical @ points.T).T + center_optical
    fx, fy, cx, cy = camera.intrinsics
    projected = np.column_stack((fx*xyz[:, 0]/xyz[:, 2]+cx, fy*xyz[:, 1]/xyz[:, 2]+cy))
    return projected, center_body, center_optical


def raster_frame(board_bgr, camera, projected, supersample=3):
    """Area-sample the projected texture in a local ROI, then add sensor effects.

    Source coordinates describe pixel *edges*, avoiding a one-pixel enlargement
    of the code. Supersampling captures subpixel cuts at distant resolutions.
    """
    rgb = np.full((camera.height, camera.width, 3), (105, 115, 100), np.uint8)
    low = np.maximum(np.floor(projected.min(axis=0)).astype(int)-2, 0)
    high = np.minimum(np.ceil(projected.max(axis=0)).astype(int)+3, (camera.width, camera.height))
    width, height = high-low
    if width <= 0 or height <= 0:
        return rgb
    pixels = board_bgr.shape[0]
    source = np.array([[-.5, -.5], [pixels-.5, -.5], [pixels-.5, pixels-.5], [-.5, pixels-.5]], np.float32)
    # OpenCV centers pixel 0 at coordinate 0, including in the oversampled ROI.
    destination = ((projected-low+.5)*supersample-.5).astype(np.float32)
    transform = cv2.getPerspectiveTransform(source, destination)
    texture = cv2.cvtColor(board_bgr, cv2.COLOR_BGR2RGB)
    warped = cv2.warpPerspective(texture, transform, (int(width*supersample), int(height*supersample)),
                                flags=cv2.INTER_LINEAR, borderValue=(105, 115, 100))
    rgb[low[1]:high[1], low[0]:high[0]] = cv2.resize(warped, (int(width), int(height)), interpolation=cv2.INTER_AREA)
    return rgb


class DecodeRecorder:
    """Observe IDs from every real decoder call, including fallback crops.

    It forwards all arguments and returns the untouched result. No decoded
    corners or IDs are supplied to RelativeLandingVision by the benchmark.
    """
    def __init__(self, detector):
        self.detector = detector
        self.ids = []
        self.calls = 0

    def detectMarkers(self, *args, **kwargs):
        result = self.detector.detectMarkers(*args, **kwargs)
        self.calls += 1
        if result[1] is not None:
            self.ids.extend(int(v) for v in result[1].ravel())
        return result


def optional_percentile(values, percentile):
    return float(np.percentile(values, percentile)) if values else None


def summarize(rows):
    groups = []
    for profile in PROFILES:
        for height in HEIGHTS:
            selected = [r for r in rows if r['profile'] == profile and r['camera_height_m'] == height]
            observed = [r for r in selected if r['detected']]
            xy = [r['xy_error_m'] for r in observed]
            depth = [abs(r['depth_error_m']) for r in observed]
            groups.append(dict(profile=profile, camera_height_m=height, samples=len(selected), detected=len(observed),
                detection_rate=len(observed)/len(selected), rejected=len(selected)-len(observed),
                reasons=dict(Counter(r['reason'] for r in selected)),
                raw_wrong_id_frames=sum(bool(r['raw_wrong_ids']) for r in selected),
                accepted_wrong_id_frames=sum(r['detected'] and r['marker_id'] != 0 for r in selected),
                expected_clipped_frames=sum(r['expected_code_clipped'] for r in selected),
                xy_error_median_m=optional_percentile(xy, 50), xy_error_p95_m=optional_percentile(xy, 95),
                absolute_depth_error_median_m=optional_percentile(depth, 50), absolute_depth_error_p95_m=optional_percentile(depth, 95),
                projected_code_min_edge_median_px=optional_percentile([r['projected_code_min_edge_px'] for r in selected], 50)))
    return groups


def make_chart(groups, output):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1, 3, figsize=(16, 6.4), constrained_layout=True)
    settings = [('detection_rate', 'Wykrycia / wszystkie klatki', 100., 'YlGn', 0, 100),
                ('xy_error_median_m', 'Mediana błędu XY [cm] — tylko wykryte', 100., 'YlOrRd', 0, None),
                ('absolute_depth_error_median_m', 'Mediana |błędu głębokości| [cm] — tylko wykryte', 100., 'YlOrRd', 0, None)]
    for axis, (key, title, scale, cmap, vmin, vmax) in zip(axes, settings):
        matrix = np.array([[next(g for g in groups if g['profile'] == p and g['camera_height_m'] == h)[key]
                            for p in PROFILES] for h in HEIGHTS], dtype=float)*scale
        color = plt.get_cmap(cmap).copy()
        color.set_bad('#d4d7dc')
        img = axis.imshow(matrix, cmap=color, vmin=vmin, vmax=vmax, aspect='auto')
        for iy, height in enumerate(HEIGHTS):
            for ix, profile in enumerate(PROFILES):
                group = next(g for g in groups if g['profile'] == profile and g['camera_height_m'] == height)
                value = matrix[iy, ix]
                label = f"{group['detected']}/{group['samples']}" if key == 'detection_rate' else (f'{value:.2f}' if np.isfinite(value) else 'brak')
                axis.text(ix, iy, label, ha='center', va='center', fontsize=12,
                          color='white' if np.isfinite(value) and value > img.norm.vmax*.63 else '#17242c')
        axis.set_xticks(range(4), [LABELS[p] for p in PROFILES], rotation=25, ha='right')
        axis.set_yticks(range(6), [f'{h:g} m' for h in HEIGHTS])
        axis.set_title(title, fontsize=11)
        fig.colorbar(img, ax=axis, shrink=.65)
    fig.suptitle('Uszkodzona plansza ArUco 80 × 80 cm · rzeczywisty detektor, syntetyczne zdjęcia', fontsize=15)
    fig.savefig(output/'summary.png', dpi=140)
    plt.close(fig)


def make_contactsheet(samples, output):
    from PIL import Image, ImageDraw, ImageFont
    font_path = '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'
    try:
        font = ImageFont.truetype(font_path, 18)
        small = ImageFont.truetype(font_path, 15)
    except OSError:
        font = small = ImageFont.load_default()
    sheet = Image.new('RGB', (4*480, 6*410), '#edf1f5')
    draw = ImageDraw.Draw(sheet)
    for cell in samples:
        col, row = PROFILES.index(cell['profile']), HEIGHTS.index(cell['height'])
        x, y = col*480, row*410
        frame = Image.open(output/cell['image'])
        full = frame.resize((472, 295), Image.Resampling.LANCZOS)
        sheet.paste(full, (x+4, y+36))
        draw.text((x+8, y+7), f"{LABELS[cell['profile']]} · {cell['height']:g} m", fill='#182b36', font=font)
        draw.text((x+8, y+341), cell['reason'], fill='#087043' if cell['detected'] else '#b12e25', font=font)
        draw.text((x+8, y+370), f"Kod ~{cell['edge_px']:.1f} px · próba 0 z tej samej geometrii", fill='#3d505c', font=small)
    sheet.save(output/'contactsheet.png')


def write_html(summary, output):
    sample_map = {(s['profile'], s['height']): s for s in summary['samples_shown']}
    cards = []
    for height in HEIGHTS:
        cards.append(f'<h2>Kamera {height:g} m nad planszą</h2><div class="grid">')
        for profile in PROFILES:
            sample = sample_map[profile, height]
            group = next(g for g in summary['groups'] if g['profile'] == profile and g['camera_height_m'] == height)
            xy = 'brak pomiarów' if group['xy_error_median_m'] is None else f"mediana XY: {100*group['xy_error_median_m']:.2f} cm"
            cards.append(f'<article><h3>{LABELS[profile]} — {group["detected"]}/{group["samples"]}</h3>'
                         f'<a href="{sample["image"]}"><img src="{sample["image"]}" loading="lazy"></a>'
                         f'<p>{html.escape(sample["reason"])} · pokazana próba 0<br>{xy}</p></article>')
        cards.append('</div>')
    profiles = ''.join(f'<article><h3>{LABELS[p]}</h3><a href="board-{p}.png"><img src="board-{p}.png"></a></article>' for p in PROFILES)
    method = ''.join(f'<li>{html.escape(s)}</li>' for s in summary['method'])
    counts = summary['totals']
    doc = f'''<!doctype html><html lang="pl"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>Uszkodzona plansza — test obrazów</title><style>body{{background:#edf1f5;color:#172b38;font:16px/1.55 system-ui;margin:0 auto;max-width:1500px;padding:24px}}h1{{margin-bottom:6px}}h2{{margin-top:34px}}.grid{{display:grid;grid-template-columns:repeat(4,minmax(0,1fr));gap:15px}}article{{background:white;border-radius:12px;padding:14px}}article h3{{font-size:17px}}img{{width:100%;height:auto;border-radius:7px}}a{{color:#065f94}}li{{margin:6px 0}}.note{{background:#fff5db;border-left:5px solid #d99c19;padding:16px}}@media(max-width:800px){{.grid{{grid-template-columns:repeat(2,minmax(0,1fr))}}}}</style>
<h1>Brud, rysy i przecięcia ArUco</h1><p>Test samego obrazu · {counts['frames']} klatek · {counts['detections']} poprawnych obserwacji · {counts['raw_wrong_id_frames']} klatek z błędnym ID w surowym dekoderze.</p>
<p class="note">To syntetyczne klatki podane do rzeczywistego, niezmienionego detektora lądowania. Nie są nagraniem pełnego lotu ani dowodem odporności konkretnego egzemplarza kamery. Odrzucone klatki pozostają w wyniku; błąd pozycji liczymy wyłącznie dla wykrytych.</p>
<p><a href="summary.json">Pełny wynik JSON</a> · <a href="frames.csv">Każda klatka CSV</a> · <a href="contactsheet.png">Przegląd klatek PNG</a></p>
<a href="summary.png"><img src="summary.png"></a><h2>Testowane nadruki</h2><div class="grid">{profiles}</div>
<h2>Jak wykonano test</h2><ul>{method}</ul><p>Każde zdjęcie poniżej pokazuje z góry ustaloną próbę numer 0 — także kiedy detektor nic nie odczytał. Kliknięcie otwiera oryginalną klatkę 1920 × 1200, bez nakładek.</p>{''.join(cards)}</html>'''
    (output/'index.html').write_text(doc, encoding='utf-8')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=ROOT/'evidence/damaged-landing/bench')
    parser.add_argument('--seed', type=int, default=17)
    parser.add_argument('--samples-per-height', type=int, default=8)
    args = parser.parse_args()
    if args.seed < 0 or not 1 <= args.samples_per_height <= 32:
        parser.error('seed must be nonnegative; samples-per-height must be 1..32')
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    (output/'frames').mkdir(exist_ok=True)
    config_path = ROOT/'config/centered-landing-vision.toml'
    settings = tomllib.loads(config_path.read_text())
    c, marker = settings['camera'], settings['marker']
    camera = CameraCalibration(c['width'], c['height'], c['horizontal_fov_rad'], c['pitch_down_rad'], tuple(c['offset_frd_m']))
    vision = RelativeLandingVision(camera, markers=(MarkerSpec(marker['id'], marker['code_size_m']),), dictionary=marker['dictionary'])
    recorder = DecodeRecorder(vision.detector)
    vision.detector = recorder
    effects = ImageEffects(**{**settings['image_effects'], 'seed': args.seed})
    rng = np.random.default_rng(args.seed)
    geometry = {(height, index): dict(forward=float(rng.uniform(-.06, .06)*height), right=float(rng.uniform(-.06, .06)*height),
        roll=float(rng.uniform(-math.radians(5), math.radians(5))), pitch=float(rng.uniform(-math.radians(5), math.radians(5))),
        heading=float(rng.uniform(-math.pi, math.pi))) for height in HEIGHTS for index in range(args.samples_per_height)}
    rows, samples = [], []
    for profile in PROFILES:
        board = render_board(profile, seed=args.seed, pixels=1000)
        cv2.imwrite(str(output/f'board-{profile}.png'), board)
        for height_index, height in enumerate(HEIGHTS):
            for index in range(args.samples_per_height):
                pose = geometry[height, index]
                corners, expected_body, expected_optical = project_board(camera, height, **pose, size=marker['board_size_m'])
                code_corners, _, _ = project_board(camera, height, **pose, size=marker['code_size_m'])
                frame_ns = 1_000_000_000 + (height_index*args.samples_per_height+index)*33_333_333
                rgb = effects.apply(raster_frame(board, camera, corners), frame_ns)
                recorder.ids, recorder.calls = [], 0
                # Explicit equal exposure/evaluation clocks isolate image quality;
                # live age/latency safety is exercised by the flight tests instead.
                observation = vision.detect(rgb, frame_ns, now_ns=frame_ns)
                raw_ids = sorted(set(recorder.ids))
                expected_clipped = bool(np.any(code_corners < 0) or np.any(code_corners >= (camera.width, camera.height)))
                edge = float(np.min(np.linalg.norm(code_corners-np.roll(code_corners, 1, axis=0), axis=1)))
                row = dict(profile=profile, camera_height_m=height, sample=index, seed=args.seed,
                    **pose, detected=observation is not None, reason=vision.last_reason,
                    marker_id=observation.marker_id if observation else None, raw_ids=raw_ids,
                    raw_wrong_ids=[identity for identity in raw_ids if identity != marker['id']], decoder_calls=recorder.calls,
                    projected_code_min_edge_px=edge, expected_code_clipped=expected_clipped,
                    expected_body_frd_m=expected_body.tolist(), expected_optical_depth_m=float(expected_optical[2]),
                    observed_body_frd_m=list(observation.position_body_m) if observation else None,
                    xy_error_m=float(np.linalg.norm(np.asarray(observation.position_body_m)[:2]-expected_body[:2])) if observation else None,
                    depth_error_m=float(observation.position_camera_m[2]-expected_optical[2]) if observation else None,
                    reprojection_error_px=observation.reprojection_error_px if observation else None,
                    observed_min_edge_px=observation.min_edge_px if observation else None)
                rows.append(row)
                if index == 0:
                    filename = f'frames/{profile}-{height:g}m.png'
                    cv2.imwrite(str(output/filename), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
                    samples.append(dict(profile=profile, height=height, image=filename, reason=vision.last_reason,
                                        detected=observation is not None, edge_px=edge))
            print(f'{profile:6s} {height:2g} m: {sum(r["detected"] for r in rows if r["profile"] == profile and r["camera_height_m"] == height)}/{args.samples_per_height}', flush=True)
    with (output/'frames.csv').open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        for row in rows:
            writer.writerow({key: json.dumps(value) if isinstance(value, (list, dict)) else value for key, value in row.items()})
    groups = summarize(rows)
    sources = ['tools/benchmark_landing_damage.py', 'tools/landing_board_damage.py', 'gepard_landing/vision.py',
               'gepard_vision/image_effects.py', 'gepard_vision/geolocation.py', 'config/centered-landing-vision.toml']
    summary = dict(schema_version=1, created_utc=datetime.now(timezone.utc).isoformat(), kind='image_only_synthetic_benchmark',
        seed=args.seed, samples_per_profile_per_height=args.samples_per_height, camera=settings['camera'], marker=marker,
        image_effects={**settings['image_effects'], 'seed': args.seed}, opencv_version=cv2.__version__, numpy_version=np.__version__,
        method=[f'{len(PROFILES)} stałe plansze × {len(HEIGHTS)} wysokości × {args.samples_per_height} geometrii = {len(rows)} zdjęć. Rozkłady brudu seed {args.seed}; te same pozycje, orientacje i szum dla wszystkich profili.',
                'Plansza 80 × 80 cm, jeden kod ID 0 DICT_5X5_1000 o boku 64 cm. Brak małego pomocniczego ArUco.',
                'Kamera skierowana pionowo w dół względem kadłuba: 1920 × 1200, idealny pinhole HFOV 90°. Wysokość to pionowa odległość optyki od płaskiej planszy.',
                'Przesunięcie poziome do ±6% wysokości w obu osiach, roll/pitch do ±5°, obrót planszy ±180°. Każda wysokość ma własne deterministyczne losowania.',
                'Tekstura projektowana homografią, obszar planszy rasteryzowany 3× i uśredniany do piksela sensora. Następnie istniejący ImageEffects: blur 0,35 px, szum 3 DN, zasłona kontrastu 10%.',
                'Nie zmieniono progów RelativeLandingVision. detect() dostaje wyłącznie RGB oraz zgodne znaczniki czasu; idealne rogi i pozycja służą jedynie do generacji i oceny.',
                'Zliczane są ID ze wszystkich rzeczywistych wywołań ArUco, również wygładzania i powiększonych kandydatów. Błędne ID nie jest automatycznie uznawane za zaakceptowaną obserwację.',
                'XY oznacza błąd osi przód/prawo BODY_FRD wektora od optyki; głębokość oznacza oś Z kamery. Brak pomiaru nie daje błędu zero — mediany i P95 liczone tylko dla wykrytych.',
                'Świeżość i czas wykonania nie są wynikiem tego benchmarku. To test pojedynczych obrazów, bez regulatora, dynamiki lotu, rolling shutter czy kalibracji konkretnego obiektywu.'],
        totals=dict(frames=len(rows), detections=sum(r['detected'] for r in rows),
                    rejected=sum(not r['detected'] for r in rows), raw_wrong_id_frames=sum(bool(r['raw_wrong_ids']) for r in rows),
                    accepted_wrong_id_frames=sum(r['detected'] and r['marker_id'] != marker['id'] for r in rows)),
        groups=groups, samples_shown=samples, source_sha256={name: sha256(ROOT/name) for name in sources})
    make_chart(groups, output)
    make_contactsheet(samples, output)
    write_html(summary, output)
    summary['artifact_sha256'] = {str(path.relative_to(output)): sha256(path) for path in sorted(output.rglob('*')) if path.is_file() and path.name != 'summary.json'}
    (output/'summary.json').write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding='utf-8')
    print(json.dumps(summary['totals']), flush=True)
    print(output/'index.html', flush=True)


if __name__ == '__main__':
    main()

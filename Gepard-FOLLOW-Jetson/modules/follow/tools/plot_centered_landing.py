#!/usr/bin/env python3
"""Export recorded centered-landing evidence without changing flight results.

Example: .venv/bin/python tools/plot_centered_landing.py --session test-results/RUN
The default destination is evidence/centered-landing; earlier galleries remain
historical. Only completed result.json reports supply PASS/FAIL labels.
"""
from __future__ import annotations

import argparse
import bisect
import csv
import html
import json
import math
from pathlib import Path
import shutil
import sys
from urllib.parse import quote

from plot_landing import (digest, make_camera_gif, number, read_plot_rows,
                          report_status, synchronized_physics)
from rtl_landing_metrics import _exact_ns


ROOT = Path(__file__).resolve().parents[1]
TITLES = {
    'visible': 'Widoczny kod: centrowanie i lądowanie',
    'late': 'Kod wykryty podczas zniżania: centrowanie i lądowanie',
    'lost': 'Utrata obrazu wysoko: zatrzymanie zniżania',
    'terminal-loss': 'Utrata obrazu podczas centrowania blisko pokładu',
    'absent': 'Brak kodu: zwykłe lądowanie z RTL',
}
MODE_NAMES = {4: 'GUIDED — centrowanie', 6: 'RTL', 9: 'LAND', 17: 'BRAKE — zawis'}
MODE_COLORS = {4: '#8763c6', 6: '#308bc2', 9: '#149369', 17: '#d48224'}
STATE_COLORS = {'ALIGN': '#8763c6', 'DESCEND': '#149369', 'COMMIT': '#d48224',
                'LANDED': '#286549', 'HOLD': '#b34e44'}
GATES = ('center', 'xy', 'speed', 'attitude', 'rates', 'vertical', 'height')
GATE_NAMES = ('Środek obrazu', 'Błąd XY', 'Ruch względny', 'Przechył',
              'Prędkość obrotowa', 'Ruch pionowy', 'Wysokość')
COPY_NAMES = ('result.json', 'session.json', 'landing.toml', 'vision-config.toml',
              'sitl-only.parm', 'landing-start.json', 'landing-confirmed.json',
              'guided-confirmed.json', 'landing-trajectory.csv', 'landing-vision.csv',
              'landing.sdf', 'landing-vision-status.json', 'live-view.png',
              'bridge.log', 'vision.log', 'sitl.log')
METRICS = ('platform_speed_mps', 'duration_s', 'first_camera_detection_time_s',
    'first_acquired_time_s', 'first_land_confirmed_time_s', 'first_guided_confirmed_time_s',
    'minimum_alignment_dwell_observed_s', 'commit_camera_height_m',
    'touchdown_time_s', 'touchdown_error_m', 'touchdown_relative_horizontal_mps',
    'touchdown_relative_vertical_mps', 'last_used_image_to_touchdown_s',
    'final_error_m', 'final_height_over_deck_m', 'final_contact_age_s',
    'mean_gps_bias_north_m', 'mean_fc_bias_north_m', 'measured_pad_east_mps',
    'hold_confirmed_time_s', 'hold_min_gear_clearance_m', 'hold_height_span_m',
    'hold_horizontal_speed_mps', 'hold_vertical_speed_mps',
    'descent_before_first_seen_m', 'marker_reappeared_time_s', 'mode_sequence')


def _style():
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams.update({'font.size': 10, 'axes.spines.top': False,
        'axes.spines.right': False, 'axes.titleweight': 'bold'})
    return plt


def _segments(rows, key):
    segments = []
    for row in rows:
        stamp = number(row.get('t'))
        value = row.get(key)
        if not math.isfinite(stamp):
            continue
        if not segments or segments[-1][2] != value:
            if segments:
                segments[-1][1] = stamp
            segments.append([stamp, stamp, value])
        else:
            segments[-1][1] = stamp
    return segments


def _contact_line(axes, report):
    contact = number(report.get('touchdown_time_s'))
    if math.isfinite(contact):
        for axis in axes:
            axis.axvline(contact, color='#a7413c', ls=':', lw=1.3,
                         label='pierwszy kontakt podwozia')


def plot_flight(rows, report, destination):
    if not rows:
        return False
    plt = _style()
    from matplotlib.patches import Rectangle
    fig, axes = plt.subplots(2, 2, figsize=(14, 9), layout='constrained')
    xy, height, mode, error = axes.flat
    values = lambda key: [row.get(key, math.nan) for row in rows]
    times = values('t')
    xy.plot(values('drone_e'), values('drone_n'), lw=1.8, label='dron — fizyka Gazebo', color='#187eaf')
    xy.plot(values('pad_e'), values('pad_n'), lw=1.5, label='środek pokładu', color='#d28b28')
    first = rows[0]
    if all(math.isfinite(first.get(key, math.nan)) for key in ('pad_e', 'pad_n')):
        xy.add_patch(Rectangle((first['pad_e']-1.5, first['pad_n']-1.5), 3, 3,
            facecolor='#d28b28', alpha=.15, label='pokład 3 × 3 m na początku'))
    xy.scatter([0], [0], marker='+', color='#657789', s=65, label='rzeczywisty HOME')
    xy.scatter([rows[-1].get('drone_e')], [rows[-1].get('drone_n')], marker='x',
               s=55, color='#187eaf', label='koniec zapisu')
    xy.set(xlabel='Wschód [m]', ylabel='Północ [m]', title='Rzeczywisty tor powrotu i podejścia')
    xy.set_aspect('equal', adjustable='datalim')
    xy.legend(fontsize=8)

    aligned = synchronized_physics(rows)
    height.plot(times, [point[1] for point in aligned], color='#187eaf', lw=1.8,
                label='środek drona nad pokładem')
    height.axhspan(1, 2, color='#8763c6', alpha=.12, label='obszar centrowania 1–2 m')
    height.axhline(.195, color='#149369', ls='--', label='podwozie na pokładzie ≈0,195 m')
    height.set(xlabel='Czas od RTL [s symulacji]', ylabel='Wysokość [m]',
               title='Zniżanie, centrowanie i kontakt')
    height.legend(fontsize=8)

    mode.step(times, values('mode'), where='post', color='#20374a', lw=1.8)
    mode.set(yticks=list(MODE_NAMES), yticklabels=list(MODE_NAMES.values()),
             ylim=(2, 19), xlabel='Czas od RTL [s symulacji]',
             title='Tryb potwierdzony przez autopilota')
    for lo, hi, value in _segments(rows, 'mode'):
        for axis in (height, mode):
            axis.axvspan(lo, hi, color=MODE_COLORS.get(value, '#88929a'), alpha=.08)
    error.plot(times, [point[0] for point in aligned], color='#187eaf', lw=1.8,
               label='środek drona → środek planszy')
    error.axhline(.2, color='#149369', ls='--', label='kryterium przy kontakcie: 20 cm')
    error.set_yscale('symlog', linthresh=.1)
    error.set(xlabel='Czas od RTL [s symulacji]', ylabel='Błąd XY [m]',
              title='Pozycje drona i pokładu wyrównane w czasie', ylim=(0, None))
    error.legend(fontsize=8)
    _contact_line((height, mode, error), report)
    for axis in axes.flat:
        axis.grid(alpha=.2)
    title = TITLES.get(report.get('scenario'), 'Nieznany scenariusz')
    fig.suptitle(f'{title} | {report_status(report)}\nJeden ArUco • kamera pionowo w dół • GPS +7 m • Gazebo/SITL',
                 fontsize=15, fontweight='bold')
    fig.supxlabel('Wyłącznie zapisane pomiary. Błąd i wysokość używają wspólnego czasu fizyki; luki >0,15 s pozostają puste.\n'
                  + destination.parent.name, fontsize=9, color='#526777')
    fig.savefig(destination, dpi=140, facecolor='#f5f7fa')
    plt.close(fig)
    return True


def read_control_rows(session, end):
    """Map log receipt time to SIM between real camera-clock anchors.

    Never place a later control decision at the stale last-observation time.
    Missing brackets and camera-clock gaps over 250 ms remain unplotted.
    """
    camera_path, start_path = session/'landing-vision.csv', session/'landing-start.json'
    if not camera_path.is_file() or not start_path.is_file():
        return [], {'reason': 'Brak czasów kamery lub początku RTL.'}
    start = number(json.loads(start_path.read_text()).get('sim_time_s'))
    anchors = {}
    with camera_path.open(newline='', encoding='utf-8-sig') as stream:
        for row in csv.DictReader(stream):
            stamp = _exact_ns(row.get('capture_mono_ns'))
            simulation = number(row.get('sim_time_s'))
            if stamp is not None and math.isfinite(simulation):
                if stamp in anchors and anchors[stamp] != simulation:
                    return [], {'reason': 'Sprzeczne znaczniki czasu tej samej klatki.'}
                anchors[stamp] = simulation
    stamps = sorted(anchors)
    if not math.isfinite(start) or len(stamps) < 2:
        return [], {'reason': 'Za mało poprawnych kotwic czasu kamery.'}
    if any(anchors[b] < anchors[a] for a, b in zip(stamps, stamps[1:])):
        return [], {'reason': 'Czas symulacji w kotwicach kamery cofa się.'}
    events = []
    for path in sorted((session/'logs').glob('landing_*.jsonl')):
        events.extend(json.loads(line) for line in path.read_text().splitlines() if line.strip())
    mapped, omitted = [], 0
    for event in events:
        policy = event.get('rtl_policy')
        stamp = _exact_ns(event.get('monotonic_ns'))
        if not isinstance(policy, dict) or stamp is None:
            continue
        index = bisect.bisect_left(stamps, stamp)
        if index < len(stamps) and stamps[index] == stamp:
            simulation = anchors[stamp]
        elif index == 0 or index == len(stamps) or stamps[index]-stamps[index-1] > 250_000_000:
            omitted += 1
            continue
        else:
            before, after = stamps[index-1:index+1]
            fraction = (stamp-before)/(after-before)
            simulation = anchors[before]+fraction*(anchors[after]-anchors[before])
        elapsed = simulation-start
        if 0 <= elapsed <= end:
            capture = _exact_ns(policy.get('last_capture_mono_ns'))
            age = (stamp-capture)/1e9 if capture is not None else math.nan
            mapped.append(dict(policy, t=elapsed, fc_mode=event.get('fc_mode'),
                velocity_command=event.get('velocity_command'),
                measurement_age_s=age, fresh_measurement=0 <= age <= .25))
    mapped.sort(key=lambda row: row['t'])
    return mapped, {'method': 'monotonic journal timestamp interpolated between actual camera capture_ns/SIM pairs',
        'maximum_host_clock_gap_s': .25, 'extrapolation': False,
        'mapped_events': len(mapped), 'unbracketed_events_omitted': omitted}


def plot_control(rows, report, destination):
    terminal = [row for row in rows if row.get('state') in
                ('ALIGN_REQUESTED', 'ALIGN', 'DESCEND', 'COMMIT_REQUESTED', 'COMMIT', 'LANDED', 'HOLD')]
    if not terminal:
        return False
    plt = _style()
    fig, axes = plt.subplots(4, 1, figsize=(14, 11), sharex=True,
                             layout='constrained', height_ratios=(1.5, 1.3, 1.2, 1.2))
    height, gates, dwell, velocity = axes
    times = [row['t'] for row in terminal]
    values = lambda key: [number(row.get(key)) for row in terminal]
    fresh_values = lambda key: [number(row.get(key)) if row.get('fresh_measurement') else math.nan
                               for row in terminal]
    height.plot(times, fresh_values('height_m'), lw=1.7, color='#187eaf', label='pomiar wizyjny: środek drona → plansza')
    height.plot(times, fresh_values('camera_down_m'), lw=1.3, color='#e09c2c', label='pomiar wizyjny: kamera → plansza')
    height.plot(times, values('alignment_height_m'), color='#8763c6', ls='--', lw=1, label='zadana wysokość centrowania')
    height.axhspan(1, 2, color='#8763c6', alpha=.07)
    height.set(ylabel='Wysokość [m]', title='Końcowe podejście: pomiary i stany kontrolera')
    height.legend(fontsize=8, ncol=3, loc='upper right')

    # Use individual points; a missing gate has its own grey value and cannot
    # look like an enabled gate carried across an unobserved interval.
    for index, name in enumerate(GATES):
        x, colors = [], []
        for row in terminal:
            state = row.get('state')
            active = state == 'ALIGN' or (state in ('DESCEND', 'COMMIT_REQUESTED')
                                          and name not in ('vertical', 'height'))
            value = ((row.get('stability_gates') or {}).get(name)
                     if row.get('fresh_measurement') and active else None)
            x.append(row['t'])
            colors.append('#16845e' if value is True else '#ca554a' if value is False else '#b5bec6')
        gates.scatter(x, [index]*len(x), c=colors, marker='s', s=7, linewidths=0)
    gates.set(yticks=list(range(len(GATES))), yticklabels=GATE_NAMES, ylim=(-.6, 6.6),
              title='Bramki tego etapu: zielony = spełniona, czerwony = niespełniona, szary = nieaktywna / brak danych')
    gates.invert_yaxis()
    dwell.plot(times, values('stable_for_s'), color='#8763c6', label='ciągła stabilność przed DESCEND')
    dwell.plot(times, values('commit_stable_for_s'), color='#d48224', label='stabilność przed COMMIT')
    dwell.axhline(2, color='#8763c6', ls='--', lw=1, label='wymagane 2 s')
    dwell.axhline(.5, color='#d48224', ls=':', lw=1, label='wymagane 0,5 s przed COMMIT')
    dwell.set(ylabel='Czas stabilności [s]', title='Zapisane liczniki stabilności — wartości końcowe zachowane po zmianie etapu')
    dwell.legend(fontsize=8, ncol=2)
    command_down = []
    for row in terminal:
        command = row.get('velocity_command')
        vector = command.get('velocity_ned_mps') if isinstance(command, dict) and command.get('sent') is True else None
        command_down.append(number(vector[2]) if isinstance(vector, (list, tuple)) and len(vector) == 3 else math.nan)
    velocity.plot(times, command_down, color='#187eaf', lw=1.4, label='wysłana prędkość NED w dół')
    relative_speed = [number(row.get('relative_speed_mps')) if row.get('fresh_measurement')
                      and row.get('state') in ('ALIGN', 'DESCEND') else math.nan for row in terminal]
    velocity.plot(times, relative_speed, color='#d48224', lw=1.2, label='zmierzona prędkość względna XY')
    velocity.axhline(0, color='#7e8d98', lw=.8)
    velocity.axhline(.1, color='#d48224', ls=':', lw=1, label='próg względnej prędkości XY: 0,10 m/s')
    velocity.set(xlabel='Czas od RTL [s symulacji]', ylabel='Prędkość [m/s]',
                 title='Komenda zniżania oraz ruch względem planszy')
    velocity.legend(fontsize=8, ncol=2)
    for lo, hi, raw_state in _segments(terminal, 'state'):
        state = raw_state.replace('_REQUESTED', '')
        color = STATE_COLORS.get(state)
        if color:
            for axis in (height, dwell, velocity):
                axis.axvspan(lo, hi, color=color, alpha=.055)
            if hi-lo >= .3:
                height.text((lo+hi)/2, .035, raw_state, transform=height.get_xaxis_transform(),
                            ha='center', va='bottom', fontsize=8, color=color,
                            bbox=dict(facecolor='white', edgecolor='none', alpha=.75, pad=1))
    _contact_line((height, gates, dwell, velocity), report)
    for axis in axes:
        axis.grid(axis='x', alpha=.2)
    fig.suptitle(f'{TITLES.get(report.get("scenario"), "Próba")} | {report_status(report)}\n'
                 'Dowód centrowania: obraz + telemetria FC + faktycznie wysłane komendy',
                 fontsize=15, fontweight='bold')
    fig.supxlabel('Czerwona linia pionowa: pierwszy kontakt. Czas dziennika wyrównany z kamerą; bez ekstrapolacji i pomiarów starszych niż 0,25 s.\n'
                  'Po ALIGN wysokość i ruch pionowy nie blokują zadanego zniżania; po COMMIT/HOLD bramki nie potwierdzają bieżącej stabilności.',
                  fontsize=9, color='#526777')
    fig.savefig(destination, dpi=140, facecolor='#f5f7fa')
    plt.close(fig)
    return True


def export_session(session, output, make_gif=True):
    session = session.resolve(strict=True)
    report = json.loads((session/'result.json').read_text(encoding='utf-8'))
    scenario = report.get('scenario')
    if scenario not in TITLES:
        raise ValueError(f'Nieznany scenariusz w raporcie: {scenario!r}')
    destination = output/scenario/session.name
    if destination.resolve() == session or destination.resolve().is_relative_to(session):
        raise ValueError('Katalog dowodów nie może znajdować się wewnątrz źródłowej sesji.')
    destination.mkdir(parents=True, exist_ok=True)
    copied = {}
    sources = [session/name for name in COPY_NAMES]+list(session.glob('landing-*.png'))
    sources += sorted((session/'logs').glob('landing_*.jsonl'))
    for source in sources:
        if source.is_file() and not source.is_symlink():
            shutil.copy2(source, destination/source.name)
            copied[source.name] = digest(source)
    rows, total = read_plot_rows(session/'landing-trajectory.csv') if (session/'landing-trajectory.csv').is_file() else ([], 0)
    flight = plot_flight(rows, report, destination/'flight.png')
    control_rows, alignment = read_control_rows(session, rows[-1]['t']) if rows else ([], {'reason': 'Brak trajektorii.'})
    control = plot_control(control_rows, report, destination/'control.png')
    animation = (make_camera_gif(session, destination/'camera.gif', timeline_label='RTL', show_modes=True)
                 if make_gif else {'created': False, 'reason': 'Tworzenie GIF wyłączone.'})
    generated = {name: digest(destination/name) for name, created in
                 (('flight.png', flight), ('control.png', control), ('camera.gif', animation.get('created')))
                 if created}
    fc_ages = [number(row.get('commit_visual_age_s')) for row in control_rows]
    fc_ages = [value for value in fc_ages if math.isfinite(value)]
    fc_starts = sorted({row['commit_start_fc_boot_ms'] for row in control_rows
                        if type(row.get('commit_start_fc_boot_ms')) is int})
    summary = dict(session=session.name, source_session=str(session), scenario=scenario,
        title=TITLES[scenario], status=report_status(report), report_passed=report.get('passed'),
        checks=report.get('checks', {}), failed_checks=report.get('failed_checks', []), error=report.get('error'),
        directory=destination.relative_to(output).as_posix(),
        source_rows=total, plot_rows=len(rows), plot_downsampled=len(rows)<total,
        plots={'flight': 'flight.png' if flight else None, 'control': 'control.png' if control else None},
        animation=animation, control_clock_alignment=alignment,
        terminal_clock_evidence={'fc_commit_clock_present': bool(fc_ages),
            'commit_start_fc_boot_ms': fc_starts,
            'maximum_logged_commit_visual_age_s': max(fc_ages) if fc_ages else None,
            'note': 'Recorded controller FC-clock fields only; host watchdog and image freshness remain separate. See raw journal.'},
        source_sha256=report.get('source_sha256', {}), copied_files_sha256=copied,
        exporter_sha256={name: digest(ROOT/'tools'/name) for name in
            ('plot_centered_landing.py', 'plot_landing.py', 'rtl_landing_metrics.py')},
        generated_files_sha256=generated, metrics={key: report.get(key) for key in METRICS})
    (destination/'summary.json').write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding='utf-8')
    return summary


def write_gallery(summaries, output):
    def esc(value):
        return html.escape(str(value))
    def measured(metrics, key, unit='', scale=1):
        value = number(metrics.get(key))
        return f'{value*scale:.2f} {unit}'.strip() if math.isfinite(value) else 'brak pomiaru'
    cards = []
    ordered = sorted(summaries, key=lambda entry: entry['status'] != 'PASS')
    successful_present = any(entry['status'] == 'PASS' for entry in ordered)
    regression_heading = False
    for entry in ordered:
        directory, metrics = quote(entry['directory']), entry['metrics']
        scenario, status = entry['scenario'], entry['status']
        if successful_present and status != 'PASS' and not regression_heading:
            cards.append('<section class="regressions"><h2>Zachowane próby niezaliczone</h2>'
                '<p>Poniższe przebiegi służą porównaniu i diagnozie. Każdy zachowuje własny wynik, konfigurację oraz wersje źródeł.</p></section>')
            regression_heading = True
        if scenario == 'absent':
            measures = [('Kontakt z ziemią', 'touchdown_time_s', 's', 1),
                ('Odległość od planszy po zatrzymaniu', 'final_error_m', 'm', 1),
                ('Zmierzony bias GPS N', 'mean_gps_bias_north_m', 'm', 1)]
        elif scenario in ('lost', 'terminal-loss'):
            measures = [('Potwierdzony BRAKE', 'hold_confirmed_time_s', 's', 1),
                ('Prześwit podwozia w końcowym zawisie', 'hold_min_gear_clearance_m', 'm', 1),
                ('Rozpiętość wysokości zawisu', 'hold_height_span_m', 'cm', 100)]
        else:
            measures = [('Błąd pierwszego kontaktu', 'touchdown_error_m', 'cm', 100),
                ('Prędkość względna XY przy kontakcie', 'touchdown_relative_horizontal_mps', 'm/s', 1),
                ('Zaobserwowany ciągły czas stabilności', 'minimum_alignment_dwell_observed_s', 's', 1),
                ('Ostatni użyty obraz → kontakt', 'last_used_image_to_touchdown_s', 's', 1)]
        measures_html = ''.join(f'<div><dt>{esc(label)}</dt><dd>{measured(metrics, key, unit, scale)}</dd></div>'
                                for label, key, unit, scale in measures)
        plots = ''.join(f'<a href="{directory}/{name}"><img src="{directory}/{name}" alt="{label}"></a>'
            for name, label in ((entry['plots']['flight'], 'Tor lotu, wysokość, tryby FC i błąd'),
                                (entry['plots']['control'], 'Warunki centrowania i sterowanie zniżaniem')) if name)
        camera = (f'<figure><img class="camera" src="{directory}/camera.gif" alt="Rzeczywiste klatki kamery z trybem FC">'
            '<figcaption>Skrót rzeczywistych klatek. Odstępy czasu są nierówne; czytaj czas SIM i potwierdzony tryb FC na obrazie.</figcaption></figure>'
            if entry['animation'].get('created') else f'<p>{esc(entry["animation"].get("reason", "Brak zapisu kamery."))}</p>')
        checks = ''.join(f'<li class="{ "ok" if passed is True else "bad" }">{esc(name)}: '
                         f'{"PASS" if passed is True else "FAIL"}</li>' for name, passed in entry['checks'].items())
        raw_links = [('result.json', 'Oryginalny wynik'), ('summary.json', 'Metryki, źródła i SHA-256')]
        raw_links += [(name, 'Trajektoria CSV' if name == 'landing-trajectory.csv' else 'Pomiary obrazu CSV')
                     for name in ('landing-trajectory.csv', 'landing-vision.csv') if name in entry['copied_files_sha256']]
        raw_links += [(name, 'Dziennik sterowania JSONL') for name in entry['copied_files_sha256'] if name.endswith('.jsonl')]
        if entry['error']:
            raw_links += [(name, name) for name in ('bridge.log', 'vision.log', 'sitl.log')
                         if name in entry['copied_files_sha256']]
        links = ' · '.join(f'<a href="{directory}/{quote(name)}">{label}</a>' for name, label in raw_links)
        issue = f'<p class="problem">{esc(entry["error"])}</p>' if entry['error'] else ''
        if status != 'PASS' and entry['failed_checks']:
            issue += '<p class="problem">Niezaliczone: '+esc(', '.join(entry['failed_checks']))+'</p>'
        speed = measured(metrics, 'platform_speed_mps', 'm/s')
        cards.append(f'<article><div class="heading"><h2>{esc(entry["title"])}</h2>'
            f'<strong class="status {status.lower()}">{status}</strong></div>'
            f'<p class="session">{esc(entry["session"])} · zadana prędkość pokładu {speed}</p>'
            f'<dl>{measures_html}</dl>{issue}{camera}{plots}'
            f'<details><summary>Wszystkie kontrole z oryginalnego raportu</summary><ul>{checks or "<li>Brak zapisanych kontroli.</li>"}</ul></details>'
            f'<p class="links">{links}</p></article>')
    document = '''<!doctype html><html lang="pl"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Gepard — centrowanie ArUco przed lądowaniem</title><style>
body{margin:0;background:#edf2f6;color:#172b3c;font:16px/1.55 system-ui,sans-serif}main{max-width:1200px;margin:auto;padding:30px 24px}h1{font-size:34px;line-height:1.15;margin:0 0 15px}h2{font-size:23px;margin:0}article{background:white;padding:25px;border-radius:15px;margin:28px 0}.heading{display:flex;align-items:center;justify-content:space-between;gap:16px}.status{padding:4px 12px;border-radius:7px;background:#e8edf2}.pass{color:#08663e;background:#def4e8}.fail{color:#a32725;background:#fde8e6}.session{font:13px monospace;color:#546b7b;overflow-wrap:anywhere}dl{display:grid;grid-template-columns:repeat(4,1fr);gap:16px}dt{font-size:13px;color:#546b7b}dd{margin:5px 0;font-size:23px;font-weight:650}img{display:block;width:100%;height:auto;border-radius:9px;margin:20px 0}.camera{max-width:720px;margin:auto}figure{margin:25px 0}figcaption{font-size:13px;color:#546b7b;max-width:720px;margin:10px auto}a{color:#087bac}details{border-top:1px solid #e3eaf0;margin-top:20px;padding:15px 0}summary{cursor:pointer}.problem,.bad{color:#a32725}.problem{font-weight:600;overflow-wrap:anywhere}.ok{color:#266947}.note{border-left:4px solid #8763c6;background:#e7e4f4;padding:12px 18px}.links{font-size:14px}.steps{display:flex;flex-wrap:wrap;gap:8px;margin:20px 0}.steps span{padding:8px 12px;border-radius:8px;background:#dde9f1}.steps .guided{background:#e8e0f4}.steps .land{background:#dcefe6}@media(max-width:700px){main{padding:22px 14px}article{padding:18px}dl{grid-template-columns:repeat(2,1fr)}h1{font-size:28px}.heading{align-items:start}}</style>
<main><h1>Wycentruj ArUco, ustabilizuj drona, dopiero wtedy schodź</h1>
<p>Jeden duży kod na planszy 80 × 80 cm i kamera pionowo w dół. Zapisane próby wykorzystują obraz z Gazebo oraz ArduCopter SITL z błędem GPS około 7 m.</p>
<div class="steps"><span>RTL — powrót</span><span class="land">LAND — podejście wizyjne</span><span class="guided">GUIDED — centrowanie na 1–2 m</span><span class="guided">2 s stabilności → zniżanie</span><span class="land">LAND — ostatni odcinek i kontakt</span></div>
<p>W końcowym podejściu kontroler sprawdza położenie kodu w obrazie, błąd poziomy, ruch względny, przechył i prędkość obrotową. Niespełnienie warunków zatrzymuje zniżanie na czas ponownego centrowania. Utrata obrazu przed zatwierdzeniem końcowego odcinka uruchamia BRAKE. Brak wykrycia kodu przez cały RTL pozwala na zwykłe lądowanie.</p>
<p class="note">PASS pochodzi wyłącznie z kompletnego raportu i wszystkich zapisanych kontroli. W zwykłej próbie precyzyjnego lądowania sam zawis nie wystarcza: potrzebny jest fizyczny kontakt podwozia, błąd ≤20 cm i automatyczne rozbrojenie. Utrata obrazu po COMMIT ma osobny ograniczony czas na dokończenie ostatniego odcinka. Ta galeria pokazuje symulację, nie lot sprzętowy.</p>
'''+''.join(cards)+'''<p>Wysokość fizyczna dotyczy środka drona; podwozie dotyka pokładu przy około 0,195 m. Dziennik kontrolera pokazuje również ostatnie zachowane pomiary, a ich świeżość jest oceniana osobno. <a href="summary.json">Zbiorczy indeks źródeł</a> · <a href="../rtl-landing/index.html">Wcześniejsze próby RTL z zawisem po utracie</a></p></main></html>'''
    (output/'index.html').write_text(document, encoding='utf-8')
    (output/'summary.json').write_text(json.dumps(dict(sessions=summaries,
        scope='Recorded Gazebo/SITL centered landing; no hardware validation',
        acceptance='PASS is copied only from completed report.passed=true with every recorded check true'),
        indent=2, ensure_ascii=False), encoding='utf-8')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session', type=Path, action='append', required=True)
    parser.add_argument('--output', type=Path, default=ROOT/'evidence/centered-landing')
    parser.add_argument('--no-gif', action='store_true')
    args = parser.parse_args(argv)
    output = args.output.resolve()
    for historical in ('landing', 'rtl-landing', 'ar0234'):
        if output.is_relative_to((ROOT/'evidence'/historical).resolve()):
            parser.error('Wcześniejsze dowody pozostają historyczne; wybierz evidence/centered-landing.')
    try:
        output.mkdir(parents=True, exist_ok=True)
        summaries = [export_session(session, output, not args.no_gif) for session in args.session]
        write_gallery(summaries, output)
    except (OSError, ValueError, ImportError) as exc:
        print(f'Export failed: {exc}', file=sys.stderr)
        return 1
    print(json.dumps(dict(gallery=str(output/'index.html'), sessions=[dict(
        session=entry['session'], status=entry['status'], gif=entry['animation'].get('created'),
        control_plot=bool(entry['plots']['control'])) for entry in summaries]), indent=2))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

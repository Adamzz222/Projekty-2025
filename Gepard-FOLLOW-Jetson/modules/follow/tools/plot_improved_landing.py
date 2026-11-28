#!/usr/bin/env python3
"""Export current recorded flights without rewriting the earlier FAIL gallery."""
from __future__ import annotations

import argparse
import html
import json
import math
from pathlib import Path
import sys
import tomllib
from urllib.parse import quote

from plot_centered_landing import export_session, read_control_rows
from plot_damaged_landing import export as export_damaged
from plot_landing import digest, number, read_plot_rows


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = ROOT / 'evidence/improved-landing'
MODE_NAMES = {4: 'GUIDED', 6: 'RTL', 9: 'LAND', 17: 'BRAKE'}
PROFILES = {'clean': 'Czysty kod', 'worn': 'Brud i wąskie rysy',
            'cut': 'Przecięcia wzoru i obwódki', 'severe': 'Mocno uszkodzony kod'}


def fmt(value, suffix='', scale=1):
    value = number(value)
    return f'{value*scale:.2f}{suffix}' if math.isfinite(value) else 'brak pomiaru'


def subject(entry):
    if entry['scenario'] == 'absent':
        return 'Brak kodu: zwykłe lądowanie z RTL'
    if entry['scenario'] in ('lost', 'terminal-loss'):
        return 'Wymuszona utrata obrazu: zatrzymanie'
    return 'Lądowanie precyzyjne'


def plot_fov(session, saved, report):
    """Plot only recorded fresh measurements, with no extrapolated corners."""
    path = session / 'landing-trajectory.csv'
    if not path.is_file():
        return None
    physical, _ = read_plot_rows(path)
    if not physical:
        return None
    controls, _ = read_control_rows(session, physical[-1]['t'])
    rows = [row for row in controls if row.get('state') in
            ('ALIGN_REQUESTED', 'ALIGN', 'DESCEND', 'COMMIT_REQUESTED', 'COMMIT', 'LANDED', 'HOLD')]
    measured = [row for row in rows if row.get('fresh_measurement') and
                math.isfinite(number(row.get('image_margin_norm')))]
    if not measured:
        return None
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(2, 1, figsize=(14, 7), sharex=True, layout='constrained')
    times = [row['t'] for row in rows]
    def values(key, scale=1):
        return [number(row.get(key))*scale if row.get('fresh_measurement') else math.nan for row in rows]
    axes[0].plot(times, values('camera_down_m'), color='#1779a5', label='kamera → plansza, pomiar wizyjny')
    axes[0].plot(times, values('commit_threshold_m'), color='#c7781d', ls='--',
                 label='zapisany próg końcowego LAND z obrysu kodu')
    axes[0].set(ylabel='Odległość pionowa [m]', title='Próg końcowego odcinka uwzględnia obrys i obrót kodu')
    axes[1].plot(times, values('image_margin_norm', 100), color='#27754f',
                 label='najmniejszy odstęp pełnego kodu od krawędzi obrazu')
    axes[1].axhline(0, color='#a44136', lw=1, ls=':', label='krawędź kadru')
    axes[1].set(ylabel='Margines [% wymiaru obrazu]', xlabel='Czas od RTL [s symulacji]')
    first_commit = next((row['t'] for row in rows if row.get('state') == 'COMMIT_REQUESTED'), None)
    for axis in axes:
        if first_commit is not None:
            axis.axvline(first_commit, color='#8c61a3', ls='--', label='żądanie końcowego LAND')
        contact = number(report.get('touchdown_time_s'))
        if math.isfinite(contact):
            axis.axvline(contact, color='#a44136', ls=':', label='pierwszy kontakt')
        axis.grid(alpha=.2)
        axis.legend(fontsize=9)
    fig.suptitle('Zapis rzeczywistych pomiarów i decyzji kontrolera', fontsize=15, fontweight='bold')
    fig.supxlabel('Luki: brak świeżego pomiaru lub kotwic czasu. Po utracie kodu nie dopisujemy pozycji jego rogów.\n'
                  + session.name, fontsize=9, color='#526777')
    fig.savefig(saved / 'fov.png', dpi=140, facecolor='#f5f7fa')
    plt.close(fig)
    return {'fresh_measurements': len(measured),
            'minimum_recorded_margin_norm': min(number(row['image_margin_norm']) for row in measured),
            'commit_threshold_min_m': min(number(row['commit_threshold_m']) for row in measured),
            'commit_threshold_max_m': max(number(row['commit_threshold_m']) for row in measured),
            'note': 'Recorded fresh terminal observations only; no extrapolation after loss.'}


def export(session, output):
    report = json.loads((session / 'result.json').read_text(encoding='utf-8'))
    damage = report.get('board_damage')
    entry = export_damaged(session, output) if isinstance(damage, dict) else export_session(session, output)
    saved = output / entry['directory']
    profile = damage.get('profile') if isinstance(damage, dict) else None
    speed = number(entry['metrics'].get('platform_speed_mps'))
    if entry['scenario'] in ('visible', 'late'):
        movement = 'platforma nieruchoma' if speed == 0 else f'platforma {fmt(speed, " m/s")}'
        entry['title'] = f'{PROFILES.get(profile, "Kod ArUco")} — {movement}'
    else:
        entry['title'] = subject(entry)
    entry['observed_flight'] = {
        'ground_contact': report.get('first_ground_contact') is not None,
        'deck_contact': report.get('first_contact') is not None,
        'autodisarmed': report.get('autodisarmed') is True,
    }
    config = tomllib.loads((saved / 'landing.toml').read_text(encoding='utf-8'))
    entry['approach_settings'] = {'terminal': config.get('terminal', {}),
        'LAND_SPD_MS': config.get('expected_parameters', {}).get('LAND_SPD_MS'),
        'PSC_ANGLE_MAX': config.get('expected_parameters', {}).get('PSC_ANGLE_MAX')}
    fov = plot_fov(session, saved, report)
    if fov is not None:
        entry['fov_evidence'] = fov
        entry['plots']['fov'] = 'fov.png'
        entry['generated_files_sha256']['fov.png'] = digest(saved / 'fov.png')
    entry['exporter_sha256'][Path(__file__).name] = digest(Path(__file__))
    (saved / 'summary.json').write_text(json.dumps(entry, indent=2, ensure_ascii=False), encoding='utf-8')
    return entry


def gallery(entries, output, *, regression=False, iteration=False, settling=False):
    esc = html.escape
    cards, rows = [], []
    for entry in entries:
        directory = quote(entry['directory'])
        metrics = entry['metrics']
        scenario = entry['scenario']
        if scenario == 'absent':
            measure = ('Odległość od planszy po zatrzymaniu', fmt(metrics.get('final_error_m'), ' m'))
            note = 'W tej próbie PASS ocenia zwykłe lądowanie, gdy kod nie pojawił się ani razu. To nie jest zaliczenie lądowania na planszy.'
        elif scenario in ('lost', 'terminal-loss'):
            measure = ('BRAKE potwierdzony przez FC', fmt(metrics.get('hold_confirmed_time_s'), ' s od RTL'))
            note = 'W tej próbie PASS ocenia zatrzymanie po wymuszonej utracie obrazu i zachowanie blokady. Nie wymaga kontaktu z pokładem.'
        else:
            measure = ('Błąd pierwszego kontaktu', fmt(metrics.get('touchdown_error_m'), ' cm', 100))
            note = 'PASS wymaga kontaktu podwozia z pokładem, błędu ≤20 cm, zgodnej prędkości względnej i automatycznego rozbrojenia.'
        status = entry['status']
        rows.append(f'<tr><td><a href="#{esc(entry["session"])}">{esc(entry["title"])}</a></td>'
                    f'<td>{esc(measure[1])}</td><td><span class="badge {status.lower()}">{status}</span></td></tr>')
        if scenario in ('visible', 'late'):
            measures = [measure,
                ('Ciągła stabilność na 1–2 m', fmt(metrics.get('minimum_alignment_dwell_observed_s'), ' s')),
                ('Ostatni użyty obraz → kontakt', fmt(metrics.get('last_used_image_to_touchdown_s'), ' s')),
                ('Prędkość względna XY', fmt(metrics.get('touchdown_relative_horizontal_mps'), ' m/s'))]
        else:
            measures = [measure,
                ('Końcowa wysokość środka drona nad pokładem', fmt(metrics.get('final_height_over_deck_m'), ' m')),
                ('Zmierzony błąd GPS N', fmt(metrics.get('mean_gps_bias_north_m'), ' m'))]
        metrics_html = '<dl>'+''.join(f'<div><dt>{esc(label)}</dt><dd>{esc(value)}</dd></div>' for label,value in measures)+'</dl>'
        media = []
        if entry.get('board_damage'):
            media.append(f'<figure class="board"><img src="{directory}/landing-damage-board.png" alt="Wzorzec wydruku użyty w tej próbie">'
                         '<figcaption>Faktyczny wzorzec planszy w scenie Gazebo.</figcaption></figure>')
        if entry['animation'].get('created'):
            media.append(f'<figure class="camera"><img src="{directory}/camera.gif" alt="Zapis kamery drona z symulacji">'
                         '<figcaption>Skrót rzeczywistych klatek. Czytaj czas SIM i potwierdzony tryb FC; odstępy między klatkami są nierówne.</figcaption></figure>')
        media_html = '<div class="media">'+''.join(media)+'</div>'
        plots = ''.join(f'<a href="{directory}/{quote(name)}"><img class="plot" src="{directory}/{quote(name)}" alt="{label}"></a>'
            for key,label in [('flight','Tor lotu, wysokość i błąd'),('control','Centrowanie i warunki zniżania'),('fov','Obrys kodu i próg końcowego LAND')]
            if (name := entry['plots'].get(key)))
        failed = entry.get('failed_checks', [])
        issue = '<p class="problem">Niezaliczone kontrole: '+esc(', '.join(failed))+'</p>' if failed else ''
        if entry.get('error'):
            issue += '<p class="problem">'+esc(str(entry['error']))+'</p>'
        checks = ''.join(f'<li class="{ "ok" if ok is True else "problem" }">{esc(name)}: {"PASS" if ok is True else "FAIL"}</li>'
                         for name,ok in entry['checks'].items())
        modes = ' → '.join(MODE_NAMES.get(mode,str(mode)) for mode in metrics.get('mode_sequence') or [])
        links = [('result.json','Oryginalny wynik'),('summary.json','Metryki i SHA-256')]
        links += [(name,'Obserwacje kamery CSV' if 'vision' in name else 'Fizyka lotu CSV')
                  for name in ('landing-vision.csv','landing-trajectory.csv') if name in entry['copied_files_sha256']]
        links += [(name,'Dziennik sterowania') for name in entry['copied_files_sha256'] if name.endswith('.jsonl')]
        if entry.get('board_damage'):
            links.append(('board-damage.json','Wzorzec uszkodzeń'))
        links_html = ' · '.join(f'<a href="{directory}/{quote(path)}">{label}</a>' for path,label in links)
        cards.append(f'<article id="{esc(entry["session"])}"><div class="heading"><h2>{esc(entry["title"])}</h2>'
            f'<strong class="badge {status.lower()}">{status}</strong></div><p>{esc(note)}</p>{metrics_html}'
            f'<p class="small">{esc(entry["session"])} · tryby FC: {esc(modes)}</p>{issue}{media_html}{plots}'
            f'<details><summary>Wszystkie kontrole z oryginalnego raportu</summary><ul>{checks}</ul></details>'
            f'<p class="links">{links_html}</p></article>')
    precision = [entry for entry in entries if entry['scenario'] in ('visible','late')]
    passed = sum(entry['status'] == 'PASS' for entry in precision)
    document = '''<!doctype html><html lang="pl"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Gepard — poprawione podejście do ArUco</title><style>
body{margin:0;background:#edf2f6;color:#172b3c;font:16px/1.55 system-ui,sans-serif}main{max-width:1200px;margin:auto;padding:32px 24px}h1{font-size:36px;line-height:1.15;max-width:950px}h2{font-size:23px;margin:0}a{color:#087bac}article{background:white;padding:25px;border-radius:15px;margin:28px 0}.heading{display:flex;align-items:start;justify-content:space-between;gap:16px}.badge{display:inline-block;padding:4px 12px;border-radius:7px;background:#e8edf2}.pass{color:#08663e;background:#def4e8}.fail{color:#a32725;background:#fde8e6}.steps{display:flex;flex-wrap:wrap;gap:8px;margin:20px 0}.steps span{padding:8px 12px;border-radius:8px;background:#dde9f1}.note{border-left:4px solid #8763c6;background:#e7e4f4;padding:12px 18px}.small,figcaption,dt{font-size:13px;color:#546b7b}.small{overflow-wrap:anywhere}dl{display:grid;grid-template-columns:repeat(4,1fr);gap:16px}dd{margin:5px 0;font-size:23px;font-weight:650}table{width:100%;border-collapse:collapse;background:white}td,th{padding:12px;border-bottom:1px solid #dbe3ea;text-align:left}.media{display:flex;gap:24px;align-items:start;justify-content:center}.media figure{margin:16px 0}.board{flex:0 1 260px}.camera{flex:1 1 680px;max-width:800px}img{display:block;width:100%;height:auto;border-radius:9px}.plot{margin:24px 0}.media img{object-fit:contain;background:#e9eef2}.problem{color:#a32725;overflow-wrap:anywhere}.ok{color:#266947}details{border-top:1px solid #e3eaf0;margin-top:20px;padding:15px 0}summary{cursor:pointer}.links{font-size:14px}@media(max-width:750px){main{padding:22px 12px}article{padding:18px}h1{font-size:29px}dl{grid-template-columns:repeat(2,1fr)}.media{display:block}.board{max-width:280px}td,th{padding:8px;font-size:13px}}
</style><main><h1>Wcześniejsze hamowanie i zejście zależne od kadru</h1>
<p>Jeden ArUco 64 cm na planszy 80 × 80 cm, kamera pionowo w dół, GPS przesunięty o około 7 m. Poniżej są zapisane nowe loty Gazebo + ArduCopter SITL.</p>
<div class="steps"><span>RTL → zobaczenie kodu</span><span>GUIDED już na 3 m</span><span>Centrowanie na 1,5 m przez 2 s</span><span>Próg LAND z obrysu: 0,65–0,90 m</span><span>Końcowe LAND: 0,40 m/s</span></div>
<p>Wcześniejsze przejęcie sterowania daje czas na wyhamowanie i dopasowanie prędkości do platformy. Regulator uwzględnia cały obrys kodu: obrócona plansza może wypełnić kadr wcześniej. Zniżanie nadal wymaga wycentrowania i stabilnego ruchu, a ostatni odcinek ma ograniczenie wieku ostatniej prawdziwej obserwacji.</p>
<p class="note">Kryterium ostatni użyty obraz → fizyczny kontakt pozostaje &lt;2 s. Nie dopisujemy wykryć po utracie kodu. Utrata przed zatwierdzeniem końcowego odcinka wymaga BRAKE; brak jakiegokolwiek wykrycia przez cały powrót pozwala na zwykłe lądowanie.</p>
<p><a href="../damaged-landing/index.html">Poprzednie próby: wszystkie 5 niezaliczonych lądowań, w tym czysty kod</a> · <a href="../damaged-landing/bench/index.html">Macierz odczytu uszkodzonego wydruku</a> · <a href="../source-snapshots/README.md">Zachowane wersje źródeł wcześniejszych prób</a></p>'''
    lean_limits = {entry.get('approach_settings', {}).get('PSC_ANGLE_MAX') for entry in entries}
    if lean_limits == {12}:
        document += ('<p>W tych zapisach regulator pozycji autopilota ma limit pochylenia '
            '<b>12°</b>. Ogranicza żądane przechylenie po utracie kodu, gdy pokład jedzie dalej. '
            'Ustawienie obejmuje wszystkie tryby korzystające z tego regulatora; moduł weryfikuje '
            'parametr FC, ale sam go nie zapisuje. Potwierdzenie kontaktu nadal pochodzi z autopilota.</p>')
    if regression or iteration:
        document = document.replace('href="../', 'href="../../')
    if regression:
        document = document.replace('<h1>Wcześniejsze hamowanie i zejście zależne od kadru</h1>',
            '<h1>Niezaliczona próba pośrednia — zachowany wynik</h1>')
        document += ('<p class="note">Ta próba zachowuje pełny wynik FAIL i źródła użyte podczas wykonania. '
            'Sam dobry kontakt nie wystarczył: po przyziemieniu limit utraty obrazu uruchomił BRAKE, '
            'zanim autopilot potwierdził stan ON_GROUND. Brak automatycznego rozbrojenia uniemożliwił zaliczenie całego lądowania. '
            '<a href="../index.html">Bieżące próby po poprawkach</a>.</p>')
    elif iteration:
        document = document.replace('<h1>Wcześniejsze hamowanie i zejście zależne od kadru</h1>',
            '<h1>Pośrednia wersja podejścia — zachowana seria prób</h1>')
        document += ('<p class="note">Zachowano oryginalne wyniki tej wersji, w tym niezaliczone próby. '
            'Ta seria nie potwierdza działania późniejszych wersji kodu. '
            '<a href="../index.html">Bieżące próby po poprawkach</a>.</p>')
        if settling:
            document += ('<p>Seria z limitem pochylenia 12° i budżetem potwierdzenia lądowania 5 s: '
                'czysty kod zachowuje oryginalny FAIL. Ewaluator nie uwzględnił wieku obrazu, '
                'gdy sterownik prawidłowo wstrzymał komendy i wyzerował flagi stabilności. '
                'Późniejsza poprawka dotyczy oceny świeżości; nie przepisuje wyniku tego lotu. '
                '<a href="../../diagnostics/stability/README.md">Diagnoza z oryginalnych zapisów</a>.</p>')
    else:
        if (output / 'regressions/summary.json').is_file():
            document += '<p><a href="regressions/index.html">Zachowana niezaliczona próba pośrednia: kontakt poprawny, zakończenie lądowania niezaliczone</a></p>'
        if (output / 'iterations/summary.json').is_file():
            document += '<p><a href="iterations/index.html">Zachowana wcześniejsza seria pięciu prób poprawionego podejścia</a></p>'
        if (output / 'psc12-regressions/summary.json').is_file():
            document += '<p><a href="psc12-regressions/index.html">Próba z limitem pochylenia 12° i wcześniejszym limitem czasu: zachowany FAIL</a></p>'
        if (output / 'settling-iterations/summary.json').is_file():
            document += '<p><a href="settling-iterations/index.html">Seria przed poprawką oceny świeżości: zachowane 4 PASS i 1 FAIL</a></p>'
    document += f'<p><b>Lądowania precyzyjne: {passed}/{len(precision)} PASS.</b> Próby utraty obrazu i braku kodu mają osobne kryteria.</p>'
    document += '<table><thead><tr><th>Scenariusz</th><th>Zmierzony wynik</th><th>Ocena</th></tr></thead><tbody>'+''.join(rows)+'</tbody></table>'
    document += ''.join(cards)+'<p>To próby symulacyjne z szumem kamery i uszkodzeniami powierzchni. Nie są walidacją sprzętową. <a href="summary.json">Indeks wyników i integralności</a></p></main></html>'
    (output / 'index.html').write_text(document, encoding='utf-8')
    (output / 'summary.json').write_text(json.dumps({'sessions':entries,
        'scope':'Recorded Gazebo/SITL improved approach; no hardware validation',
        'acceptance':'Original completed reports only. Precision landing, loss response and no-marker fallback assessed separately.'},
        indent=2, ensure_ascii=False), encoding='utf-8')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session', type=Path, action='append', required=True)
    parser.add_argument('--output', type=Path, default=OUTPUT)
    parser.add_argument('--append', action='store_true', help='retain already exported current-gallery entries')
    args = parser.parse_args(argv)
    output = args.output.resolve()
    regression_outputs = {(OUTPUT / name).resolve() for name in ('regressions', 'psc12-regressions')}
    iteration_outputs = {(OUTPUT / name).resolve() for name in ('iterations', 'settling-iterations')}
    allowed = {OUTPUT.resolve(), *iteration_outputs, *regression_outputs}
    if output not in allowed:
        parser.error('This exporter writes only evidence/improved-landing and its regression/iteration subdirectories.')
    output.mkdir(parents=True, exist_ok=True)
    entries = json.loads((output / 'summary.json').read_text(encoding='utf-8'))['sessions'] if args.append and (output / 'summary.json').is_file() else []
    by_session = {entry['session']: entry for entry in entries}
    try:
        for session in args.session:
            entry = export(session.resolve(strict=True), output)
            by_session[entry['session']] = entry
        entries = list(by_session.values())
        gallery(entries, output, regression=output in regression_outputs,
                iteration=output in iteration_outputs,
                settling=output == (OUTPUT / 'settling-iterations').resolve())
    except (OSError, ValueError, ImportError) as exc:
        print(f'Export failed: {exc}', file=sys.stderr)
        return 1
    print(json.dumps({'gallery':str(output / 'index.html'), 'trials':[
        {'session':entry['session'],'status':entry['status'],'scenario':entry['scenario']} for entry in entries]}, indent=2))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

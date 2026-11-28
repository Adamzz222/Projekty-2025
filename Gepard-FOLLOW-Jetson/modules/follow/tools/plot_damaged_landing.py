#!/usr/bin/env python3
"""Recorded damaged-print flights, with original precision-landing verdicts."""
import argparse
import html
import json
from pathlib import Path
import shutil
from urllib.parse import quote

from plot_centered_landing import export_session
from plot_landing import digest, number

ROOT = Path(__file__).resolve().parents[1]
TITLES = {'clean': 'Czysty wydruk', 'worn': 'Zabrudzenia i wąskie rysy',
          'cut': 'Przecięcia wzoru i obwódki', 'severe': 'Mocne uszkodzenie narożnika i pasa kodu'}


def export(session, output):
    report = json.loads((session/'result.json').read_text())
    damage = report.get('board_damage')
    if not isinstance(damage, dict) or damage.get('profile') not in TITLES:
        raise ValueError(f'Session has no valid damaged-board record: {session}')
    entry = export_session(session, output)
    saved = output/entry['directory']
    shutil.copy2(session/'board-damage.json', saved/'board-damage.json')
    entry['copied_files_sha256']['board-damage.json'] = digest(saved/'board-damage.json')
    entry['board_damage'] = damage
    entry['observed_flight'] = {
        'ground_contact': report.get('first_ground_contact') is not None,
        'deck_contact': report.get('first_contact') is not None,
        'autodisarmed': report.get('autodisarmed') is True,
    }
    entry['title'] = TITLES[damage['profile']]
    entry['exporter_sha256']['plot_damaged_landing.py'] = digest(Path(__file__))
    (saved/'summary.json').write_text(json.dumps(entry, indent=2, ensure_ascii=False), encoding='utf-8')
    return entry


def gallery(entries, output):
    esc = html.escape
    def fmt(value, scale=1, suffix=''):
        import math
        value = number(value)
        return f'{value*scale:.2f}{suffix}' if math.isfinite(value) else 'brak pomiaru'
    cards, rows = [], []
    for entry in entries:
        damage, metrics = entry['board_damage'], entry['metrics']
        directory = quote(entry['directory'])
        passed = entry['status'] == 'PASS'
        loss_trial = entry['scenario'] in ('lost', 'terminal-loss')
        subject = 'Reakcja na wymuszoną utratę obrazu' if loss_trial else 'Lądowanie precyzyjne'
        outcome = subject + (' — próba zaliczona' if passed else ' — próba niezaliczona')
        error = fmt(metrics.get('touchdown_error_m'), 100, ' cm')
        speed = fmt(metrics.get('platform_speed_mps'), suffix=' m/s')
        modes = ' → '.join({4:'GUIDED',6:'RTL',9:'LAND',17:'BRAKE'}.get(m,str(m))
                           for m in metrics.get('mode_sequence') or [])
        observed = entry['observed_flight']
        if observed['ground_contact'] and observed['autodisarmed']:
            behavior = ('Kontakt z ziemią i automatyczne rozbrojenie; odległość od planszy '
                        + fmt(metrics.get('final_error_m'), suffix=' m') + '.')
        elif 17 in (metrics.get('mode_sequence') or []) and not observed['deck_contact']:
            behavior = ('Potwierdzony BRAKE, bez kontaktu z pokładem. Końcowa wysokość środka drona nad pokładem: '
                        + fmt(metrics.get('final_height_over_deck_m'), suffix=' m') + '.')
        else:
            behavior = 'Szczegółowe warunki kontaktu i rozbrojenia są w oryginalnym raporcie.'
        rows.append(f'<tr><td><a href="#{entry["session"]}">{esc(entry["title"])}</a></td>'
                    f'<td>{speed}</td><td>{error}</td><td class="{entry["status"].lower()}">{entry["status"]}</td></tr>')
        media = f'<div class="media"><figure><img src="{directory}/landing-damage-board.png" alt="Uszkodzony wydruk — wzorzec">'
        media += '<figcaption>Wzorzec uszkodzenia. Te same kształty są przymocowane do planszy w Gazebo.</figcaption></figure>'
        if entry['animation'].get('created'):
            media += f'<figure><img src="{directory}/camera.gif" alt="Rzeczywisty zapis kamery drona">'
            media += '<figcaption>Zapis kamery w symulacji. Skrót czasu; czytaj czas SIM na klatkach.</figcaption></figure>'
        media += '</div>'
        plots = ''.join(f'<a href="{directory}/{plot}"><img src="{directory}/{plot}" alt="Zapisane pomiary lotu"></a>'
                        for plot in entry['plots'].values() if plot)
        failed = ', '.join(entry['failed_checks'])
        details = f'<p class="fail">Niezaliczone kontrole: {esc(failed)}</p>' if failed else ''
        if entry.get('error'):
            details += f'<p class="fail">{esc(entry["error"])}</p>'
        cards.append(f'<article id="{entry["session"]}"><h2>{esc(entry["title"])}</h2>'
            f'<p class="{entry["status"].lower()}"><b>{entry["status"]}: {outcome}</b></p>'
            f'<p>Platforma: {speed} · błąd kontaktu: {error} · tryby FC: {esc(modes)}</p>'
            f'<p>{esc(behavior)}</p>'
            f'<p class="small">{esc(entry["session"])} · stałe uszkodzenie, seed {damage["seed"]}</p>'
            f'{media}{details}{plots}<p><a href="{directory}/result.json">Oryginalny wynik i wszystkie kontrole</a> · '
            f'<a href="{directory}/board-damage.json">Opis uszkodzenia</a> · '
            f'<a href="{directory}/summary.json">Metryki i SHA-256</a></p></article>')
    doc = '''<!doctype html><html lang="pl"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Gepard — testy uszkodzonego ArUco</title><style>
body{margin:0;background:#edf2f6;color:#172b3c;font:16px/1.55 system-ui,sans-serif}main{max-width:1200px;margin:auto;padding:30px 24px}h1{font-size:34px;line-height:1.15}h2{font-size:25px}article{background:white;padding:24px;border-radius:14px;margin:28px 0}img{display:block;width:100%;height:auto;border-radius:8px;margin:16px 0}.media{display:grid;grid-template-columns:1fr 1.4fr;gap:24px;align-items:start}.media figure{margin:0}.media img{max-height:460px;object-fit:contain;background:#e9eef2}.small,figcaption{font-size:13px;color:#526777}.pass{color:#14784e}.fail{color:#aa352f}.note{border-left:4px solid #c98531;padding:12px 18px;background:#fff4df}a{color:#087bac}table{width:100%;border-collapse:collapse;background:white}td,th{padding:12px;border-bottom:1px solid #dbe3ea;text-align:left}article>img{margin:20px 0}@media(max-width:750px){main{padding:20px 12px}.media{grid-template-columns:1fr}article{padding:16px}table{font-size:13px}td,th{padding:8px}}</style>
<main><h1>Zabrudzenia, rysy i przecięcia ArUco</h1>
<p>Jedna plansza 80 × 80 cm z kodem 64 cm, kamera pionowo w dół, GPS z błędem 7 m. Uszkodzenia są stałe i poruszają się razem z planszą w scenie. Zasady detekcji, centrowania oraz lądowania pozostają takie same jak w próbach czystego wydruku.</p>
<p class="note">W próbach lądowania PASS wymaga rzeczywistego kontaktu podwozia z pokładem, błędu ≤20 cm i automatycznego rozbrojenia. Zawis albo zwykłe lądowanie obok planszy nie są zaliczeniem lądowania precyzyjnego. Osobne scenariusze wymuszonej utraty obrazu, jeśli występują w galerii, oceniają zatrzymanie. Nie każda uszkodzona plansza pozostanie czytelna.</p>
<p><a href="bench/index.html">Macierz odczytu: uszkodzenie × wysokość</a> · <a href="../centered-landing/index.html">Poprzednie loty z czystym kodem</a></p>
<table><thead><tr><th>Wydruk</th><th>Ruch platformy</th><th>Błąd przy kontakcie</th><th>Wynik</th></tr></thead><tbody>'''
    doc += ''.join(rows)+'</tbody></table>'+''.join(cards)
    doc += '<p>Gazebo/SITL i syntetyczne uszkodzenia powierzchni. Nie jest to pomiar odporności prawdziwego wydruku ani próba sprzętowa.</p></main></html>'
    (output/'index.html').write_text(doc, encoding='utf-8')
    (output/'summary.json').write_text(json.dumps({'sessions':entries,
        'scope':'Recorded Gazebo/SITL flights with fixed physical print damage; unchanged detector/controller'},
        indent=2, ensure_ascii=False), encoding='utf-8')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session', type=Path, action='append', required=True)
    parser.add_argument('--output', type=Path, default=ROOT/'evidence/damaged-landing')
    args = parser.parse_args(argv)
    output = args.output.resolve()
    if output != (ROOT/'evidence/damaged-landing').resolve():
        parser.error('This exporter writes only evidence/damaged-landing, preserving earlier galleries')
    output.mkdir(parents=True, exist_ok=True)
    entries = [export(path.resolve(strict=True), output) for path in args.session]
    gallery(entries, output)
    print(json.dumps({'gallery':str(output/'index.html'), 'trials':[
        {'session':e['session'], 'damage':e['board_damage']['profile'], 'status':e['status']} for e in entries]}, indent=2))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

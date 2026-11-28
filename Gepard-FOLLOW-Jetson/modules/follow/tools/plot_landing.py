#!/usr/bin/env python3
"""Export recorded landing evidence and a gallery; never command an aircraft.

Example (from modules/follow):
  .venv/bin/python tools/plot_landing.py --session test-results/RUN_A \
      --session test-results/RUN_B --output evidence/landing --gif

Success labels come only from completed result.json and its recorded checks.
Plots use the recorded trajectory. Camera GIFs use actual AVI frames and
simulation timestamps reconstructed from the matching vision CSV.
"""
from __future__ import annotations

import argparse
import bisect
import csv
import hashlib
import html
import json
import math
from pathlib import Path
import shutil
import sys
from urllib.parse import quote

ROOT = Path(__file__).resolve().parents[1]
LABELS = {'stationary': 'Platforma nieruchoma', 'moving': 'Platforma ruchoma',
          'loss': 'Utrata obrazu — zatrzymanie zniżania'}
COPY_NAMES = ('result.json', 'session.json', 'landing.toml', 'vision-config.toml',
              'vision-sim.toml', 'sitl-only.parm', 'landing-start.json',
              'landing-trajectory.csv', 'landing-vision.csv', 'landing.sdf',
              'landing-vision-status.json')


def number(value):
    try:
        v = float(value)
        return v if math.isfinite(v) else math.nan
    except (TypeError, ValueError, OverflowError):
        return math.nan


def digest(path):
    result = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024*1024), b''):
            result.update(block)
    return result.hexdigest()


def read_plot_rows(path, limit=12000):
    """Bound plot memory even when a session contains a much longer recording."""
    rows, stride, count, last = [], 1, 0, None
    with path.open(newline='', encoding='utf-8-sig') as stream:
        for i, raw in enumerate(csv.DictReader(stream)):
            last = {k: number(v) for k,v in raw.items()}
            count += 1
            if i % stride == 0:
                rows.append(last)
            if len(rows) >= limit:
                rows = rows[::2]
                stride *= 2
    if last is not None and (not rows or rows[-1] is not last):
        rows.append(last)
    return rows, count


def report_status(report):
    checks = report.get('checks')
    if report.get('passed') is False or report.get('error'):
        return 'FAIL'
    if report.get('passed') is True and isinstance(checks,dict) and checks and all(v is True for v in checks.values()):
        return 'PASS'
    return 'NIEPOTWIERDZONE'


def synchronized_physics(rows, max_gap_s=.15):
    """Compare bodies at one simulation instant, never at receipt time.

    Pose callbacks arrive independently. At 1 m/s an older aircraft sample can
    hide or create centimetres of apparent error against a newer deck sample.
    Missing stamps/brackets remain gaps in a plot; there is no truth fallback.
    """
    samples = {}
    for body in ('drone', 'pad'):
        series = {}
        for row in rows:
            stamp = row.get(f'{body}_t', math.nan)
            xyz = tuple(row.get(f'{body}_{axis}', math.nan) for axis in ('n', 'e', 'z'))
            if math.isfinite(stamp) and all(math.isfinite(v) for v in xyz):
                series[stamp] = xyz
        stamps = sorted(series)
        samples[body] = (stamps, [series[stamp] for stamp in stamps])

    def at(body, stamp):
        times, positions = samples[body]
        index = bisect.bisect_left(times, stamp)
        if index < len(times) and times[index] == stamp:
            return positions[index]
        if index == 0 or index == len(times) or times[index]-times[index-1] > max_gap_s:
            return None
        fraction = (stamp-times[index-1])/(times[index]-times[index-1])
        return tuple(a+fraction*(b-a) for a,b in zip(positions[index-1], positions[index]))

    result = []
    for row in rows:
        t = row.get('t', math.nan)
        drone, pad = (at(body,t) for body in ('drone','pad')) if math.isfinite(t) else (None,None)
        if drone is None or pad is None:
            result.append((math.nan, math.nan))
        else:
            result.append((math.hypot(drone[0]-pad[0],drone[1]-pad[1]),drone[2]-pad[2]-1.0))
    return result


def make_plot(rows, report, destination, label):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle

    if not rows:
        return False
    values = lambda key: [r.get(key,math.nan) for r in rows]
    t = values('t')
    if not any(math.isfinite(x) for x in t):
        return False
    status = report_status(report)
    blue, orange, green = '#087fbd', '#e18a16', '#138657'
    plt.rcParams.update({'font.size':10, 'axes.spines.top':False,
        'axes.spines.right':False, 'axes.titleweight':'bold', 'figure.facecolor':'#f5f7fa'})
    fig, axes = plt.subplots(2,2,figsize=(14,10),layout='constrained')
    fig.suptitle(f'{LABELS[label]}  |  {status}\nRzeczywiste pomiary z Gazebo i ArduCopter SITL',fontsize=17,fontweight='bold')
    xy, altitude, error, gps = axes.flat
    xy.plot(values('drone_e'),values('drone_n'),color=blue,lw=2,label='dron — fizyka Gazebo')
    xy.plot(values('pad_e'),values('pad_n'),color=orange,lw=2,label='platforma — fizyka Gazebo')
    first = rows[0]
    if all(math.isfinite(first.get(k,math.nan)) for k in ('pad_e','pad_n','drone_e','drone_n')):
        xy.add_patch(Rectangle((first['pad_e']-1.5,first['pad_n']-1.5),3,3,
            facecolor=orange,edgecolor=orange,alpha=.12,label='pokład 3×3 m na początku'))
        xy.scatter([first['drone_e']],[first['drone_n']],color=blue,s=60,marker='o',zorder=5,label='początek LAND')
    xy.scatter([rows[-1].get('drone_e')],[rows[-1].get('drone_n')],color=blue,s=70,marker='x',zorder=5,label='koniec zapisu')
    xy.set(title='Tor poziomy — bez korzystania z GPS do oceny błędu',xlabel='Wschód [m]',ylabel='Północ [m]')
    xy.set_aspect('equal',adjustable='datalim')
    xy.legend(fontsize=8,loc='best')

    aligned = synchronized_physics(rows)
    height = [point[1] for point in aligned]
    altitude.plot(t,height,color=blue,lw=1.8,label='środek drona nad pokładem')
    altitude.axhline(.195,color=green,lw=1,ls='--',label='podwozie na pokładzie ≈0,195 m')
    altitude.set(title='Zniżanie i fizyczne podparcie',xlabel='Czas od rozpoczęcia LAND [s symulacji]',ylabel='Wysokość [m]')
    altitude.legend(fontsize=8)

    physical_error = [point[0] for point in aligned]
    error.plot(t,physical_error,color=blue,lw=1.8,label='środek drona → środek planszy')
    error.axhline(.2,color=green,lw=1.2,ls='--',label='kryterium kontaktu: 0,20 m')
    error.set_yscale('symlog',linthresh=.1)
    error.set(title='Błąd poziomy — skala liniowa do 0,1 m, dalej log',xlabel='Czas od rozpoczęcia LAND [s symulacji]',ylabel='Błąd XY [m]')
    error.set_ylim(bottom=0)
    error.legend(fontsize=8)

    gps.plot(t,values('gps_error_n_m'),color=orange,lw=1.5,label='GPS: błąd N')
    gps.plot(t,values('gps_error_e_m'),color=orange,lw=1,ls=':',label='GPS: błąd E')
    fc_n = [r.get('fc_n',math.nan)-r.get('drone_n',math.nan) for r in rows]
    fc_e = [r.get('fc_e',math.nan)-r.get('drone_e',math.nan) for r in rows]
    if any(math.isfinite(v) for v in fc_n):
        gps.plot(t,fc_n,color=blue,lw=1.5,label='estymata FC: błąd N')
        gps.plot(t,fc_e,color=blue,lw=1,ls=':',label='estymata FC: błąd E')
    else:
        gps.text(.03,.08,'Brak zapisu pozycji FC — bez rekonstrukcji z GPS',transform=gps.transAxes,fontsize=9)
    gps.axhline(7,color='#64748b',lw=1,ls='--',label='zadany bias GPS +7 m N')
    gps.set(title='GPS i estymata autopilota względem fizycznej pozycji',xlabel='Czas od rozpoczęcia LAND [s symulacji]',ylabel='Błąd położenia [m]')
    gps.legend(fontsize=8,ncol=2)

    touchdown = number(report.get('touchdown_time_s'))
    fault = report.get('vision_fault',{})
    drop, duration = number(fault.get('drop_at_s')), number(fault.get('drop_duration_s'))
    for axis in axes.flat:
        axis.grid(True,alpha=.2)
    for axis in (altitude,error,gps):
        if math.isfinite(touchdown):
            axis.axvline(touchdown,color=green,lw=1.2,ls=':')
        if drop >= 0 and duration > 0:
            axis.axvspan(drop,min(drop+duration,max(t)),color='#64748b',alpha=.12)
    note = ('Linia pionowa: pierwszy kontakt. Szare pole: wyłączony obraz. '
            'Błąd XY i wysokość: pozycje wyrównane do wspólnego czasu; luki >0,15 s są pomijane.')
    fig.supxlabel(note+'\n'+destination.parent.name,fontsize=9,color='#475569')
    fig.savefig(destination,dpi=150,facecolor=fig.get_facecolor())
    plt.close(fig)
    return True


def camera_timestamps(csv_path):
    """Match run_landing_vision's SIM-time >=0.1 s video-write gate."""
    times, last = [], 0.
    with csv_path.open(newline='',encoding='utf-8-sig') as stream:
        for row in csv.DictReader(stream):
            t = number(row.get('sim_time_s'))
            if math.isfinite(t) and t-last >= .1:
                times.append(t)
                last = t
    return times


def make_camera_gif(session, destination, max_frames=60, timeline_label='LAND', show_modes=False):
    """Sequential AVI decode; retain at most 60 paletted 480×300 frames."""
    import cv2
    from PIL import Image

    movie, timestamps = session/'landing-camera.avi', session/'landing-vision.csv'
    if not movie.is_file() or not timestamps.is_file():
        return {'created':False,'reason':'Brak AVI lub CSV z czasami obrazu.'}
    times = camera_timestamps(timestamps)
    if len(times) < 2:
        return {'created':False,'reason':'Za mało zapisanych klatek do odtworzenia czasu symulacji.'}
    start_path = session/'landing-start.json'
    start = number(json.loads(start_path.read_text()).get('sim_time_s')) if start_path.is_file() else math.nan
    mode_times, mode_values = [], []
    if show_modes and (session/'landing-trajectory.csv').is_file():
        with (session/'landing-trajectory.csv').open(newline='') as stream:
            for row in csv.DictReader(stream):
                stamp, mode = number(row.get('t')), number(row.get('mode'))
                if math.isfinite(stamp) and math.isfinite(mode):
                    mode_times.append(stamp)
                    mode_values.append(int(mode))
    # Coarse phase gets 1/3 of frames, final 15 SIM seconds get 2/3.
    split = max(times[0],times[-1]-15)
    early = max_frames//3 if split>times[0] else 0
    requested = []
    for lo,hi,count in ((times[0],split,early),(split,times[-1],max_frames-early)):
        if count:
            requested.extend(lo+(hi-lo)*i/max(count-1,1) for i in range(count))
    wanted = {min(bisect.bisect_left(times,t),len(times)-1) for t in requested}
    capture = cv2.VideoCapture(str(movie))
    if not capture.isOpened():
        return {'created':False,'reason':'OpenCV nie może odczytać zapisanego AVI.'}
    frames, saved_times = [],[]
    decoded = 0
    try:
        while True:
            ok,frame = capture.read()
            if not ok:
                break
            index = decoded
            decoded += 1
            if index not in wanted or index >= len(times):
                continue
            frame = cv2.resize(frame,(480,300),interpolation=cv2.INTER_AREA)
            shown_time = times[index]-start if math.isfinite(start) else times[index]
            caption = f'{timeline_label} {shown_time:+.2f} s SIM' if math.isfinite(start) else f'{shown_time:.2f} s SIM'
            if show_modes and mode_times:
                mode_index = bisect.bisect_right(mode_times, shown_time)-1
                if mode_index >= 0 and shown_time <= mode_times[-1]:
                    label = {4:'GUIDED / CENTROWANIE',6:'RTL',9:'LAND',17:'BRAKE / ZAWIS'}.get(mode_values[mode_index], str(mode_values[mode_index]))
                    caption += f' | {label}'
            cv2.rectangle(frame,(0,258),(480,300),(20,28,36),-1)
            cv2.putText(frame,caption+' | skrot czasu',(10,277),cv2.FONT_HERSHEY_SIMPLEX,.48,(245,245,245),1,cv2.LINE_AA)
            cv2.putText(frame,'Wybrane klatki; nierowne odstepy czasu symulacji',(10,294),cv2.FONT_HERSHEY_SIMPLEX,.36,(190,205,220),1,cv2.LINE_AA)
            rgb = cv2.cvtColor(frame,cv2.COLOR_BGR2RGB)
            frames.append(Image.fromarray(rgb).convert('P',palette=Image.Palette.ADAPTIVE,colors=128))
            saved_times.append(times[index])
    finally:
        capture.release()
    if len(frames)<2:
        return {'created':False,'reason':'Nie udało się odczytać co najmniej dwóch wybranych klatek.'}
    # A truncated tail can follow process shutdown. More than one missing frame
    # makes timestamp alignment uncertain; do not publish a misleading GIF.
    if abs(decoded-len(times)) > 1:
        return {'created':False,'reason':'AVI i harmonogram klatek CSV nie są zgodne; GIF pominięty.',
                'decoded_frames':decoded,'expected_frames':len(times)}
    frames[0].save(destination,save_all=True,append_images=frames[1:],duration=120,loop=0,optimize=False)
    return {'created':True,'frames':len(frames),'decoded_frames':decoded,
            'size_px':[480,300],'display_frame_ms':120,'nonuniform_time_lapse':True,
            'source_sim_times_s':saved_times,
            'timestamp_source':'landing-vision.csv; recorded SIM >=0.1s frame-write gate',
            'camera_avi_sha256':digest(movie)}


def export_session(session, output, want_gif):
    session = session.resolve(strict=True)
    report_path = session/'result.json'
    if not report_path.is_file():
        raise ValueError(f'Sesja nie ma końcowego result.json: {session}')
    report = json.loads(report_path.read_text(encoding='utf-8'))
    label = 'loss' if report.get('expect_hold') else 'moving' if number(report.get('platform_speed_mps'))>0 else 'stationary'
    destination = output/label/session.name
    if destination.resolve()==session or destination.resolve().is_relative_to(session):
        raise ValueError('Katalog dowodów nie może znajdować się wewnątrz źródłowej sesji.')
    destination.mkdir(parents=True,exist_ok=True)
    files = {}
    for source in [session/name for name in COPY_NAMES]+sorted(session.glob('*.png')):
        if source.is_file() and not source.is_symlink():
            shutil.copy2(source,destination/source.name)
            files[source.name] = digest(source)
    rows,total_rows = read_plot_rows(session/'landing-trajectory.csv') if (session/'landing-trajectory.csv').is_file() else ([],0)
    figure = make_plot(rows,report,destination/'flight.png',label)
    animation = make_camera_gif(session,destination/'camera.gif') if want_gif else {'created':False,'reason':'GIF niezamówiony; użyj --gif.'}
    summary = {'label':label,'title':LABELS[label],'session':session.name,'source_session':str(session),
        'report_passed':report.get('passed'),'status':report_status(report),'checks':report.get('checks',{}),
        'failed_checks':report.get('failed_checks',[]),'error':report.get('error'),
        'source_rows':total_rows,'plot_rows':len(rows),'plot_downsampled':len(rows)<total_rows,
        'plot': 'flight.png' if figure else None,'animation':animation,
        'source_sha256':report.get('source_sha256',{}),'copied_files_sha256':files,
        'metrics':{key:report.get(key) for key in ('duration_s','coarse_approach_error_m','touchdown_error_m',
            'touchdown_time_s','touchdown_relative_horizontal_mps','touchdown_relative_vertical_mps',
            'measured_pad_east_mps','measured_pad_north_mps','mean_gps_bias_north_m','mean_gps_bias_east_m',
            'final_error_m','final_height_over_deck_m','final_contact_age_s','contacts','autodisarmed',
            'hold_height_span_m','hold_vertical_speed_mps')},
        'directory':destination.relative_to(output).as_posix()}
    (destination/'summary.json').write_text(json.dumps(summary,indent=2,ensure_ascii=False),encoding='utf-8')
    return summary


def write_gallery(summaries,output):
    def escape(value):
        return html.escape(str(value))
    def metric(value,unit='',scale=1):
        v = number(value)
        return f'{v*scale:.2f} {unit}'.strip() if math.isfinite(v) else 'brak pomiaru'
    cards=[]
    for entry in summaries:
        directory=quote(entry['directory'])
        status=entry['status']
        metrics=entry['metrics']
        details=''.join(f'<li>{escape(name)}: {"zaliczony" if value is True else "niezaliczony"}</li>' for name,value in entry['checks'].items())
        chart=f'<a href="{directory}/flight.png"><img src="{directory}/flight.png" alt="Wykres zapisanej próby lądowania"></a>' if entry['plot'] else '<p>Brak danych trajektorii do wykresu.</p>'
        if entry['animation'].get('created'):
            camera=f'<figure><img class="camera" src="{directory}/camera.gif" alt="Rzeczywiste klatki kamery z symulacji"><figcaption>Skrót rzeczywistego zapisu. Odstępy czasu symulacji są nierówne; odczytuj czas na klatkach.</figcaption></figure>'
        elif 'landing-view.png' in entry['copied_files_sha256']:
            camera=f'<figure><img class="camera" src="{directory}/landing-view.png" alt="Ostatni zapisany podgląd kamery"><figcaption>Ostatni zapisany podgląd kamery. {escape(entry["animation"].get("reason",""))}</figcaption></figure>'
        else:
            camera=f'<p>{escape(entry["animation"].get("reason","Brak podglądu kamery."))}</p>'
        cards.append(f'''<article><div class="heading"><h2>{escape(entry['title'])}</h2><strong class="status {status.lower()}">{status}</strong></div>
<p class="session">{escape(entry['session'])}</p>
<dl><div><dt>Początkowy błąd podejścia</dt><dd>{metric(metrics.get('coarse_approach_error_m'),'m')}</dd></div>
<div><dt>Błąd pierwszego kontaktu</dt><dd>{metric(metrics.get('touchdown_error_m'),'cm',100)}</dd></div>
<div><dt>Względna prędkość pozioma przy kontakcie</dt><dd>{metric(metrics.get('touchdown_relative_horizontal_mps'),'m/s')}</dd></div>
<div><dt>Zmierzony bias GPS na północ</dt><dd>{metric(metrics.get('mean_gps_bias_north_m'),'m')}</dd></div></dl>
{f'<p class="problem">{escape(entry["error"])}</p>' if entry['error'] else ''}
{chart}{camera}<details><summary>Warunki zaliczenia z raportu</summary><ul>{details or '<li>Brak zapisanych warunków — wynik niepotwierdzony.</li>'}</ul></details>
<p><a href="{directory}/result.json">Oryginalny wynik</a> · <a href="{directory}/summary.json">Metryki i SHA-256</a> · <a href="{directory}/landing-trajectory.csv">Trajektoria CSV</a> · <a href="{directory}/landing-vision.csv">Pomiary obrazu CSV</a></p></article>''')
    document='''<!doctype html><html lang="pl"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Gepard — dowody lądowania wizyjnego</title>
<style>body{margin:0;background:#edf2f7;color:#172b3c;font:16px/1.55 system-ui,sans-serif}main{max-width:1200px;margin:auto;padding:34px 24px}h1{font-size:34px;line-height:1.15;margin:0 0 14px}h2{margin:0;font-size:23px}p{max-width:1000px}article{background:white;padding:26px;margin:28px 0;border-radius:16px;box-shadow:0 5px 24px #1534480b}.heading{display:flex;justify-content:space-between;gap:16px;align-items:center}.session{font:13px monospace;color:#526777;overflow-wrap:anywhere}.status{padding:5px 12px;border-radius:8px;background:#e7edf3}.pass{color:#0b6943;background:#def4e8}.fail{color:#a52624;background:#fde8e7}dl{display:grid;grid-template-columns:repeat(4,1fr);gap:16px}dt{font-size:13px;color:#536978}dd{margin:5px 0;font-size:22px;font-weight:650}img{display:block;width:100%;height:auto;border-radius:10px}.camera{max-width:720px;margin:auto}figure{margin:24px 0}figcaption{font-size:13px;color:#536978;margin:10px auto;max-width:720px}a{color:#0879ac}details{padding:15px 0;border-top:1px solid #e1e8ef}summary{cursor:pointer}.problem{color:#a52624;font-weight:600}.note{border-left:4px solid #087fbd;padding:10px 18px;background:#e2edf4}@media(max-width:700px){main{padding:25px 14px}article{padding:18px}dl{grid-template-columns:repeat(2,1fr)}h1{font-size:28px}.heading{align-items:start}}</style>
<main><h1>Gepard: lądowanie z obrazu mimo błędu GPS</h1>
<p>Plansza ArUco 80×80 cm, kamera AR0234, fizyka Gazebo i ArduCopter SITL. Każda karta pochodzi z konkretnego zapisanego przebiegu. Eksporter nie steruje lotem i nie zmienia wyniku testu.</p>
<p class="note">PASS wymaga pozytywnego końcowego raportu oraz wszystkich zapisanych kontroli. Brak wyniku, kontaktu albo pomiaru nie jest zastępowany wartością idealną. Stały bias GPS 7 m oraz ruch do 1 m/s nie potwierdzają działania przy utracie fixu, gwałtownych skokach GPS ani na pojeździe jadącym 40 km/h.</p>'''+''.join(cards)+'''<p>Wysokość na wykresie dotyczy środka drona; przyziemienie podwozia następuje około 0,195 m nad pokładem. Szare obszary oznaczają celową utratę obrazu. <a href="summary.json">Zbiorczy indeks danych i źródeł</a></p></main></html>'''
    (output/'index.html').write_text(document,encoding='utf-8')
    (output/'summary.json').write_text(json.dumps({'sessions':summaries,
        'scope':'Recorded Gazebo/SITL precision landing; not hardware validation',
        'acceptance':'No recomputed PASS: completed report.passed and all report.checks must be true'},indent=2,ensure_ascii=False),encoding='utf-8')


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session',type=Path,action='append',required=True,help='completed session directory; repeat for more trials')
    parser.add_argument('--output',type=Path,default=ROOT/'evidence/landing')
    parser.add_argument('--gif',action='store_true',help='make a timestamped 60-frame camera time-lapse from each recorded AVI')
    args=parser.parse_args(argv)
    output=args.output.resolve()
    if output.is_relative_to((ROOT/'evidence/ar0234').resolve()):
        parser.error('Nie nadpisuj wcześniejszych dowodów AR0234; wybierz evidence/landing.')
    try:
        output.mkdir(parents=True,exist_ok=True)
        summaries=[export_session(s,output,args.gif) for s in args.session]
        write_gallery(summaries,output)
    except (OSError,ValueError,ImportError) as exc:
        print(f'Export failed: {exc}',file=sys.stderr)
        return 1
    print(json.dumps({'gallery':str(output/'index.html'),
        'sessions':[{'session':s['session'],'status':s['status'],'gif':s['animation'].get('created')} for s in summaries]},indent=2))
    return 0


if __name__=='__main__':
    raise SystemExit(main())

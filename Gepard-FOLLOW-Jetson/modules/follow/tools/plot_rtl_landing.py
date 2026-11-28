#!/usr/bin/env python3
"""Recorded RTL policy evidence: no flight commands, no recomputed success."""
import argparse
import csv
import html
import json
from pathlib import Path
import shutil

from plot_landing import digest, make_camera_gif, read_plot_rows, report_status, synchronized_physics

TITLES = {'visible':'Kod widoczny — podejście i reakcja na utratę',
          'late':'Kod wykryty dopiero podczas zniżania',
          'lost':'Zasłonięcie i ponowne odsłonięcie kamery',
          'absent':'Brak kodu przez cały powrót — zwykłe lądowanie'}
COLORS = {6:'#3b82f6',9:'#10a37f',17:'#dc8b22'}


def plot(rows, report, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle
    if not rows:
        return
    plt.rcParams.update({'font.size':10,'axes.spines.top':False,'axes.spines.right':False})
    fig, axes = plt.subplots(2,2,figsize=(13,9),layout='constrained')
    xy, altitude, mode, error = axes.flat
    t = [r['t'] for r in rows]
    xy.plot([r['drone_e'] for r in rows],[r['drone_n'] for r in rows],label='dron — fizyka',color='#167ab6')
    xy.plot([r['pad_e'] for r in rows],[r['pad_n'] for r in rows],label='pokład',color='#d38816')
    xy.scatter([0],[0],marker='x',s=70,label='rzeczywisty HOME')
    xy.add_patch(Rectangle((rows[0]['pad_e']-1.5,rows[0]['pad_n']-1.5),3,3,color='#d38816',alpha=.15))
    xy.set(xlabel='Wschód [m]',ylabel='Północ [m]',title='Powrót z 30 m od HOME')
    xy.set_aspect('equal',adjustable='datalim')
    xy.legend(fontsize=8)
    altitude.plot([r['drone_t'] for r in rows],[r['drone_z'] for r in rows],color='#167ab6')
    altitude.axhline(.195,ls='--',color='#777',label='kontakt podwozia z ziemią')
    if report['scenario']!='absent':
        altitude.axhline(1.195,ls=':',color='#d38816',label='kontakt podwozia z pokładem')
    altitude.set(xlabel='Czas od RTL [s symulacji]',ylabel='Wysokość środka drona nad ziemią [m]',title='Zniżanie / zatrzymanie zniżania')
    altitude.legend(fontsize=8)
    mode.step(t,[r['mode'] for r in rows],where='post',color='#172b3c',lw=2)
    mode.set(yticks=[6,9,17],yticklabels=['RTL','LAND precyzyjny','BRAKE / zawis'],ylim=(4,19),
             xlabel='Czas od RTL [s symulacji]',title='Tryb potwierdzony przez autopilota')
    segments=[]
    for r in rows:
        if not segments or segments[-1][2]!=r['mode']:
            segments.append([r['t'],r['t'],r['mode']])
        else:
            segments[-1][1]=r['t']
    for lo,hi,value in segments:
        for ax in (mode,altitude):
            ax.axvspan(lo,hi,color=COLORS.get(value,'#888'),alpha=.09)
    aligned=synchronized_physics(rows)
    error.plot(t,[x[0] for x in aligned],color='#167ab6')
    error.set(xlabel='Czas od RTL [s symulacji]',ylabel='Odległość pozioma do środka planszy [m]',
              title='Brak kodu może oznaczać lądowanie obok celu')
    for ax in axes.flat:
        ax.grid(alpha=.2)
    fig.suptitle(f"{TITLES[report['scenario']]} | {report_status(report)}\nJeden ArUco • kamera pionowo w dół • GPS +7 m • Gazebo/SITL",fontsize=15,fontweight='bold')
    fig.supxlabel('Rzeczywisty zapis symulacji. Przejęcie → LAND; utrata po przejęciu → zatrzaśnięty BRAKE; brak przejęcia → RTL do ziemi.',fontsize=9)
    fig.savefig(path,dpi=140,facecolor='#f5f7fa')
    plt.close(fig)


def export(session,output):
    report=json.loads((session/'result.json').read_text())
    dest=output/report['scenario']/session.name
    dest.mkdir(parents=True,exist_ok=True)
    files={}
    names=('result.json','session.json','landing.toml','vision-config.toml','sitl-only.parm',
           'landing-start.json','landing-confirmed.json','landing-trajectory.csv','landing-vision.csv','landing.sdf',
           'live-view.png')
    for source in [session/n for n in names]+list(session.glob('landing-*.png')):
        if source.is_file():
            shutil.copy2(source,dest/source.name)
            files[source.name]=digest(source)
    for source in (session/'logs').glob('landing_*.jsonl'):
        shutil.copy2(source,dest/source.name)
        files[source.name]=digest(source)
    rows,_=read_plot_rows(session/'landing-trajectory.csv')
    plot(rows,report,dest/'flight.png')
    animation=make_camera_gif(session,dest/'camera.gif',timeline_label='RTL',show_modes=True)
    summary={'session':session.name,'scenario':report['scenario'],'title':TITLES[report['scenario']],
             'status':report_status(report),'checks':report.get('checks',{}),'error':report.get('error'),
             'directory':dest.relative_to(output).as_posix(),'animation':animation,
             'source_sha256':report.get('source_sha256',{}),'copied_files_sha256':files}
    summary['metrics']={k:report.get(k) for k in ('platform_speed_mps','first_camera_detection_time_s',
        'first_acquired_time_s','first_land_confirmed_time_s','hold_confirmed_time_s',
        'hold_min_gear_clearance_m','hold_height_span_m','final_error_m','touchdown_time_s',
        'descent_before_first_seen_m','marker_reappeared_time_s','mode_sequence')}
    (dest/'summary.json').write_text(json.dumps(summary,indent=2,ensure_ascii=False),encoding='utf-8')
    return summary


def gallery(summaries,output):
    cards=[]
    for s in summaries:
        d=s['directory']
        metrics=s.get('metrics',{})
        def measured(key,scale=1):
            value=metrics.get(key)
            return f'{value*scale:.2f}' if isinstance(value,(float,int)) else '—'
        if s['scenario']=='absent':
            outcome=f'Zwykłe lądowanie: kontakt w {measured("touchdown_time_s")} s; odległość od planszy po zatrzymaniu {measured("final_error_m")} m.'
        else:
            outcome=(f'LAND potwierdzony w {measured("first_land_confirmed_time_s")} s; '
                f'BRAKE w {measured("hold_confirmed_time_s")} s. '
                f'Minimalny prześwit podwozia podczas końcowych 5 s zawisu: {measured("hold_min_gear_clearance_m")} m; '
                f'rozpiętość wysokości w tym czasie: {measured("hold_height_span_m",100)} cm.')
        speed=metrics.get('platform_speed_mps',0) or 0
        checks=''.join(f'<li>{html.escape(k)}: {"PASS" if v else "FAIL"}</li>' for k,v in s['checks'].items())
        camera=f'<img class="camera" src="{d}/camera.gif" alt="Skrót zapisu kamery">' if s['animation'].get('created') else '<p>Brak poprawnie zsynchronizowanego skrótu kamery.</p>'
        cards.append(f'<article><h2>{html.escape(s["title"])} — {s["status"]}</h2><p>{s["session"]} · pokład {speed:g} m/s</p><p>{outcome}</p>'
            f'<img src="{d}/flight.png" alt="Tor lotu, wysokość i potwierdzone tryby">{camera}'
            f'<p>Skrót czasu z rzeczywistych klatek; odstępy czasu są nierówne.</p>'
            f'<details><summary>Kontrole wyniku</summary><ul>{checks}</ul></details>'
            f'<a href="{d}/result.json">Pełny wynik</a> · <a href="{d}/summary.json">Źródła i SHA-256</a></article>')
    page='''<!doctype html><html lang="pl"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Gepard: RTL i ArUco</title>
<style>body{font:16px/1.55 system-ui;margin:0;background:#eef2f6;color:#172b3c}main{max-width:1100px;margin:auto;padding:28px}article{background:white;padding:24px;border-radius:14px;margin:24px 0}img{width:100%;height:auto;display:block}.camera{max-width:720px;margin:24px auto}h1{line-height:1.2}details{margin:18px 0}a{color:#087fbd}</style><main><h1>RTL → lądowanie z jednego ArUco</h1>
<p>Kamera pionowo w dół. Pierwszy poprawny kod w środkowych 50% obrazu przełącza RTL na LAND. Po przejęciu pomiary są przyjmowane także poza tą częścią kadru. Utrata świeżego pomiaru na ponad 0,5 s zatrzaskuje BRAKE; ponowne wykrycie nie wznawia zniżania. Brak przejęcia pozwala na zwykłe lądowanie z RTL.</p>
<p>Duży kod może wypaść z kadru blisko pokładu. Ten przypadek ma kończyć się zawisem, bez wyjątku pozwalającego lądować po utracie. Wyniki dotyczą symulatora Gazebo/SITL.</p>'''+''.join(cards)+'</main></html>'
    (output/'index.html').write_text(page,encoding='utf-8')
    (output/'summary.json').write_text(json.dumps({'sessions':summaries},indent=2,ensure_ascii=False),encoding='utf-8')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session',type=Path,action='append',required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=True)
    summaries=[export(s,args.output) for s in args.session]
    gallery(summaries,args.output)
    print(json.dumps([{'session':s['session'],'status':s['status'],'gif':s['animation'].get('created')} for s in summaries],indent=2))

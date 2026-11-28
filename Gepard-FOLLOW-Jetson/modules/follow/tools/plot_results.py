#!/usr/bin/env python3
"""Render measured SITL CSVs; matplotlib is an optional development dependency."""
import csv
import html
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import MaxNLocator

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from sim_target import hard_brake_event_s, state_at

OUT = ROOT / "evidence" / "plots"
TARGET, DRONE, BAD, INK = "#19878b", "#df6e26", "#ca3548", "#172c41"
plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 11,
    "axes.spines.top": False, "axes.spines.right": False,
    "axes.labelcolor": INK, "text.color": INK, "axes.edgecolor": "#bdc8d2",
    "xtick.color": "#536575", "ytick.color": "#536575", "axes.titleweight": "bold",
    "figure.facecolor": "#f6f8fb", "axes.facecolor": "#ffffff",
    "grid.color": "#e5eaf0", "axes.grid": True, "grid.linewidth": .7,
    "savefig.facecolor": "#f6f8fb", "svg.fonttype": "none"})


def find(scenario, speed=3, distance=2):
    choices = []
    paths = list((ROOT / "test-results").glob("*/result.json")) + list((ROOT / "evidence/runs").glob("*/result.json"))
    for path in paths:
        data = json.loads(path.read_text())
        if (data["scenario"] == scenario and data["speed_mps"] == speed
                and data.get("distance_m", 2) == distance
                and (path.parent / "trajectory.csv").exists()
                and "min_altitude_m" in data):
            choices.append((path, data))
    if not choices:
        raise RuntimeError(f"Missing measured result: {scenario}, {speed} m/s, {distance} m")
    path, report = max(choices, key=lambda pair: pair[0].parent.name)
    with (path.parent / "trajectory.csv").open() as stream:
        rows = [{key: float(value) for key, value in row.items()} for row in csv.DictReader(stream)]
    report["run_id"] = path.parent.name
    return report, rows


def save(fig, name):
    OUT.mkdir(parents=True, exist_ok=True)
    fig.savefig(OUT / (name + ".png"), dpi=150)
    fig.savefig(OUT / (name + ".svg"))
    plt.close(fig)


def style_time(ax):
    ax.axvline(0, color="#617385", ls=":", lw=1.3)
    ax.xaxis.set_major_locator(MaxNLocator(integer=True, nbins=7))
    ax.set_xlim(-3, 7)


def braking():
    fig, axes = plt.subplots(2, 2, figsize=(13.5, 8.5), sharex=True)
    fig.subplots_adjust(left=.07, right=.98, top=.80, bottom=.13, hspace=.28, wspace=.18)
    fig.suptitle("Hamowanie z 10 m/s: znaczenie odstępu", x=.07, y=.965, ha="left", fontsize=23, weight="bold")
    fig.text(.07, .91, "Cel hamuje z 6 m/s². Poniżej rzeczywista telemetria ArduCopter SITL 4.7.1.", fontsize=12)
    summary = []
    for col, distance in enumerate((2, 10)):
        report, rows = find("hard_brake", 10, distance)
        event = hard_brake_event_s(10)
        t = [row["t"] - event for row in rows]
        speed = [row["speed"] for row in rows]
        target_speed = [state_at(row["t"], "hard_brake", 10).vn_mps for row in rows]
        gap = [row["target_n"] - row["north"] for row in rows]
        min_gap = min(gap)
        verdict = "ZALICZONY" if report["passed"] else "NIEZALICZONY"
        axes[0, col].set_title(f"Zadany odstęp {distance} m  ·  {verdict}", color=TARGET if report["passed"] else BAD, pad=16)
        axes[0, col].plot(t, target_speed, color=TARGET, lw=2, ls="--", label="Cel")
        axes[0, col].plot(t, speed, color=DRONE, lw=2.2, label="Dron")
        axes[0, col].set_ylim(-.3, 11.5)
        axes[0, col].legend(loc="upper right", frameon=False)
        axes[0, col].set_ylabel("Prędkość [m/s]")
        axes[1, col].plot(t, gap, color=DRONE, lw=2.3)
        axes[1, col].axhline(distance, color="#99a8b7", ls="--", lw=1, label="Zadany odstęp")
        axes[1, col].axhline(0, color=BAD, lw=1.2)
        axes[1, col].fill_between(t, gap, 0, where=[v < 0 for v in gap], color=BAD, alpha=.18)
        axes[1, col].set_ylim(-7, 12)
        axes[1, col].set_ylabel("Odstęp poziomy [m]")
        axes[1, col].set_xlabel("Czas od początku hamowania celu [s]")
        axes[1, col].text(.97, .08,
            f"Najmniejszy odstęp: {min_gap:.2f} m\nReakcja*: {report['brake_response_s']:.2f} s",
            transform=axes[1, col].transAxes, ha="right", fontsize=11, weight="bold",
            color=TARGET if min_gap >= 0 else BAD,
            bbox=dict(facecolor="white", edgecolor="none", alpha=.9, pad=6))
        for ax in axes[:, col]:
            style_time(ax)
        summary.append({"distance_m": distance, "min_gap_m": min_gap,
                        "run_id": report["run_id"], "passed": report["passed"]})
    fig.text(.07, .055, "Ujemny odstęp = dron przed celem. Dron pozostaje około 8 m nad ziemią; wykres pokazuje rzut poziomy.", fontsize=10)
    fig.text(.07, .026, "* Reakcja: spadek prędkości o ponad 0,5 m/s. Drugi wzrost prędkości to powrót do offsetu. Próby SITL, bez kamery i sprzętu.", fontsize=9, color="#536575")
    save(fig, "01_hamowanie")
    return summary


def failsafes():
    cases = [("loss100", "Brak obserwacji przez 100 ms"), ("loss500", "Brak obserwacji przez 500 ms"),
             ("process_crash", "Nagłe zamknięcie procesu FOLLOW"), ("link_loss", "Przerwanie łącza MAVLink")]
    fig, axes = plt.subplots(2, 2, figsize=(13.5, 8.3), sharex=True, sharey=True)
    fig.subplots_adjust(left=.07, right=.98, top=.80, bottom=.13, hspace=.38, wspace=.18)
    fig.suptitle("Co robi dron po utracie danych?", x=.07, y=.965, ha="left", fontsize=23, weight="bold")
    fig.text(.07, .91, "Cel nadal jedzie 3 m/s. Dane z czterech oddzielnych lotów SITL, wysokość około 8 m.", fontsize=12)
    summary = []
    for ax, (case, label) in zip(axes.flat, cases):
        report, rows = find(case)
        t = [row["t"] - 5 for row in rows]
        ax.plot(t, [3] * len(t), color=TARGET, ls="--", lw=1.8, label="Cel")
        ax.plot(t, [row["speed"] for row in rows], color=DRONE, lw=2.3, label="Dron")
        ax.set_title(label, loc="left", pad=12)
        ax.set_ylim(-.15, 3.65)
        ax.set_ylabel("Prędkość [m/s]")
        ax.set_xlabel("Czas od zakłócenia [s]")
        style_time(ax)
        ax.set_xlim(-1.5, 7)
        ax.tick_params(labelbottom=True)
        if case == "loss100":
            ax.axvspan(0, .1, color="#617385", alpha=.2)
            note = "Kontynuuje FOLLOW"
        elif case == "loss500":
            ax.axvspan(0, .5, color="#617385", alpha=.15)
            note = f"LOITER po {report['hold_latency_s']:.2f} s\nPowrót danych nie wznawia lotu"
        else:
            note = "Zatrzymanie przez timeout FC\nTryb nadal FOLLOW; brak ruchomego celu"
        ax.text(.97, .1, note, transform=ax.transAxes, ha="right", va="bottom", fontsize=10,
                bbox=dict(facecolor="white", edgecolor="none", alpha=.93, pad=6))
        summary.append({"scenario": case, "run_id": report["run_id"], "passed": report["passed"]})
    axes[0, 0].legend(loc="lower left", frameon=False)
    fig.text(.07, .052, "Linia pionowa: początek zakłócenia. Limit wieku obserwacji: 0,3 s. Timeout celu w FC: 0,5 s.", fontsize=10)
    fig.text(.07, .026, "To test publikatora i kontrolera. Zanik obserwacji jest symulowany; nie testuje rozpoznawania obiektu na obrazie.", fontsize=9, color="#536575")
    save(fig, "02_utrata_danych")
    return summary


def turns():
    fig, axes = plt.subplots(1, 2, figsize=(13.5, 7.8))
    fig.subplots_adjust(left=.07, right=.98, top=.79, bottom=.15, wspace=.22)
    fig.suptitle("Śledzenie na zakrętach", x=.07, y=.965, ha="left", fontsize=23, weight="bold")
    fig.text(.07, .91, "Widok z góry · cel 3 m/s · zadany odstęp 2 m względem kierunku celu · wysokość drona 8 m", fontsize=12)
    summary = []
    for ax, case, label in zip(axes, ("turn90", "uturn"), ("Zakręt 90°", "Zawracanie 180°")):
        report, rows = find(case)
        ax.plot([r["target_e"] for r in rows], [r["target_n"] for r in rows], color=TARGET, lw=2, ls="--", label="Tor celu")
        ax.plot([r["east"] for r in rows], [r["north"] for r in rows], color=DRONE, lw=2.3, label="Tor drona")
        ax.scatter(rows[0]["east"], rows[0]["north"], color=DRONE, s=45, zorder=5)
        ax.annotate("start drona", (rows[0]["east"], rows[0]["north"]), xytext=(9, 5), textcoords="offset points", fontsize=9)
        ax.scatter(rows[-1]["east"], rows[-1]["north"], color=DRONE, marker="s", s=45, zorder=5)
        ax.set_title(f"{label}  ·  błąd końcowy {report['final_error_m']:.2f} m", loc="left", pad=14)
        ax.set_xlabel("Wschód [m]")
        ax.set_ylabel("Północ [m]")
        ax.set_aspect("equal", adjustable="datalim")
        ax.legend(frameon=False, loc="best")
        summary.append({"scenario": case, "run_id": report["run_id"], "passed": report["passed"]})
    fig.text(.07, .07, "Dron śledzi punkt przesunięty za celem, dlatego linie nie powinny pokrywać się idealnie.", fontsize=10)
    fig.text(.07, .033, "Rzut poziomy z telemetrii. Błąd liczony względem zadanego offsetu; dane syntetycznego celu, bez przetwarzania obrazu.", fontsize=9, color="#536575")
    save(fig, "03_zakrety")
    return summary


def main():
    summary = {"braking": braking(), "failsafes": failsafes(), "turns": turns()}
    (OUT / "plot_sources.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    sections = [("01_hamowanie", "Hamowanie i odstęp"), ("02_utrata_danych", "Utrata danych i awaria procesu"), ("03_zakrety", "Zakręty")]
    body = "".join(f'<section><h2>{html.escape(title)}</h2><img src="{name}.svg" alt="{html.escape(title)}"><p><a href="{name}.png">PNG</a> · <a href="{name}.svg">SVG</a></p></section>' for name, title in sections)
    page = '<!doctype html><html lang="pl"><meta charset="utf-8"><meta name="viewport" content="width=device-width"><title>Gepard FOLLOW — wyniki SITL</title><style>body{margin:0;background:#eef2f7;color:#172c41;font:17px system-ui}main{max-width:1280px;margin:40px auto;padding:0 24px}h1{font-size:36px}p{line-height:1.6}section{background:#fff;border-radius:14px;padding:20px;margin:30px 0}img{width:100%;height:auto}a{color:#19878b}</style><main><h1>Gepard FOLLOW · testy SITL</h1><p>Wykresy z zapisanych lotów symulatora. Próba 10 m/s z odstępem 2 m pozostaje niezaliczona. Profil 10 m daje większy zapas przy tym samym hamowaniu. To etap 1: bez kamery, Gazebo i sprzętu.</p>' + body + '<p><a href="../sitl_results.json">Wyniki i metryki prób</a> · <a href="plot_sources.json">Źródła wykresów</a></p></main></html>'
    (OUT / "index.html").write_text(page, encoding="utf-8")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()

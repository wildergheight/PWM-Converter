#!/usr/bin/env python3
"""Summarize and plot a cart flash log (the CSV from dump_log.py).

Usage:
    python analyze_log.py cartlog.csv [--setpoint 1.5] [--deadband 0.15]
                          [--turn-enter 0.30] [--wide 0.8] [--min-s 3]

Prints one summary block per AUTO session and writes <csv-stem>_s<N>.png.
A new session starts at a reboot (t_ms goes backwards), a >1 s hole in the
log (the cart left AUTO), or an auto_enter event row.
Needs: pandas, numpy, matplotlib.
"""
import argparse
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

EVENTS = {1: "auto enter", 2: "-> torque", 3: "-> LVC", 10: "brake: remote lost",
          11: "brake: button", 12: "brake: UWB stale", 13: "brake: UWB invalid",
          14: "brake: bearing lost"}

ap = argparse.ArgumentParser()
ap.add_argument("csv")
ap.add_argument("--setpoint", type=float, default=1.5)
ap.add_argument("--deadband", type=float, default=0.15)
ap.add_argument("--turn-enter", type=float, default=0.30)
ap.add_argument("--wide", type=float, default=0.8)
ap.add_argument("--min-s", type=float, default=3.0, help="skip sessions shorter than this")
ap.add_argument("--gap-ms", type=float, default=300, help="UWB gap counted as a dropout")
args = ap.parse_args()

df = pd.read_csv(args.csv, comment="#")
dt = df.t_ms.diff()
df["session"] = ((dt < 0) | (dt > 1000) | (df.event == 1)).cumsum()
# err is recomputed from dist: the logged dErr is 0 whenever the cart is
# closer than the setpoint (the controller resets itself there).
df["err"] = df.dist_m - args.setpoint


def packet_gaps(s):
    """Peak packet age just before each new packet arrives = the gap length (ms)."""
    a = s.age_ms.values
    return np.array([a[i] for i in range(1, len(a) - 1) if a[i + 1] < a[i] and a[i] >= args.gap_ms])


for sid, s in df.groupby("session"):
    s = s.copy()
    s["t"] = (s.t_ms - s.t_ms.iloc[0]) / 1000.0
    dur = s.t.iloc[-1]
    if dur < args.min_s:
        continue

    new_pkts = int((s.age_ms.diff() < 0).sum())
    gaps = packet_gaps(s)
    moving = s[(s.vR.abs() + s.vL.abs()) > 0.05]
    print(f"\n=== session {sid}  ({dur:.0f} s, {len(s)} rows, boot-time t0={s.t_ms.iloc[0]/1000:.0f} s) ===")
    print(f"UWB      ~{new_pkts / dur:.1f} pkt/s | gaps >{args.gap_ms:.0f} ms: {len(gaps)}"
          + (f" (max {gaps.max():.0f} ms, {100*len(gaps)/max(new_pkts,1):.1f}% of packets)" if len(gaps) else ""))
    print(f"distance mean {s.dist_m.mean():.2f} m | err vs setpoint: mean {s.err.mean():+.2f}, "
          f"|err|>deadband {100*(s.err.abs() > args.deadband).mean():.0f}% of time")
    print(f"bearing  raw std {s.brg_raw_rad.std():.3f} rad ({np.degrees(s.brg_raw_rad.std()):.1f} deg) | "
          f"invalid {100*(s.brg_valid == 0).mean():.1f}% | wide {100*s.wide.mean():.1f}% | "
          f"turning L {100*(s.turn == 1).mean():.1f}% R {100*(s.turn == 2).mean():.1f}%")
    print(f"drive    moving {100*len(moving)/len(s):.0f}% of time | peak wheel cmd "
          f"{max(s.vR.abs().max(), s.vL.abs().max()):.2f} rps | v_fwd max {s.v_fwd.max():.2f}")
    ev = s[s.event > 0]
    for _, r in ev.iterrows():
        print(f"  event @ {(r.t_ms - s.t_ms.iloc[0]) / 1000:7.1f} s : {EVENTS.get(int(r.event), r.event)}"
              f"  (dist {r.dist_m:.2f} m, brg {r.brg_raw_rad:+.2f}, pkt age {r.age_ms:.0f} ms)")

    # ---- plot ----
    fig, ax = plt.subplots(5, 1, figsize=(13, 11), sharex=True,
                           gridspec_kw={"height_ratios": [2, 2, 2, 1.3, 0.6]})
    t = s.t

    ax[0].plot(t, s.dist_m, lw=1, label="distance")
    ax[0].axhline(args.setpoint, color="g", ls="--", lw=1, label="setpoint")
    ax[0].axhspan(args.setpoint - args.deadband, args.setpoint + args.deadband, color="g", alpha=0.10)
    ax[0].set_ylabel("distance (m)"); ax[0].legend(loc="upper right", ncol=2, fontsize=8)

    ax[1].plot(t, s.brg_raw_rad, ".", ms=3, color="0.6", label="raw")
    ax[1].plot(t, s.brg_filt_rad, lw=1.2, label="filtered")
    for lim, c in ((args.turn_enter, "orange"), (args.wide, "red")):
        ax[1].axhline(lim, color=c, ls=":", lw=1); ax[1].axhline(-lim, color=c, ls=":", lw=1)
    for state, c in ((1, "tab:blue"), (2, "tab:red")):
        ax[1].fill_between(t, -1.6, 1.6, where=(s.turn == state), color=c, alpha=0.12, step="post")
    bad = s[s.brg_valid == 0]
    ax[1].plot(bad.t, np.zeros(len(bad)), "kx", ms=4, label="bearing invalid")
    ax[1].set_ylim(-1.6, 1.6)
    ax[1].set_ylabel("bearing (rad)\nblue=turn L, red=turn R"); ax[1].legend(loc="upper right", ncol=3, fontsize=8)

    ax[2].plot(t, s.vL, lw=1, label="vL"); ax[2].plot(t, -s.vR, lw=1, label="vR (sign flipped)")
    ax[2].plot(t, s.v_fwd, "k--", lw=1, label="v_fwd")
    ax[2].set_ylabel("wheel cmd (rps)"); ax[2].legend(loc="upper right", ncol=3, fontsize=8)

    ax[3].plot(t, s.age_ms, lw=0.8, color="tab:purple")
    ax[3].axhline(args.gap_ms, color="orange", ls=":", lw=1); ax[3].axhline(1000, color="red", ls=":", lw=1)
    ax[3].set_ylabel("UWB packet age (ms)"); ax[3].set_yscale("symlog", linthresh=100)

    ax[4].fill_between(t, 0, 1, where=(s.cautious == 1), step="post", color="tab:orange", label="cautious")
    ax[4].set_yticks([]); ax[4].set_ylabel("caution"); ax[4].set_xlabel("time in session (s)")

    for _, r in ev.iterrows():
        x = (r.t_ms - s.t_ms.iloc[0]) / 1000
        for a_ in ax:
            a_.axvline(x, color="k", lw=0.8, alpha=0.5)
        ax[0].text(x, ax[0].get_ylim()[1], " " + EVENTS.get(int(r.event), str(r.event)),
                   rotation=90, va="top", ha="right", fontsize=7)

    fig.suptitle(f"{args.csv} — session {sid}", y=0.995)
    fig.tight_layout()
    out = f"{args.csv.rsplit('.', 1)[0]}_s{sid}.png"
    fig.savefig(out, dpi=110)
    plt.close(fig)
    print(f"  plot -> {out}")
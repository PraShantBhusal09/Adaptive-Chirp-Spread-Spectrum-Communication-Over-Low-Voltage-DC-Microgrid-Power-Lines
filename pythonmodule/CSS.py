#!/usr/bin/env python3
import argparse
import os
import threading
import time

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

SF, M = 7, 128
BW, F0 = 10e3, 10e3
DAC_FS = 100e3
SPS = int(DAC_FS * M / BW)
SHIFT = int(DAC_FS / BW)
SYM_T = M / BW
N_PRE, N_SYNC, N_PAY = 8, 2, 7
N_SYM = N_PRE + N_SYNC + N_PAY
FRAME_MS = N_SYM * SYM_T * 1e3
MATCH_WINDOW_S = 2.0

TX_COLS = 3 + N_SYM
RX_COLS = 5 + N_PAY


def record(tx_port, rx_port, baud, duration, out):
    import serial

    try:
        s_tx = serial.Serial(tx_port, baud, timeout=0.5)
        s_rx = serial.Serial(rx_port, baud, timeout=0.5)
    except Exception as e:
        raise SystemExit(f"Cannot open serial ports: {e}\n"
                         "Close Arduino Serial Monitor / other terminals first.")

    tx_frames, tx_samples, rx_frames = [], [], []
    stop = threading.Event()
    t0 = time.time()

    def tx_reader():
        while not stop.is_set():
            line = s_tx.readline().decode(errors="ignore").strip()
            t = time.time() - t0
            if line.startswith("TX,"):
                f = line.split(",")
                if len(f) == TX_COLS:
                    try:
                        tx_frames.append([t, int(f[1]), int(f[2])] + [int(v) for v in f[3:]])
                    except ValueError:
                        pass
            elif line.isdigit():
                tx_samples.append([t, int(line)])

    def rx_reader():
        while not stop.is_set():
            line = s_rx.readline().decode(errors="ignore").strip()
            t = time.time() - t0
            if line.startswith("FRAME,"):
                f = line.split(",")
                if len(f) == 9 + N_PAY:
                    try:
                        rx_frames.append([t, int(f[2]), int(f[4]), int(f[5]), float(f[8])]
                                         + [int(v) for v in f[9:]])
                    except ValueError:
                        pass

    threads = [
        threading.Thread(target=tx_reader, daemon=True),
        threading.Thread(target=rx_reader, daemon=True)
    ]

    for th in threads:
        th.start()

    print(f"Recording {duration:.0f} s (Ctrl+C to stop early) ...")

    try:
        while time.time() - t0 < duration:
            time.sleep(1.0)
            print(f"\r  t = {time.time() - t0:6.0f} s   TX frames {len(tx_frames):5d}   "
                  f"RX frames {len(rx_frames):5d}", end="", flush=True)
    except KeyboardInterrupt:
        pass

    print()
    stop.set()

    for th in threads:
        th.join(timeout=1.5)

    s_tx.close()
    s_rx.close()

    os.makedirs(out, exist_ok=True)

    save(
        os.path.join(out, "tx_frames.csv"),
        tx_frames,
        TX_COLS,
        "t_s,seq,power_mW," + ",".join(f"s{i}" for i in range(N_SYM))
    )

    save(
        os.path.join(out, "tx_samples.csv"),
        tx_samples,
        2,
        "t_s,power_mW"
    )

    save(
        os.path.join(out, "rx_frames.csv"),
        rx_frames,
        RX_COLS,
        "t_s,crc_ok,seq,power_mW,snr_dB," + ",".join(f"s{i}" for i in range(N_PAY))
    )


def save(path, rows, ncols, header):
    arr = np.array(rows, dtype=float).reshape(-1, ncols)
    np.savetxt(path, arr, delimiter=",", header=header, comments="", fmt="%.6g")


def load(path, ncols):
    try:
        arr = np.loadtxt(path, delimiter=",", skiprows=1, ndmin=2)
    except Exception:
        return np.empty((0, ncols))

    return arr.reshape(-1, ncols) if arr.size else np.empty((0, ncols))


def match(tx, rx):
    used, pairs = set(), []

    for j in range(len(rx)):
        if rx[j, 1] != 1:
            continue

        cand = [
            i for i in range(len(tx))
            if i not in used
            and int(tx[i, 1]) == int(rx[j, 2])
            and -0.1 <= rx[j, 0] - tx[i, 0] <= MATCH_WINDOW_S
        ]

        if cand:
            i = max(cand, key=lambda k: tx[k, 0])
            used.add(i)
            pairs.append((i, j))

    return pairs


def analyse(tx, rx, smp, out):
    t_end = max([a[:, 0].max() for a in (tx, rx, smp) if len(a)] + [0.0])

    pairs = match(tx, rx)

    sent = [i for i in range(len(tx)) if tx[i, 0] <= t_end - MATCH_WINDOW_S]
    sent_set = set(sent)

    delivered = [(i, j) for i, j in pairs if i in sent_set]
    delivered_tx = {i for i, _ in delivered}
    lost = [i for i in sent if i not in delivered_tx]

    pdr = 100.0 * len(delivered) / max(len(sent), 1)
    undetected = sum(int(tx[i, 2]) != int(rx[j, 3]) for i, j in delivered)
    crc_fail = int((rx[:, 1] == 0).sum()) if len(rx) else 0

    snr = rx[rx[:, 1] == 1, 4] if len(rx) else np.array([])
    lat = [rx[j, 0] - tx[i, 0] for i, j in delivered]

    lines = [
        f"Recording length              : {t_end:.1f} s",
        f"Frames sent (evaluated)       : {len(sent)}",
        f"Frames delivered (CRC OK)     : {len(delivered)}",
        f"Packet delivery ratio         : {pdr:.2f} %",
        f"Frame error ratio             : {100 - pdr:.2f} %",
        f"CRC failures at receiver      : {crc_fail}",
        f"Undetected power errors       : {undetected}",
        f"SNR mean / min / std          : "
        + (f"{snr.mean():.1f} / {snr.min():.1f} / {snr.std():.1f} dB"
           if len(snr) else "n/a"),
        f"Latency (Tx print -> Rx frame): "
        + (f"{np.mean(lat) * 1e3:.0f} ms (std {np.std(lat) * 1e3:.0f} ms)"
           if lat else "n/a"),
    ]

    text = "\n".join(lines)
    print("\n" + text)

    with open(os.path.join(out, "metrics.txt"), "w") as fh:
        fh.write(text + "\n")

    return dict(t_end=t_end, lost=lost)


def style():
    plt.rcParams.update({
        "font.family": "serif",
        "font.serif": ["Times New Roman", "DejaVu Serif"],
        "mathtext.fontset": "stix",
        "font.size": 8,
        "axes.labelsize": 8,
        "axes.linewidth": 0.6,
        "xtick.labelsize": 7,
        "ytick.labelsize": 7,
        "legend.fontsize": 7,
        "xtick.direction": "in",
        "ytick.direction": "in",
        "xtick.top": True,
        "ytick.right": True,
        "lines.linewidth": 0.8,
        "pdf.fonttype": 42,
        "ps.fonttype": 42,
    })


def panel_label(ax, text):
    ax.text(-0.17, 1.03, text, transform=ax.transAxes,
            fontsize=9, fontweight="bold")


def frame_waveform(sym):
    n = np.arange(SPS)
    t = n / DAC_FS
    phase = 2 * np.pi * (F0 * t + 0.5 * (BW / SYM_T) * t * t)
    base = 1.65 + 1.2 * np.sin(phase)

    return np.concatenate([
        np.roll(base, -int(s) * SHIFT) for s in sym
    ])


def fig_tx(tx, smp, out):
    if not len(tx):
        print("No TX frames recorded - Fig. A skipped.")
        return

    sym = tx[0, 3:3 + N_SYM].astype(int)
    w = frame_waveform(sym)

    fig = plt.figure(figsize=(3.5, 4.6))

    gs = fig.add_gridspec(
        2, 2,
        width_ratios=[1, 0.04],
        height_ratios=[1.25, 1],
        wspace=0.05,
        hspace=0.50
    )

    a = fig.add_subplot(gs[0, 0])
    cax = fig.add_subplot(gs[0, 1])
    b = fig.add_subplot(gs[1, 0])

    _, _, _, im = a.specgram(
        w - w.mean(),
        NFFT=256,
        Fs=DAC_FS / 1e3,
        noverlap=224,
        cmap="Greys"
    )

    vmax = float(np.max(im.get_array()))
    im.set_clim(vmax - 45, vmax)

    a.set_xlim(0, FRAME_MS)
    a.set_ylim(8, 22)
    a.set_xlabel("Time (ms)")
    a.set_ylabel("Frequency (kHz)")

    cb = fig.colorbar(im, cax=cax)
    cb.set_label("PSD (dB)")
    cb.ax.tick_params(labelsize=6)

    edges = [
        N_PRE * SYM_T * 1e3,
        (N_PRE + N_SYNC) * SYM_T * 1e3
    ]

    for x in edges:
        a.axvline(x, color="tab:red", lw=0.6, ls="--")

    tr = a.get_xaxis_transform()

    for x, label in (
        (edges[0] / 2, "Preamble"),
        ((edges[0] + edges[1]) / 2, "Sync"),
        ((edges[1] + FRAME_MS) / 2, "Payload")
    ):
        a.text(x, 0.93, label, transform=tr,
               ha="center", va="top", fontsize=6.5)

    panel_label(a, "(a)")

    if len(smp):
        b.plot(
            smp[:, 0], smp[:, 1],
            color="0.6",
            lw=0.6,
            label="INA219 reading"
        )

    b.plot(
        tx[:, 0], tx[:, 2],
        "o",
        color="k",
        ms=2.2,
        label="Transmitted (1 s mean)"
    )

    b.set_xlabel("Time (s)")
    b.set_ylabel("Power (mW)")

    b.set_xlim(
        0,
        max(tx[:, 0].max(), smp[:, 0].max() if len(smp) else 0)
    )

    b.legend(
        frameon=False,
        ncol=2,
        loc="lower center",
        bbox_to_anchor=(0.5, 1.0),
        handlelength=1.4,
        columnspacing=1.2
    )

    panel_label(b, "(b)")

    save_fig(fig, out, "fig_tx")


def fig_rx(tx, rx, pairs_info, out):
    if not len(rx):
        print("No RX frames recorded - Fig. B skipped.")
        return

    ok = rx[rx[:, 1] == 1]
    bad = rx[rx[:, 1] == 0]
    lost = pairs_info["lost"]

    fig, (a, b) = plt.subplots(
        2, 1,
        figsize=(3.5, 4.0),
        sharex=True,
        gridspec_kw=dict(hspace=0.30)
    )

    a.plot(
        tx[:, 0], tx[:, 2],
        "o",
        mfc="none",
        mec="k",
        mew=0.6,
        ms=4.5,
        label="Sent"
    )

    a.plot(
        ok[:, 0], ok[:, 3],
        ".",
        color="k",
        ms=2.5,
        label="Received (CRC OK)"
    )

    if lost:
        a.plot(
            tx[lost, 0], tx[lost, 2],
            "x",
            color="tab:red",
            ms=4,
            mew=0.8,
            label="Lost"
        )

    if len(bad):
        a.plot(
            bad[:, 0],
            np.full(len(bad), 0.04),
            "|",
            color="tab:blue",
            ms=7,
            mew=0.9,
            transform=a.get_xaxis_transform(),
            label="CRC fail"
        )

    a.set_ylabel("Power (mW)")

    a.legend(
        frameon=False,
        ncol=2,
        loc="lower center",
        bbox_to_anchor=(0.5, 1.0),
        handlelength=1.2,
        columnspacing=1.0
    )

    panel_label(a, "(a)")

    b.plot(ok[:, 0], ok[:, 4], "-", color="k", lw=0.5)
    b.plot(ok[:, 0], ok[:, 4], ".", color="k", ms=2.5)

    if len(ok):
        b.axhline(
            ok[:, 4].mean(),
            color="tab:red",
            lw=0.7,
            ls="--",
            label=f"Mean {ok[:, 4].mean():.1f} dB"
        )

        b.legend(frameon=False, loc="best")

    b.set_xlabel("Time (s)")
    b.set_ylabel("Peak-to-noise (dB)")
    b.set_xlim(0, pairs_info["t_end"])

    panel_label(b, "(b)")

    save_fig(fig, out, "fig_rx")


def save_fig(fig, out, name):
    for ext in ("pdf", "png"):
        fig.savefig(
            os.path.join(out, f"{name}.{ext}"),
            dpi=600,
            bbox_inches="tight"
        )

    plt.close(fig)
    print(f"saved {os.path.join(out, name)}.pdf / .png")


def main():
    ap = argparse.ArgumentParser()

    ap.add_argument("--tx-port", default="COM12")
    ap.add_argument("--rx-port", default="COM14")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--duration", type=float, default=120.0,
                    help="recording time in s")
    ap.add_argument("--out", default="paper_figs")
    ap.add_argument("--plot-only", action="store_true")

    args = ap.parse_args()

    os.makedirs(args.out, exist_ok=True)

    if not args.plot_only:
        record(
            args.tx_port,
            args.rx_port,
            args.baud,
            args.duration,
            args.out
        )

    tx = load(os.path.join(args.out, "tx_frames.csv"), TX_COLS)
    smp = load(os.path.join(args.out, "tx_samples.csv"), 2)
    rx = load(os.path.join(args.out, "rx_frames.csv"), RX_COLS)

    style()

    info = analyse(tx, rx, smp, args.out)

    fig_tx(tx, smp, args.out)
    fig_rx(tx, rx, info, args.out)


if __name__ == "__main__":
    main()
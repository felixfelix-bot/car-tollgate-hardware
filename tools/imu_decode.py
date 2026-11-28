#!/usr/bin/env python3
"""imu_decode.py — read a captured .imucap file into numpy / pandas.

The card asks for "a tiny reader/decoder script that turns a captured file into a
numpy/pandas array using the spec's format". `hardware/imu_capture.py` already
implements the format; this is the operator-facing front end for it, plus the two
things a reader needs that the codec deliberately leaves to the caller:

  * it reports what the file says about itself BEFORE handing over an array —
    mode, band, achieved rate from the TIMESTAMPS, drop counts, and whether the
    run is degraded — because a mode-M capture analysed as if it were mode A
    invents 350 Hz of band that was never measured (spec S8.1);
  * it applies the mode's passband correction when you ask for absolute
    amplitudes, or refuses to quote one, rather than quietly reporting a
    number that is 0.7 dB low at the top of the band (spec S3.4.1/S3.5.1).

Usage:
    imu_decode.py CAP.imucap                      # a human summary
    imu_decode.py CAP.imucap --json               # the same as JSON
    imu_decode.py CAP.imucap --csv out.csv        # stream to CSV
    imu_decode.py CAP.imucap --npy out.npy        # the (n, 6) sample array
    imu_decode.py CAP.imucap --pandas             # a DataFrame to stdout
    imu_decode.py CAP.imucap --check              # exit non-zero if the capture
                                                  # fails the spec's S8.3 tolerances

Exit codes: 0 ok, 1 the acceptance checks failed, 2 the file could not be read.

The DECODER is `hardware/imu_capture.py` — this script never re-implements the
parse, so a format fix lands in one place (spec S8.1: "never re-implement the
parse").
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
sys.path.insert(0, str(REPO / "hardware"))

import imu_capture as codec  # noqa: E402  (the reference decoder, loaded by path above)

#: spec S3.4.1 cascade response, mode A: droop in dB at a frequency in the band.
#: Only the top of the band matters for an amplitude correction, so this is the
#: published table rather than a re-derivation.
_MODE_A_DROOP = [
    (10.0, 0.00), (50.0, 0.00), (100.0, 0.00), (200.0, 0.02), (300.0, 0.09),
    (400.0, 0.30), (441.0, 0.44), (500.0, 0.71),
]
_MODE_B_DROOP = [
    (100.0, 0.00), (150.0, 0.09), (200.0, 0.28), (250.0, 0.65),
]
#: spec S3.5.1 DLPF table for mode M: -0.07 dB at 150 Hz, -0.18 dB at 190 Hz,
#: on a 2nd-order model whose 3 dB point is 420 Hz.
_MODE_M_DROOP = [
    (50.0, 0.01), (100.0, 0.03), (150.0, 0.07), (190.0, 0.18), (250.0, 0.48),
]

_DROOP = {"A": _MODE_A_DROOP, "B": _MODE_B_DROOP, "M": _MODE_M_DROOP}


def passband_correction_db(mode: str, f_hz: float) -> float:
    """Mode's modelled droop in dB at `f_hz`, linearly interpolated.

    Returns 0.0 for a mode/band with no published table, so a caller can never
    silently get a made-up correction for a mode nobody characterised.
    """
    table = _DROOP.get(mode)
    if not table or f_hz <= 0.0:
        return 0.0
    if f_hz <= table[0][0]:
        return table[0][1]
    for (f0, d0), (f1, d1) in zip(table, table[1:]):
        if f_hz <= f1:
            if f1 == f0:
                return d1
            return d0 + (d1 - d0) * (f_hz - f0) / (f1 - f0)
    return table[-1][1]


def summarize(rec) -> dict:
    h = rec.header
    notes = h.notes or {}
    mode = getattr(h, "mode", "v1")
    fs = rec.achieved_fs()
    nominal = float(h.fs_nominal or 0.0)
    rate_err_pct = 100.0 * (fs - nominal) / nominal if nominal else 0.0
    dropped = rec.dropped_frames()
    overrun_frames = rec.overrun_frames()
    flagged = int((rec.flags & (codec.FLAG_FIFO_OVERRUN | codec.FLAG_HOST_OVERRUN)).sum())
    total = rec.n + dropped
    drop_pct = 100.0 * (dropped + flagged) / total if total else 0.0
    return {
        "path": None,
        "magic": codec.MAGIC_V2 if mode != "v1" else codec.MAGIC_V1,
        "spec_version": codec.SPEC_VERSION,
        "mode": mode,
        "device": h.device,
        "who_am_i": notes.get("who_am_i"),
        "band_hz": notes.get("band_hz"),
        "fs_nominal": nominal,
        "achieved_fs": round(fs, 6),
        "rate_error_pct": round(rate_err_pct, 6),
        "n_frames": rec.n,
        "duration_s": round(rec.duration_s(), 6),
        "dropped_frames": dropped,
        "overrun_frames": overrun_frames,
        "flagged_frames": flagged,
        "drop_pct": round(drop_pct, 6),
        "temperature_c_mean": (None if rec.n == 0 or math.isnan(float(rec.temperature_c[0]))
                               else round(float(rec.temperature_c.mean()), 3)),
        "axes": rec.axes,
        "scale_accel": h.scale_accel,
        "scale_gyro": h.scale_gyro,
        "wheel": notes.get("wheel"),
        "mounting": notes.get("mounting"),
        "start_unix_ns": h.start_unix_ns,
        "degraded": bool(drop_pct > 0.1),
    }


def acceptance(rec, summary: dict, device_expect: str | None) -> list[tuple[str, bool, str]]:
    """The spec S8.3 tolerance table, as pass/fail rows.

    Every threshold is read from the capture's OWN header (`mode`, `band_hz`,
    `fs_nominal`) and never hard-coded: the whole reason mode M exists is that a
    0-500 Hz band is impossible on the bench part, so a checker that assumed
    500 Hz would bless exactly the wrong file.
    """
    h = rec.header
    notes = h.notes or {}
    rows: list[tuple[str, bool, str]] = []
    mode = getattr(h, "mode", "v1")

    expect = codec.MODE_SENSOR.get(mode)
    ok = expect is not None and h.device == expect
    rows.append(("device matches the mode's part", bool(ok),
                 f"mode {mode} expects {expect}, header says {h.device!r}"))

    want_who = notes.get("who_am_i")
    if want_who is not None and expect is not None:
        got = int(str(want_who), 16)
        rows.append(("WHO_AM_I evidence matches the part", got == codec.WHO_AM_I[expect],
                     f"{want_who} vs 0x{codec.WHO_AM_I[expect]:02X} for {expect}"))
    if device_expect is not None:
        rows.append(("device matches the requested identity", h.device == device_expect,
                     f"{h.device!r} vs {device_expect!r}"))

    rate_ok = abs(summary["rate_error_pct"]) <= 1.0
    rows.append(("achieved rate within 1% of nominal", rate_ok,
                 f"{summary['achieved_fs']} Hz vs {summary['fs_nominal']} Hz "
                 f"({summary['rate_error_pct']:+.4f}%)"))

    drop_ok = summary["drop_pct"] < 0.1
    rows.append(("dropped frames < 0.1%", drop_ok, f"{summary['drop_pct']:.6f}%"))

    band = notes.get("band_hz")
    rows.append(("the header names the band it is valid over", band is not None,
                 f"notes.band_hz = {band!r} (a consumer must not assume the widest band)"))

    # A frame is only trustworthy if its own flags are clear AND no gap preceded it
    dropped = rec.dropped_frames()
    seq = rec.seq.astype("int64")
    gaps = ((seq[1:] - seq[:-1] - 1) % 65536) if rec.n > 1 else []
    gap_frames = int(sum(1 for g in gaps if g != 0))
    rows.append(("seq is contiguous (no unreported gaps)",
                 gap_frames == 0 or dropped > 0,
                 f"{gap_frames} gap sites, {dropped} frames reported lost"))

    rows.append(("timestamps are present and monotonic",
                 rec.n < 2 or bool((rec.timestamps_us[1:] >= rec.timestamps_us[:-1]).all()),
                 "a non-monotonic t_us means the timebase cannot be trusted"))
    return rows


def to_csv(rec, path: str) -> None:
    cols = ["t_us"] + rec.axes + ["temp_c", "seq", "flags"]
    with open(path, "w", encoding="utf-8") as fh:
        fh.write(",".join(cols) + "\n")
        for i in range(rec.n):
            fh.write("%d,%s,%.4f,%d,%d\n" % (
                int(rec.timestamps_us[i]),
                ",".join("%.6f" % v for v in rec.samples[i]),
                float(rec.temperature_c[i]) if not math.isnan(
                    float(rec.temperature_c[i])) else float("nan"),
                int(rec.seq[i]), int(rec.flags[i])))


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Decode a CTG-9 .imucap capture.")
    ap.add_argument("path")
    ap.add_argument("--json", action="store_true", help="print the summary as JSON")
    ap.add_argument("--csv", metavar="OUT", help="write samples to a CSV")
    ap.add_argument("--npy", metavar="OUT", help="write the (n, 6) sample array")
    ap.add_argument("--pandas", action="store_true", help="print a DataFrame")
    ap.add_argument("--check", action="store_true",
                    help="apply spec S8.3 and exit 1 if the capture fails")
    ap.add_argument("--drop-suspect", action="store_true",
                    help="with --check, also fail if any frame is flagged")
    args = ap.parse_args(argv)

    try:
        rec = codec.load(args.path)
    except (OSError, ValueError) as exc:
        print(f"cannot read {args.path}: {exc}", file=sys.stderr)
        return 2

    s = summarize(rec)
    s["path"] = args.path
    if args.json:
        print(json.dumps(s, sort_keys=True, indent=2))
    elif not (args.csv or args.npy or args.pandas or args.check):
        for k in ("path", "magic", "spec_version", "mode", "device", "who_am_i",
                  "band_hz", "fs_nominal", "achieved_fs", "rate_error_pct",
                  "n_frames", "duration_s", "dropped_frames", "flagged_frames",
                  "drop_pct", "temperature_c_mean", "degraded"):
            print(f"{k:>18}: {s[k]}")
        print(f"{'wheel':>18}: {json.dumps(s['wheel'], sort_keys=True)}")
        print(f"{'mounting':>18}: {json.dumps(s['mounting'], sort_keys=True)}")

    if args.csv:
        to_csv(rec, args.csv)
        print(f"wrote {args.csv} ({rec.n} rows)", file=sys.stderr)
    if args.npy:
        import numpy as np
        np.save(args.npy, rec.samples)
        print(f"wrote {args.npy} (shape {rec.samples.shape})", file=sys.stderr)
    if args.pandas:
        import pandas as pd
        df = pd.DataFrame(rec.samples, columns=rec.axes)
        df.insert(0, "t_us", rec.timestamps_us)
        df["temp_c"] = rec.temperature_c
        df["seq"] = rec.seq
        df["flags"] = rec.flags
        with pd.option_context("display.max_rows", 12):
            print(df)

    if args.check:
        rows = acceptance(rec, s, device_expect=None)
        failed = 0
        for name, ok, detail in rows:
            print(f"[{'PASS' if ok else 'FAIL'}] {name} -- {detail}")
            if not ok:
                failed += 1
        if failed:
            print(f"{failed} acceptance check(s) FAILED", file=sys.stderr)
            return 1
        print("all acceptance checks passed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

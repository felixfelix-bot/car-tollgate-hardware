"""Tests for the FFT wheel-imbalance pipeline (`imbalance`).

Structure:

* **Spectrum** — a synthetic sine at a known frequency and amplitude must be
  recovered to within one bin and to within a fraction of a percent in
  amplitude; the calibration of the detection threshold is pinned.
* **Filters/preprocess** — the zero-phase filters' response is checked against
  the analytic Butterworth, the timebase against `t_us`, and every spec §8.1
  obligation (flags, band, achieved rate, detrend) has a test.
* **Diagnose** — the acceptance scenario end to end: an injected imbalance at a
  known rotation frequency on a known wheel is recovered, the correct corner is
  named when the rolling diameters make that possible, and *not* named when they
  do not (spec §7.3).
* **Report/CLI** — JSON is strict, the markdown carries the mode/band/resolution,
  and `python -m imbalance.analyze` runs a capture file end to end.

Runs under either the bare system interpreter (numpy + pytest) or the project
venv (adds matplotlib): the plotting tests skip when matplotlib is absent.
"""

from __future__ import annotations

import json
import math
import os
import struct
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO))

from hardware import imu_capture as ic          # noqa: E402
from imbalance import (                          # noqa: E402
    MODE_BAND_HZ, WheelSpec, analyze_recording, candidate_corners, diagnosis_to_dict,
    droop_db, preprocess, render_markdown, welch, write_json,
)
from imbalance.contract import band_for, correct_amplitude, gain  # noqa: E402
from imbalance.diagnose import compute_spectra, phase_deg, complex_amplitude_at  # noqa: E402
from imbalance.preprocess import (PreprocessConfig, butterworth_qs,  # noqa: E402
                                 effective_corner_k, make_highpass, make_lowpass)
from imbalance.spectrum import (harmonic_support, _rolling,   # noqa: E402
                               choose_nperseg)
from imbalance.wheels import (CornerResolution, side_from_signature,  # noqa: E402
                              vehicle_speed_mps, implied_speed, harmonic_orders)

G0 = 9.80665
#: The rotation frequency used throughout: 100 km/h on a 0.60 m wheel (spec §3.3).
F_ROT = 14.740
#: A speed that puts a 0.60 m wheel at F_ROT (27.78 m/s = 100.0 km/h).
SPEED_100KMH = F_ROT * math.pi * 0.60
FOUR = ["front-left", "front-right", "rear-left", "rear-right"]


def wheels_at(diameter: float, name: str = "") -> list:
    return [WheelSpec(f"{name}{p}" if name else p, diameter) for p in FOUR]


def synth(mode="M", seconds=20.0, wheel_hz=F_ROT, imbalance=None, **kw):
    """Contract-valid synthetic capture (spec §9's own generator)."""
    return ic.make_synthetic(mode=mode, seconds=seconds, wheel_hz=wheel_hz,
                             imbalance=imbalance, **kw)


def sine(x, fs, f, amp):
    return amp * np.cos(2 * np.pi * f * np.arange(x.size) / fs)


# =============================================================== spectrum basics
def test_sine_at_known_frequency_is_recovered_within_one_bin():
    fs, n, f, amp = 1000.0, 20000, 37.5, 2.5
    x = sine(np.zeros(n), fs, f, amp)
    s = welch(x, fs, nperseg=4000)
    assert s.df == pytest.approx(0.25)
    peaks = [p for p in s.find_peaks() if p.freq_refined_hz > 1.0]
    assert peaks, "a 2.5 m/s^2 tone must be detected"
    best = max(peaks, key=lambda p: p.amplitude)
    assert abs(best.freq_hz - f) <= s.df / 2 + 1e-9          # within half a bin
    assert abs(best.freq_refined_hz - f) < 0.05              # refined, much better
    assert best.amplitude == pytest.approx(amp, rel=0.01)    # amplitude honest


def test_amplitude_is_linear_in_the_injected_amplitude():
    fs, n = 1000.0, 20000
    got = []
    for amp in (0.5, 5.0):
        s = welch(sine(np.zeros(n), fs, 33.0, amp), fs, nperseg=5000)
        got.append(s.peak_amplitude_at(33.0, 0.5))
    assert got[1] / got[0] == pytest.approx(10.0, rel=0.02)


def test_off_bin_tone_amplitude_is_not_lost():
    """A tone between two bins must still report its true amplitude.

    Uncorrected, a Hann window reads a half-bin-off tone **15 % low**
    (scalloping loss); the main-lobe interpolation in `_refine_peak` pulls that
    to within a few percent, which is asserted here across the whole bin.
    """
    fs, n, nperseg, amp = 1000.0, 40000, 4000, 1.0
    df = fs / nperseg
    for frac in (0.0, 0.25, 0.5, 0.75):
        f = 40.0 + frac * df
        s = welch(sine(np.zeros(n), fs, f, amp), fs, nperseg=nperseg)
        got = s.peak_amplitude_at(f, 1.5 * df)
        assert got == pytest.approx(amp, rel=0.05), (frac, got)
        best = max(s.find_peaks(), key=lambda p: p.amplitude)
        assert best.freq_refined_hz == pytest.approx(f, abs=0.05)
        assert best.amplitude == pytest.approx(amp, rel=0.05)


def test_psd_conserves_power_on_white_noise():
    fs, n = 2000.0, 40000
    rng = np.random.default_rng(3)
    sd = 0.5
    x = rng.normal(0, sd, n)
    s = welch(x, fs, nperseg=2000)
    band = (s.freqs > 1.0) & (s.freqs < 900.0)
    # integrating the PSD over the band must give back the variance
    var = float(np.sum(s.psd[band]) * s.df)
    assert var == pytest.approx(sd ** 2, rel=0.12)   # 20 averages, one-sided tail
    assert s.noise_floor_asd(1.0, 900.0) == pytest.approx(sd / math.sqrt(fs / 2),
                                                           rel=0.35)


def test_window_and_input_validation():
    with pytest.raises(ValueError):
        welch(np.zeros(100), 100.0, window="triangle")
    with pytest.raises(ValueError):
        welch(np.zeros(8), 100.0)
    with pytest.raises(ValueError):
        welch(np.zeros(100), 100.0, method="max")
    s = welch(np.random.default_rng(0).normal(0, 1, 4000), 1000.0, nperseg=1000)
    s_med = welch(np.random.default_rng(2).normal(0, 1, 4000), 1000.0,
                  nperseg=1000, method="median")
    assert s_med.method == "median" and s_med.n_averages >= 2
    s_mean = welch(np.random.default_rng(2).normal(0, 1, 4000), 1000.0,
                   nperseg=1000, method="mean")
    assert s_mean.method == "mean" and s_mean.n_averages == s_med.n_averages
    for w in ("hann", "hamming", "blackman", "rect"):
        assert welch(np.zeros(500) + 1.0, 100.0, nperseg=100, window=w).amp.size == 51


def test_dc_is_rejected_by_default():
    fs = 200.0
    x = np.full(4000, 7.0)
    s = welch(x, fs, nperseg=1000)
    assert s.amp[0] < 1e-9


def test_segment_length_selection_is_resolution_aware():
    assert choose_nperseg(120000, 4000.0) == int(4000.0 / 0.25)   # df_max binds
    assert choose_nperseg(5000, 1000.0) <= 5000
    assert choose_nperseg(200, 100.0) >= 16


def test_rolling_percentile_matches_numpy():
    x = np.arange(50.0)
    r = _rolling(x, 5, 50)
    assert r.shape == x.shape
    assert r[25] == pytest.approx(np.median(x[23:28]))


# ============================================================== threshold calibration
def test_detection_threshold_rises_with_the_number_of_bins():
    """More bins scanned => a higher threshold for the same false-alarm budget."""
    fs, n = 4000.0, 40000
    x = np.random.default_rng(5).normal(0, 0.05, n)
    s = welch(x, fs, nperseg=4000)
    narrow = s.detection_threshold_db(1.0, 100.0, alpha=0.01)
    wide = s.detection_threshold_db(1.0, 1500.0, alpha=0.01)
    assert wide > narrow > 0


def test_calibrated_threshold_does_not_fire_on_pure_noise():
    """The whole point: thousands of noise bins must not produce a 'detection'."""
    fs, n = 4000.0, 80000
    for seed in range(4):
        x = np.random.default_rng(seed).normal(0, 0.02, n)
        s = welch(x, fs, nperseg=16000)
        peaks = s.find_peaks(fmin=2.0, fmax=500.0, max_peaks=5)
        real = [p for p in peaks if p.sigma is not None and p.sigma >= 5.0]
        assert not real, f"seed {seed}: noise produced {[(p.freq_hz, p.sigma) for p in real]}"
        # and the threshold it used is reported
        assert 6.0 <= s.last_threshold_db < 60.0


def test_a_real_tone_still_detects_after_calibration():
    fs, n = 4000.0, 80000
    x = np.random.default_rng(7).normal(0, 0.02, n)
    x += sine(x, fs, F_ROT, 0.6)
    s = welch(x, fs, nperseg=16000)
    peaks = s.find_peaks(fmin=2.0, fmax=500.0)
    assert peaks, "a 0.6 m/s^2 tone (60 mg) must be detected over 20 mg-rms noise"
    best = max(peaks, key=lambda p: p.amplitude)
    assert best.freq_refined_hz == pytest.approx(F_ROT, abs=0.1)
    assert best.sigma > 5.0


def test_harmonic_support_finds_injected_harmonics_and_rejects_leakage():
    fs, n = 1000.0, 40000
    x = np.zeros(n)
    x += sine(x, fs, 15.0, 1.0)
    x += sine(x, fs, 30.0, 0.25)
    s = welch(x, fs, nperseg=8000)
    h = harmonic_support(s, 15.0, n_harmonics=3)
    assert h[0] == pytest.approx(1.0, rel=0.05)
    assert h[1] == pytest.approx(0.25, rel=0.1)
    assert h[2] is None                      # 45 Hz was never injected
    h2 = harmonic_support(s, 15.0, n_harmonics=3, rel_db=5.0)
    assert h2[1] is None, "25 dB below the fundamental must be rejected at rel_db=5"


# ============================================================== filters / preprocess
def test_butterworth_qs_and_analytic_response():
    qs = butterworth_qs(4)
    assert len(qs) == 2
    assert qs[0] == pytest.approx(1.0 / (2 * math.sin(math.pi / 8)), rel=1e-9)
    assert qs[1] == pytest.approx(1.0 / (2 * math.sin(3 * math.pi / 8)), rel=1e-9)
    fs, fc = 2000.0, 102.0
    # Forward-backward filtering squares the magnitude, so the effective
    # response of an n-th-order cascade is |H_n(f)|^2 and the -3 dB point moves by
    # K = (sqrt(2)-1)^(-1/2n).  The constructor pre-compensates the design, so
    # `cutoff_hz` is the effective -3 dB point the report quotes.
    assert effective_corner_k(4) == pytest.approx(1.1173, abs=1e-3)
    assert effective_corner_k(2) == pytest.approx(1.5538, abs=1e-3)
    for kind in ("low", "high"):
        chain = make_lowpass(fc, fs, 4) if kind == "low" else make_highpass(fc, fs, 4)
        assert float(np.atleast_1d(chain.gain(fc, fs))[0]) == pytest.approx(
            1 / math.sqrt(2), rel=0.005)
        for f in (0.2 * fc, 0.5 * fc, 2.0 * fc, 4.0 * fc):
            x = 1.0 / math.sqrt(1.0 + (fc / f) ** 8) if kind == "low" \
                else 1.0 / math.sqrt(1.0 + (f / fc) ** 8)
            assert float(np.atleast_1d(chain.gain(f, fs))[0]) == pytest.approx(x, rel=0.01)
        assert chain.design_cutoff_hz != pytest.approx(fc)
    with pytest.raises(ValueError):
        butterworth_qs(3)
    with pytest.raises(ValueError):
        butterworth_qs(10)


def test_filters_do_not_distort_the_amplitude_of_a_tone_in_band():
    """The whole reason for a zero-phase chain: it must not change an amplitude."""
    fs, n, f, amp = 2000.0, 40000, 40.0, 1.5
    x = sine(np.zeros(n), fs, f, amp)
    y = make_lowpass(250.0, fs, 4).apply(x, fs)
    mid = y[n // 4: 3 * n // 4]
    assert float(np.max(np.abs(mid))) == pytest.approx(amp, rel=0.01)


def test_filter_is_zero_phase_and_length_preserving():
    fs, n, f = 1000.0, 20000, 13.0
    x = sine(np.zeros(n), fs, f, 1.0)
    lp = make_lowpass(150.0, fs, 4)
    y = lp.apply(x, fs)
    assert y.size == n
    # a mid-band tone keeps its phase: compare against the analytic input
    i = n // 2
    expect = math.cos(2 * math.pi * f * i / fs)
    assert y[i] == pytest.approx(expect * float(np.atleast_1d(lp.gain(f, fs))[0]), abs=2e-3)


def test_highpass_removes_dc_and_keeps_the_wheel_band():
    fs, n = 1000.0, 40000
    x = np.full(n, G0) + sine(np.zeros(n), fs, F_ROT, 0.5)
    hp = make_highpass(2.0, fs, 4)
    y = hp.apply(x, fs)
    assert abs(float(np.mean(y))) < 1e-3            # gravity gone
    s = welch(y, fs, nperseg=8000)
    assert s.peak_amplitude_at(F_ROT, 0.5) == pytest.approx(0.5, rel=0.05)


def test_preprocess_reads_the_timebase_and_reports_the_achieved_rate():
    rec = synth("M", seconds=5.0)
    res = preprocess(rec)
    assert res.fs == pytest.approx(1000.0, rel=1e-6)
    assert res.duration_s == pytest.approx(4.999, rel=1e-3)
    assert res.mode == "M"
    assert res.band_hz == 150.0
    assert res.band_source.startswith("capture header")
    assert set(res.signals) == {"ax", "ay", "az", "gx", "gy", "gz"}
    assert res.accel_units == "m/s^2" and res.gyro_units == "deg/s"


def test_preprocess_survives_variable_length_runs():
    for sec in (1.0, 3.5, 12.0):
        res = preprocess(synth("M", seconds=sec))
        assert res.n_in == int(round(sec * 1000))
        assert res.signals["az"].size == res.n_in


def test_wrong_fs_nominal_is_flagged_and_the_timestamps_win():
    rec = synth("M", seconds=2.0)
    rec.header.fs_nominal = 500.0                    # a lie in the header
    res = preprocess(rec)
    assert res.fs == pytest.approx(1000.0, rel=1e-6)
    assert any("fs_nominal" in w for w in res.warnings)


def test_flagged_frames_are_dropped_and_the_run_is_marked_degraded():
    rec = synth("M", seconds=4.0)
    n = rec.n
    bad = np.arange(0, n, 100)                       # 1 % flagged
    rec.flags[bad] = ic.FLAG_FIFO_OVERRUN
    res = preprocess(rec)
    assert res.flagged_fraction == pytest.approx(0.01, abs=1e-3)
    assert res.degraded is True
    assert res.dropped_flagged == bad.size
    assert any("degraded" in w for w in res.warnings)
    assert res.signals["az"].size >= n - bad.size - 2


def test_a_few_flagged_frames_do_not_degrade_the_run():
    rec = synth("M", seconds=4.0)
    rec.flags[[10, 20, 30]] = ic.FLAG_HOST_OVERRUN
    res = preprocess(rec)
    assert res.degraded is False
    assert res.dropped_flagged == 3


def test_dropped_frames_are_resampled_onto_a_uniform_grid():
    rec = synth("M", seconds=3.0)
    keep = np.ones(rec.n, dtype=bool)
    keep[np.arange(500, rec.n, 500)] = False         # knock out every 500th frame
    for name in ("samples", "timestamps_us", "temperature_c", "seq", "flags"):
        setattr(rec, name, getattr(rec, name)[keep])
    res = preprocess(rec)
    # the uniform grid must cover the whole elapsed time, not just the kept count
    assert res.n_out > res.n_in              # the grid restores the lost samples
    assert res.duration_s == pytest.approx(2.999, rel=5e-3)
    assert res.fs == pytest.approx(1000.0, rel=0.01)   # counter-based, not biased
    assert res.interpolated_samples > 0
    assert res.gap_fraction > 0.0
    assert any("frames are missing" in w for w in res.warnings)


def test_timestamp_wrap_is_reconstructed_and_reported():
    """A capture that outlived the 71.6 min uint32 wrap must still analyse."""
    rec = synth("M", seconds=2.0)
    ts = rec.timestamps_us.astype(np.int64) % 2 ** 32
    # put the whole run just below the overflow so it wraps part-way through
    half = rec.n // 2
    ts = (ts + (2 ** 32 - int(ts[half]) - 1)) % 2 ** 32
    assert np.any(np.diff(ts) < 0), "the fixture must actually wrap"
    rec.timestamps_us = ts.astype(np.uint32)
    res = preprocess(rec)
    assert res.time_wrapped is True
    assert res.fs == pytest.approx(1000.0, rel=1e-3)
    assert any("wrapped" in w for w in res.warnings)
    assert res.n_out > 1000           # the reconstructed run is not truncated


def test_duplicate_timestamps_are_reported_not_silently_repaired():
    rec = synth("M", seconds=1.0)
    ts = rec.timestamps_us.astype(np.int64)
    ts[500] = ts[499]                    # a repeated frame time
    rec.timestamps_us = ts.astype(np.uint32)
    res = preprocess(rec)
    assert res.time_wrapped is False     # a small backward step is not a wrap
    assert res.non_monotonic_timestamps == 1
    assert any("non-monotonic" in w for w in res.warnings)


def test_dc_offsets_are_recorded_not_thrown_away():
    res = preprocess(synth("M", seconds=2.0))
    assert res.dc_offsets["az"] == pytest.approx(G0, rel=0.02)
    assert abs(res.dc_offsets["ax"]) < 0.05


def test_the_chain_response_is_available_so_amplitude_can_be_corrected():
    res = preprocess(synth("M", seconds=2.0))
    g = float(np.atleast_1d(res.gain("az", F_ROT))[0])
    assert 0.9 < g <= 1.0
    assert res.droop_db("az", 150.0) < 0.0


def test_lowpass_band_limit_tracks_the_modes_band():
    for mode, band in (("M", 150.0), ("B", 250.0), ("A", 500.0)):
        res = preprocess(synth(mode, seconds=2.0))
        assert res.band_hz == band
        cut = res.chains["az"][-1].cutoff_hz
        assert cut == pytest.approx(band, rel=1e-6)


def test_short_capture_is_rejected_with_a_clear_error():
    rec = synth("M", seconds=0.01)
    with pytest.raises(ValueError, match="at least"):
        preprocess(rec)


def test_bad_config_is_rejected():
    for kwargs in ({"gravity": "magnet"}, {"detrend": "quadratic"},
                   {"gravity": "highpass", "highpass_hz": 0}):
        with pytest.raises(ValueError):
            PreprocessConfig(**kwargs).validate()


# =============================================================== contract / mode
def test_band_resolution_prefers_the_header_and_refuses_to_invent_one():
    assert band_for("M", {"band_hz": 120.0})[0] == 120.0
    assert band_for("M", {})[0] == 150.0
    assert band_for("v1", {})[0] is None             # legacy: unknown band, not 500
    assert "no band recorded" in band_for("v1", {})[1]


def test_mode_droop_numbers_match_the_frozen_spec():
    # spec S3.4.1 measured cascade table
    assert droop_db("A", 500.0) == pytest.approx(-0.71, abs=0.02)
    assert droop_db("B", 250.0) == pytest.approx(-0.65, abs=0.02)
    assert droop_db("A", 200.0) == pytest.approx(-0.02, abs=0.01)
    # spec S3.5.1 2nd-order Dec2 model, fc = 420 Hz
    assert droop_db("M", 150.0) == pytest.approx(-0.07, abs=0.01)
    assert droop_db("M", 0.0) == pytest.approx(0.0)
    assert gain("M", 150.0) == pytest.approx(10 ** (-0.07 / 20), abs=1e-3)
    assert correct_amplitude("A", 500.0, 1.0) > 1.0


def test_analysis_never_leaves_the_captures_band():
    for mode, band in (("M", 150.0), ("B", 250.0), ("A", 500.0)):
        diag = analyze_recording(synth(mode, seconds=2.0), source="band-check")
        assert diag.band_hz == band
        assert diag.band_scanned_hz[1] == pytest.approx(band)
        assert diag.quality["fmax_analysed_hz"] == pytest.approx(band)


def test_legacy_imucap1_capture_is_analysed_without_conversion():
    """Spec S5.5: the pipeline must accept IMUCAP1 with no conversion step."""
    fs, sec, f = 1000.0, 8.0, F_ROT
    n = int(fs * sec)
    t = np.arange(n) / fs
    az = G0 + 0.5 * np.cos(2 * np.pi * f * t)
    blob = json.dumps({
        "magic": "IMUCAP1", "fs": fs, "axes": ["ax", "ay", "az"],
        "scale_accel": 9.80665 / 16384.0, "scale_gyro": 1.0 / 131.0,
        "accel_units": "m/s^2", "gyro_units": "deg/s", "has_timestamps": False,
        "device": "legacy",
    }, separators=(",", ":")).encode() + b"\n"
    raw = np.rint(np.column_stack([np.zeros(n), np.zeros(n), az])
                  / (9.80665 / 16384.0)).astype("<i2")
    rec = ic.decode(blob + raw.tobytes())
    diag = analyze_recording(rec, wheels=wheels_at(0.60), speed_mps=SPEED_100KMH,
                             source="legacy-v1")
    assert diag.mode == "v1"
    assert diag.band_hz is None                       # never assume 500 Hz
    assert diag.dominant is not None
    assert diag.dominant.freq_refined_hz == pytest.approx(f, abs=0.5)
    assert any("band" in w for w in diag.warnings)


# ===================================================================== diagnosis
def test_known_imbalance_is_recovered_within_one_bin():
    """The card's acceptance criterion, verbatim."""
    rec = synth("A", seconds=20.0, imbalance={1.0: 0.05})
    diag = analyze_recording(rec, wheels=wheels_at(0.60), speed_mps=SPEED_100KMH,
                             source="acceptance-A")
    assert diag.df_hz == pytest.approx(0.25)
    assert diag.dominant is not None
    assert abs(diag.dominant.freq_hz - F_ROT) <= diag.df_hz      # within one bin
    assert diag.dominant.order == pytest.approx(1.0, abs=0.02)
    # 0.05 g = 0.49033 m/s^2
    assert diag.dominant.amplitude_corrected == pytest.approx(0.05 * G0, rel=0.03)
    assert diag.severity in ("moderate", "high")
    assert diag.dominant.confidence in ("medium", "high")


@pytest.mark.parametrize("mode", ["M", "B", "A"])
def test_known_imbalance_is_recovered_in_every_mode(mode):
    rec = synth(mode, seconds=6.0, imbalance={1.0: 0.08})
    diag = analyze_recording(rec, wheels=wheels_at(0.60), speed_mps=SPEED_100KMH,
                             source=f"acceptance-{mode}")
    assert diag.mode == mode
    assert diag.dominant is not None, f"{mode}: tone not found"
    assert abs(diag.dominant.freq_hz - F_ROT) <= diag.df_hz
    assert diag.dominant.amplitude_corrected == pytest.approx(0.08 * G0, rel=0.06)


def test_the_correct_wheel_is_identified_when_diameters_differ():
    """The other half of the acceptance criterion: name the wheel."""
    # The tone is injected at FL's own rotation frequency, so the physics and the
    # answer agree; the other three corners are a different size and so rotate at
    # a different frequency.  The side comes out consistent with front-left.
    fl_dia = 0.660
    fl_hz = SPEED_100KMH / (math.pi * fl_dia)
    rec = synth("M", seconds=20.0, wheel_hz=fl_hz, imbalance={1.0: 0.06})
    wheels = [WheelSpec("front-left", fl_dia), WheelSpec("front-right", 0.600),
              WheelSpec("rear-left", 0.600), WheelSpec("rear-right", 0.600)]
    diag = analyze_recording(rec, wheels=wheels, speed_mps=SPEED_100KMH,
                             source="localise")
    assert diag.dominant is not None
    assert diag.dominant.freq_refined_hz == pytest.approx(fl_hz, abs=0.1)
    assert diag.dominant.corner == "front-left"
    # frequency names the corner uniquely and decisively; the ay/az phase
    # signature disagrees, because the synthetic's own ay sign convention labels
    # this side R while front-left is side L.  That conflict is reported and costs
    # confidence rather than being hidden (spec S7.2 is a documented assumption).
    assert diag.dominant.corner_confidence in ("medium", "low")
    assert any("phase signature says side" in r for r in diag.dominant.reasons)
    rows = {r.position: r for r in diag.per_corner}
    assert rows["front-left"].strongest_1x is True
    assert rows["front-left"].amplitude_1x > 10 * rows["rear-right"].amplitude_1x
    assert rows["front-left"].separated_by_frequency is True


def test_a_phase_frequency_disagreement_is_reported_not_hidden():
    """Independent evidence that conflicts must surface, not be averaged away."""
    # tone at the right-hand pair's own rotation frequency, but the synthetic's
    # ay sign convention labels it side L (see notes.mounting) -> a disagreement
    pair_hz = SPEED_100KMH / (math.pi * 0.600)
    rec = synth("M", seconds=20.0, wheel_hz=pair_hz, imbalance={1.0: 0.06})
    wheels = [WheelSpec("front-left", 0.660), WheelSpec("front-right", 0.600),
              WheelSpec("rear-left", 0.600), WheelSpec("rear-right", 0.600)]
    diag = analyze_recording(rec, wheels=wheels, speed_mps=SPEED_100KMH,
                             source="conflict")
    # the phase signature points one way and the frequency the other, so the
    # report must name the corner with reduced confidence and say why
    assert diag.dominant is not None
    assert diag.side in ("L", "R")
    assert diag.dominant.corner is None or diag.dominant.corner_confidence == "low"
    if diag.dominant.corner is None:
        assert sorted(diag.dominant.candidates) == ["front-right", "rear-left", "rear-right"]
    else:
        assert any("BUT the ay/az phase signature" in r for r in diag.dominant.reasons)


def test_four_equal_diameters_refuse_to_name_a_corner():
    """Spec S7.3: one IMU cannot separate corners on identical tyres."""
    rec = synth("M", seconds=10.0, imbalance={1.0: 0.06})
    diag = analyze_recording(rec, wheels=wheels_at(0.60), speed_mps=SPEED_100KMH,
                             source="equal-tyres")
    assert diag.dominant.corner is None
    assert sorted(diag.dominant.candidates) == sorted(FOUR)
    assert diag.per_corner[0].separated_by_frequency is False
    assert any("cannot separate" in r for r in diag.dominant.reasons)


def test_no_speed_reports_the_implied_speed_instead_of_a_corner():
    """Spec S7.3: never guess a corner without a rotation reference."""
    rec = synth("M", seconds=10.0, imbalance={1.0: 0.06})
    diag = analyze_recording(rec, wheels=wheels_at(0.60), source="no-speed")
    assert diag.speed_source.startswith("inferred")
    assert diag.f_rot_confidence == "low"
    assert diag.speed_mps == pytest.approx(SPEED_100KMH, rel=0.02)
    assert diag.dominant.implied_speed_mps == pytest.approx(SPEED_100KMH, rel=0.02)
    assert any("HYPOTHESIS" in n for n in diag.analysis_notes)


def test_no_wheel_geometry_at_all_still_reports_frequency_and_speed():
    rec = synth("M", seconds=6.0, imbalance={1.0: 0.06}, wheel=None)
    rec.header.notes.pop("wheel", None)
    diag = analyze_recording(rec, source="no-geometry")
    assert diag.wheels == [] and diag.per_corner == []
    assert diag.dominant is not None
    assert diag.dominant.corner is None
    assert diag.dominant.implied_speed_mps is None       # no diameter -> no speed
    assert any("no wheel geometry" in n for n in diag.analysis_notes)


def test_speed_from_a_rate_channel_needs_an_explicit_radius():
    """v = omega*R needs R, and R is not derivable from the capture."""
    rec = synth("M", seconds=8.0, imbalance={1.0: 0.06})
    turn_radius = 30.0
    omega_deg = math.degrees(SPEED_100KMH / turn_radius)
    rec.samples[:, rec.header.axes.index("gz")] = omega_deg

    # without a radius: refuse, explain, and do NOT invent a radius from the tyre
    diag_no_r = analyze_recording(rec, wheels=wheels_at(0.60),
                                  rotational_channel=("gz", math.pi / 180.0),
                                  source="gyro-no-radius")
    assert "rotational channel" not in diag_no_r.speed_source
    assert any("no rotation radius" in n for n in diag_no_r.analysis_notes)

    # with the radius: the speed follows, and is labelled as a magnitude
    diag = analyze_recording(rec, wheels=wheels_at(0.60),
                             rotational_channel=("gz", math.pi / 180.0),
                             rotational_radius_m=turn_radius,
                             source="gyro-speed")
    assert "rotational channel" in diag.speed_source
    assert diag.speed_mps == pytest.approx(SPEED_100KMH, rel=0.05)
    assert diag.f_rot_hz == pytest.approx(F_ROT, rel=0.06)
    assert any("magnitude" in n for n in diag.analysis_notes)


def test_harmonics_are_reported_when_present_and_absent_when_not():
    rec = synth("M", seconds=20.0, imbalance={1.0: 0.06, 2.0: 0.012})
    diag = analyze_recording(rec, wheels=wheels_at(0.60), speed_mps=SPEED_100KMH,
                             source="harmonics")
    h = diag.dominant.harmonics
    assert h[0] == pytest.approx(0.06 * G0, rel=0.05)
    assert h[1] == pytest.approx(0.012 * G0, rel=0.12)
    assert h[2] is None                                # no 3x injected
    assert diag.orders["1x"] > diag.orders["2x"] > 0


def test_a_balanced_car_does_not_produce_a_false_positive():
    """The other acceptance criterion: no confident false positive."""
    for seed in (0, 1, 2):
        rec = synth("M", seconds=10.0, imbalance=None, seed=seed)
        diag = analyze_recording(rec, wheels=wheels_at(0.60), speed_mps=SPEED_100KMH,
                                 source=f"balanced-{seed}")
        assert diag.peaks == []
        assert diag.dominant is None
        assert diag.severity == "unknown"
        assert "no wheel-order vibration" in diag.headline
        assert diag.detection_limit_mg is not None
        assert diag.detection_limit_mg < 5.0           # a useful bound
        assert diag.detection_limit_mg > 0.01


def test_a_small_imbalance_is_found_and_bounded_correctly():
    """Sensitivity: what we claim to detect, we do detect."""
    rec = synth("M", seconds=20.0, imbalance={1.0: 0.004})   # 39 mg
    diag = analyze_recording(rec, wheels=wheels_at(0.60), speed_mps=SPEED_100KMH,
                             source="small")
    assert diag.dominant is not None
    assert diag.dominant.amplitude_corrected == pytest.approx(0.004 * G0, rel=0.2)
    assert diag.severity == "negligible"


def test_excluded_orders_are_reported_but_not_used():
    rec = synth("M", seconds=10.0, imbalance={1.0: 0.06})
    diag = analyze_recording(rec, wheels=wheels_at(0.60), speed_mps=SPEED_100KMH,
                             source="excluded", exclude_orders=(1,))
    assert diag.contaminated_orders == [1]
    assert diag.dominant is not None
    assert diag.dominant.confidence == "none"
    assert any("exclusion list" in r for r in diag.dominant.reasons)
    assert "excluded" in diag.headline


def test_side_signature_flips_with_the_lateral_sign():
    """Left/right is a phase signature, so inverting ay must invert the side."""
    rec = synth("M", seconds=10.0, imbalance={1.0: 0.06})
    a = analyze_recording(rec, wheels=wheels_at(0.60), speed_mps=SPEED_100KMH,
                          source="side+")
    idx = rec.header.axes.index("ay")
    rec.samples[:, idx] *= -1.0
    b = analyze_recording(rec, wheels=wheels_at(0.60), speed_mps=SPEED_100KMH,
                          source="side-")
    assert a.side == "R" and b.side == "L"
    assert a.dominant is not None and b.dominant is not None
    pa = a.dominant.signature.phase_yz_deg
    pb = b.dominant.signature.phase_yz_deg
    assert pa is not None and pb is not None
    # inverting ay rotates the ay-az phase difference by exactly 180 deg, modulo
    # the +/-180 wrap the report uses
    d = (pb - pa) % 360.0
    assert d == pytest.approx(180.0, abs=1e-6)


def test_phase_measurement_is_zero_phase_and_correct():
    fs, n, f = 1000.0, 4000, 20.0
    t = np.arange(n) / fs
    x = np.cos(2 * np.pi * f * t)
    z = complex_amplitude_at(x, fs, f)
    assert abs(z) == pytest.approx(1.0, rel=0.02)
    assert phase_deg(z) == pytest.approx(0.0, abs=2.0)
    z2 = complex_amplitude_at(np.sin(2 * np.pi * f * t), fs, f)
    assert phase_deg(z2) == pytest.approx(-90.0, abs=2.0)


def test_signature_rejects_a_longitudinal_excitation():
    side, note = side_from_signature(180.0, 1.0, 1.0)
    assert side is None and "not close" in note
    side, note = side_from_signature(90.0, 0.001, 1.0)
    assert side is None and "below" in note
    side, note = side_from_signature(89.0, 0.4, 1.0)
    assert side == "L" and "+90" in note


def test_amplitude_is_corrected_for_chain_and_passband():
    """A peak near the band edge must be corrected *up*, not quoted raw."""
    rec = synth("A", seconds=20.0, wheel_hz=480.0, imbalance={1.0: 0.05})
    diag = analyze_recording(rec, wheels=wheels_at(0.60),
                             speed_mps=480.0 * math.pi * 0.60, source="edge")
    dom = diag.dominant
    assert dom is not None
    assert dom.amplitude_corrected > dom.amplitude        # the chain attenuates it
    g = float(np.atleast_1d(
        preprocess(rec).gain("az", dom.freq_refined_hz))[0])
    expect = dom.amplitude / g / float(gain("A", dom.freq_refined_hz))
    assert dom.amplitude_corrected == pytest.approx(expect, rel=1e-6)
    assert dom.amplitude_corrected == pytest.approx(0.05 * G0, rel=0.08)


def test_quality_block_records_what_was_measured_not_assumed():
    rec = synth("M", seconds=5.0)
    diag = analyze_recording(rec, wheels=wheels_at(0.60), speed_mps=SPEED_100KMH,
                             source="quality")
    q = diag.quality
    assert q["achieved_fs"] == pytest.approx(1000.0, rel=1e-6)
    assert q["fs_nominal"] == 1000.0
    assert q["fs_error_pct"] == pytest.approx(0.0, abs=1e-3)
    assert q["df_hz"] == diag.df_hz
    assert q["band_hz"] == 150.0
    assert q["degraded"] is False
    assert 0.0 <= q["flagged_fraction"] <= 1.0
    assert "az" in q["dc_offsets"]
    assert diag.library_versions["spec"] == ic.SPEC_VERSION


def test_diagnosis_is_json_serialisable_and_stable():
    diag = analyze_recording(synth("M", seconds=4.0, imbalance={1.0: 0.05}),
                             wheels=wheels_at(0.60), speed_mps=SPEED_100KMH,
                             source="json")
    d = diagnosis_to_dict(diag)
    text = json.dumps(d, allow_nan=False)          # strict JSON: no NaN/Infinity
    back = json.loads(text)
    assert back["schema_version"] and back["schema_version"] == d["schema_version"]
    for key in ("peaks", "quality", "warnings", "per_corner", "wheels", "orders",
                "threshold_db", "detection_limit_mg", "band_scanned_hz"):
        assert key in back
    assert back["peaks"][0]["freq_refined_hz"] > 0
    assert back["dominant"]["order_label"]


def test_markdown_report_states_mode_band_and_resolution_before_numbers():
    diag = analyze_recording(synth("M", seconds=4.0, imbalance={1.0: 0.05}),
                             wheels=wheels_at(0.60), speed_mps=SPEED_100KMH,
                             source="md")
    md = render_markdown(diag)
    head = md[:1200]
    assert "mode **M**" in head
    assert "0–150 Hz" in head
    assert "resolution actually achieved" in head
    assert "detection" in head and "sensitivity" in head
    assert "cannot compare absolute amplitude with a capture taken in a different mode" in md
    assert "axis` " not in md
    # the noise-floor and corner caveats must be present
    assert "cannot separate the four corners" in md
    assert md.count("## ") >= 5


def test_markdown_report_for_a_balanced_run_reads_as_a_bound():
    diag = analyze_recording(synth("M", seconds=6.0), wheels=wheels_at(0.60),
                             speed_mps=SPEED_100KMH, source="md-balanced")
    md = render_markdown(diag)
    assert "bound" in md
    assert "no wheel-order vibration was detected" in md


def test_json_report_is_written_to_disk(tmp_path):
    diag = analyze_recording(synth("M", seconds=4.0, imbalance={1.0: 0.05}),
                             wheels=wheels_at(0.60), speed_mps=SPEED_100KMH,
                             source="disk")
    p = write_json(diag, str(tmp_path / "sub" / "x.json"))
    assert os.path.exists(p)
    d = json.load(open(p))
    assert d["source"] == "disk" and d["peaks"]


# ===================================================================== wheel maths
def test_rotation_frequency_arithmetic_round_trips():
    f = vehicle_speed_mps(0.0, 0.6)
    assert f == pytest.approx(0.0)
    v = SPEED_100KMH
    assert vehicle_speed_mps(v / (math.pi * 0.6), 0.6) == pytest.approx(v)
    assert implied_speed(14.740, [0.6]) == pytest.approx(27.78, rel=0.01)
    assert implied_speed(14.740, []) is None
    with pytest.raises(ValueError):
        vehicle_speed_mps(10.0, 0.0)


def test_wheel_spec_reads_sides_and_supplied_values():
    w = WheelSpec("rear-left", 0.61)
    assert w.side_of() == "L"
    assert w.rotation_hz(SPEED_100KMH) == pytest.approx(SPEED_100KMH / (math.pi * 0.61))
    assert WheelSpec("x", 0.6, f_rot_hz=12.5).rotation_hz(None) == 12.5
    assert WheelSpec("x", 0.0).rotation_hz(None) is None
    assert WheelSpec("front-right", 0.6).side_of() == "R"


def test_candidate_corners_reports_a_single_wheel_as_a_consistency_check():
    r = candidate_corners(14.74, [WheelSpec("front-left", 0.6)], SPEED_100KMH, 0.25)
    assert r.corner == "front-left" and r.confidence == "low"
    assert "NOT a" in r.reason and "localisation" in r.reason


def test_candidate_corners_rejects_a_non_wheel_peak():
    r = candidate_corners(93.7, wheels_at(0.6), SPEED_100KMH, 0.25)
    assert r.corner is None and r.candidates == []
    assert "not a wheel order" in r.reason


def test_candidate_corners_flags_a_harmonic_as_unresolvable():
    """A 2x peak looks like somebody's 1x: it cannot name a corner."""
    r = candidate_corners(2 * F_ROT, wheels_at(0.6), SPEED_100KMH, 0.25)
    assert r.corner is None
    assert sorted(r.contested) == sorted(FOUR)


def test_harmonic_orders_table_is_bounded_by_the_spectrum():
    s = welch(np.zeros(4000) + sine(np.zeros(4000), 1000.0, 50.0, 1.0),
              1000.0, nperseg=1000)
    h = harmonic_orders(s, 50.0, max_order=6.0)
    assert set(h) == {1.0, 2.0, 3.0, 4.0, 5.0, 6.0}     # up to the analysable band
    assert max(h.values()) == pytest.approx(1.0, rel=0.05)
    h2 = harmonic_orders(s, 200.0, max_order=6.0)
    assert set(h2) == {1.0, 2.0}                          # bounded by fmax


def test_compute_spectra_shares_one_segment_length_across_axes():
    res = preprocess(synth("M", seconds=5.0))
    specs = compute_spectra(res, primary_axis="az")
    assert set(specs) == {"az", "ax", "ay"}
    lens = {s.nperseg for s in specs.values()}
    assert len(lens) == 1
    for s in specs.values():
        assert s.amp.size >= 16
    with pytest.raises(ValueError):
        compute_spectra(res, primary_axis="gz")
    with pytest.raises(ValueError):
        compute_spectra(res, primary_axis="qz")     # not in the capture


# ===================================================================== plots (optional)
matplotlib = pytest.importorskip("matplotlib", reason="plot tests need matplotlib")


def test_plots_are_generated(tmp_path):
    from imbalance.plots import plot_all
    rec = synth("M", seconds=6.0, imbalance={1.0: 0.05})
    diag = analyze_recording(rec, wheels=wheels_at(0.60), speed_mps=SPEED_100KMH,
                             source="plots")
    res = preprocess(rec)
    specs = compute_spectra(res, primary_axis="az")
    out = plot_all(diag, specs, str(tmp_path), fmax=diag.band_scanned_hz[1], stem="t")
    pngs = [p for p, _ in out if p]
    assert len(pngs) >= 2
    for p in pngs:
        assert os.path.getsize(p) > 5000
    assert any("per-segment" in os.path.basename(p) for p, _ in out if p)
    assert all(cap for _, cap in out)


def test_report_embeds_the_plots(tmp_path):
    from imbalance.plots import plot_all
    rec = synth("M", seconds=6.0, imbalance={1.0: 0.05})
    diag = analyze_recording(rec, wheels=wheels_at(0.60), speed_mps=SPEED_100KMH,
                             source="plots-md")
    specs = compute_spectra(preprocess(rec), primary_axis="az")
    out = plot_all(diag, specs, str(tmp_path), stem="t")
    md = render_markdown(diag, captions=[c for _, c in out],
                         plot_paths=[p for p, _ in out if p])
    for p, _ in out:
        if p:
            assert os.path.basename(p) in md


# ===================================================================== CLI
CLI = [sys.executable, "-m", "imbalance.analyze"]


def _run_cli(args, cwd=REPO):
    return subprocess.run(CLI + args, cwd=str(cwd), capture_output=True, text=True)


def test_cli_end_to_end_on_a_capture_file(tmp_path):
    """Acceptance: the CLI runs on a capture file written by the production writer."""
    # a capture produced through the streaming writer the firmware uses, not save()
    header = ic.CaptureHeader(
        fs_nominal=1000.0, mode="M", accel_fsr_g=16, gyro_fsr_dps=2000.0,
        device="MPU-9250",
        notes=dict(sensor="MPU-9250", who_am_i="0x71", band_hz=150.0,
                   wheel=dict(diameter_m=0.66, corner="front-left", count=4)))
    cap = tmp_path / "cartg-01" / "2026-10-15" / "20261015T141205Z_M_imu003.imucap"
    cap.parent.mkdir(parents=True)
    rng = np.random.default_rng(11)
    fs, sec, f = 1000.0, 12.0, F_ROT
    with ic.RecordingWriter(str(cap), header, flush_every=1000) as w:
        for i in range(int(fs * sec)):
            t = i / fs
            az = 1.0 + 0.05 * math.cos(2 * math.pi * f * t) + rng.normal(0, 0.0015)
            ay = 0.35 * 0.05 * math.sin(2 * math.pi * f * t) + rng.normal(0, 0.0015)
            ax = rng.normal(0, 0.0015)
            to_lsb = lambda g: int(round(g * 16384))          # noqa: E731
            w.add(t_us=int(t * 1e6), accel_lsb=[to_lsb(ax), to_lsb(ay), to_lsb(az)],
                  gyro_lsb=[0, 0, 0], temp_c=25.0)
    assert cap.stat().st_size > 20000

    out = tmp_path / "out"
    r = _run_cli([str(cap), "--speed", f"{SPEED_100KMH:.6f}",
                  "--wheel", "front-left=0.660", "--outdir", str(out)])
    assert r.returncode == 0, r.stderr
    assert "VERDICT" in r.stdout
    assert "mode M" in r.stdout or "/ 0-150 Hz" in r.stdout
    jp = out / "20261015T141205Z_M_imu003.diagnosis.json"
    mp = out / "20261015T141205Z_M_imu003.diagnosis.md"
    assert jp.exists() and mp.exists()
    d = json.loads(jp.read_text())
    assert d["mode"] == "M" and d["band_hz"] == 150.0
    assert d["wheel_diameter_m"] == pytest.approx(0.66)
    assert d["dominant"] is not None
    assert abs(d["dominant"]["freq_hz"] - F_ROT) <= d["df_hz"]
    # 14.740 Hz is not a 0.660 m wheel's rotation frequency (13.40 Hz), so the
    # pipeline must not name front-left: the answer is the three 0.600 m corners.
    assert d["dominant"]["corner"] is None
    assert sorted(d["dominant"]["candidates"]) == ["front-right", "rear-left", "rear-right"]
    assert "mode **M**" in mp.read_text()
    if matplotlib:                                        # plots written too
        assert (out / "20261015T141205Z_M_imu003-welch-psd.png").exists()


def test_cli_synthetic_dry_run_writes_a_known_answer(tmp_path):
    out = tmp_path / "syn"
    cap = tmp_path / "syn.imucap"
    r = _run_cli(["--synthetic", "--mode", "M", "--seconds", "10",
                  "--f-rot", str(F_ROT), "--imbalance", "1x=0.05",
                  "--wheel", "front-left=0.66", "--wheel", "front-right=0.60",
                  "--wheel", "rear-left=0.60", "--wheel", "rear-right=0.60",
                  "--speed", f"{SPEED_100KMH:.6f}", "--save-capture", str(cap),
                  "--outdir", str(out)])
    assert r.returncode == 0, r.stderr
    assert cap.exists()
    d = json.loads((out / "synthetic.diagnosis.json").read_text())
    # 14.740 Hz is not a 0.66 m wheel's rotation frequency, so the pipeline must
    # NOT name front-left here: it names the three 0.60 m corners as candidates.
    assert d["dominant"]["corner"] is None
    assert sorted(d["dominant"]["candidates"]) == ["front-right", "rear-left", "rear-right"]
    assert abs(d["dominant"]["freq_refined_hz"] - F_ROT) <= d["df_hz"]
    # with the tone at FL's own frequency instead, the corner IS named
    fl_hz = SPEED_100KMH / (math.pi * 0.66)
    d2out = tmp_path / "syn2"
    r2 = _run_cli(["--synthetic", "--mode", "M", "--seconds", "10",
                   "--f-rot", f"{fl_hz:.6f}", "--imbalance", "1x=0.05",
                   "--wheel", "front-left=0.66", "--wheel", "front-right=0.60",
                   "--wheel", "rear-left=0.60", "--wheel", "rear-right=0.60",
                   "--speed", f"{SPEED_100KMH:.6f}", "--outdir", str(d2out)])
    assert r2.returncode == 0, r2.stderr
    d2 = json.loads((d2out / "synthetic.diagnosis.json").read_text())
    assert d2["dominant"]["corner"] == "front-left"


def test_cli_is_reproducible(tmp_path):
    """Same input => byte-identical report (only the timestamp differs)."""
    cap = tmp_path / "r.imucap"
    ic.save(str(cap), synth("M", seconds=5.0, imbalance={1.0: 0.05}))
    outs = []
    for n in ("a", "b"):
        d = tmp_path / n
        r = _run_cli([str(cap), "--speed", f"{SPEED_100KMH:.6f}",
                      "--wheel", "front-left=0.60", "--outdir", str(d)])
        assert r.returncode == 0, r.stderr
        js = json.loads((d / "r.diagnosis.json").read_text())
        js.pop("analysed_at")
        outs.append(json.dumps(js, sort_keys=True))
    assert outs[0] == outs[1]


def test_cli_reports_bad_input_with_exit_2(tmp_path):
    r = _run_cli([str(tmp_path / "nope.imucap")])
    assert r.returncode == 2
    assert "cannot read" in r.stderr

    junk = tmp_path / "junk.imucap"
    junk.write_bytes(b"not a capture at all\n" + b"\x00" * 100)
    r = _run_cli([str(junk)])
    assert r.returncode == 2

    tiny = tmp_path / "tiny.imucap"
    ic.save(str(tiny), synth("M", seconds=0.02))
    r = _run_cli([str(tiny)])
    assert r.returncode == 2
    assert "analysis failed" in r.stderr


def test_cli_rejects_malformed_arguments(tmp_path):
    cap = tmp_path / "r.imucap"
    ic.save(str(cap), synth("M", seconds=2.0))
    assert _run_cli([str(cap), "--wheel", "front-left"]).returncode != 0
    assert _run_cli([str(cap), "--rotational-channel", "gz:furlongs"]).returncode != 0
    r = _run_cli([])
    assert r.returncode == 2 and "synthetic" in r.stderr


def test_cli_exclude_order_and_quiet(tmp_path):
    cap = tmp_path / "r.imucap"
    ic.save(str(cap), synth("M", seconds=8.0, imbalance={1.0: 0.05}))
    out = tmp_path / "o"
    r = _run_cli([str(cap), "--speed", f"{SPEED_100KMH:.6f}",
                  "--wheel", "front-left=0.60", "--exclude-order", "1",
                  "--outdir", str(out), "--quiet"])
    assert r.returncode == 0, r.stderr
    assert len(r.stdout.strip().splitlines()) == 1
    assert "excluded" in r.stdout


def test_cli_no_plots_flag(tmp_path):
    cap = tmp_path / "r.imucap"
    ic.save(str(cap), synth("M", seconds=4.0, imbalance={1.0: 0.05}))
    out = tmp_path / "o"
    r = _run_cli([str(cap), "--speed", f"{SPEED_100KMH:.6f}",
                  "--wheel", "front-left=0.60", "--outdir", str(out), "--no-plots"])
    assert r.returncode == 0, r.stderr
    assert not list(out.glob("*.png"))
    assert (out / "r.diagnosis.json").exists()

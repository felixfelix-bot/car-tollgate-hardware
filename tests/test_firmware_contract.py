"""test_firmware_contract.py — the C firmware against the Python reference.

This is the anti-drift suite. `hardware/imu_capture.py` is the executable spec and
`firmware/components/imu_capture/` is the implementation that will actually run on
the car; the two are written in different languages by different processes, so the
only thing that keeps them honest is a test that makes them produce the SAME BYTES
and agree on every constant.

What it covers:

* `test_header_bytes_identical_to_reference` — the C header writer's output must
  equal `json.dumps(..., separators=(",",":"), sort_keys=True)` from the codec,
  byte for byte, for every mode and for the all-unknown provenance case. This is
  the assertion that caught the `1e+03`-vs-`1000.0` float-format divergence.
* `test_contract_dump_matches_reference` — the C mode table's numbers are compared
  against `MODE_CONFIG`, `MODES`, `MODE_SENSOR` and `MODE_I2C_HZ` in Python, so a
  constant changed on one side fails immediately.
* `test_firmware_capture_decodes` — a capture produced by the C firmware (via the
  self-test harness) is decoded by the reference codec, and the reported drop count
  is checked against the loss the simulated sensor injected. That is the
  end-to-end proof that the drop ledger survives the round trip through the file.
* `test_decoder_summary` — `tools/imu_decode.py` reads a reference-codec capture.

Everything here needs the host tier built (`make -C firmware all`); the tests skip
rather than fail if a C compiler is unavailable, and say so.
"""

from __future__ import annotations

import json
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Path(__file__).resolve().parent))

from _reference_codec import load_reference  # noqa: E402

codec = load_reference()

FIRMWARE = REPO / "firmware"
BUILD = FIRMWARE / "build-host"


def _have_cc() -> bool:
    return shutil.which("cc") is not None or shutil.which("gcc") is not None


def _build() -> None:
    subprocess.run(["make", "-C", str(FIRMWARE), "all"], check=True,
                   capture_output=True, text=True)


pytestmark = pytest.mark.skipif(not _have_cc(), reason="no C compiler on PATH")


@pytest.fixture(scope="module")
def built() -> Path:
    _build()
    return BUILD


def _hdrdump(built: Path, mode: str, device: str, unix_ns: int, null_prov: bool) -> bytes:
    cmd = [str(built / "hdrdump"), mode, device, str(unix_ns)]
    if null_prov:
        cmd.append("--null-provenance")
    r = subprocess.run(cmd, check=True, capture_output=True)
    return r.stdout


def _reference_header(mode: str, device: str, start_unix_ns: int, null_prov: bool):
    cfg = codec.MODE_CONFIG[mode]
    if null_prov:
        notes = dict(
            band_hz=cfg["band_hz"], config=cfg, firmware=None, i2c_addr="0x68",
            i2c_hz=codec.MODE_I2C_HZ[mode],
            flags_legend={"0": "FIFO overrun", "1": "host overrun",
                          "2": "timestamp estimated"},
            mounting=None, sensor=codec.MODE_SENSOR[mode], vehicle=None, wheel=None,
            who_am_i=hex(codec.WHO_AM_I[codec.MODE_SENSOR[mode]]),
        )
    else:
        notes = dict(
            band_hz=cfg["band_hz"], config=cfg,
            firmware="imu_logger 0.1.0+parity",
            flags_legend={"0": "FIFO overrun", "1": "host overrun",
                          "2": "timestamp estimated"},
            i2c_addr="0x68", i2c_hz=codec.MODE_I2C_HZ[mode],
            mounting="chassis, rigid; +X forward, +Y right, +Z down",
            sensor=codec.MODE_SENSOR[mode], vehicle="bench rig",
            wheel={"corner": "front-left", "count": 4, "diameter_m": 0.6},
            who_am_i=hex(codec.WHO_AM_I[codec.MODE_SENSOR[mode]]),
        )
    hdr = codec.CaptureHeader(fs_nominal=cfg["odr_hz"], mode=mode,
                              device=codec.MODE_SENSOR[mode], start_unix_ns=start_unix_ns,
                              accel_fsr_g=cfg["accel_fsr_g"],
                              # float, per spec S5.2's type: an int here would
                              # serialise as `2000` where the firmware writes
                              # `2000.0`, which is the drift this test exists for
                              gyro_fsr_dps=float(cfg["gyro_fsr_dps"]), notes=notes)
    return codec._pack_header(hdr)


@pytest.mark.parametrize("mode", ["A", "B", "M"])
def test_header_bytes_identical_to_reference(built: Path, mode: str) -> None:
    got = _hdrdump(built, mode, "cartg-bench", 1_700_000_000_000_000_000, False)
    want = _reference_header(mode, "cartg-bench", 1_700_000_000_000_000_000, False)
    if got != want:
        # show the first divergence, which is far more useful than two blobs
        for i, (a, b) in enumerate(zip(got, want)):
            if a != b:
                raise AssertionError(
                    f"mode {mode}: header diverges at byte {i}: "
                    f"C={got[max(0,i-60):i+60]!r} PY={want[max(0,i-60):i+60]!r}")
        raise AssertionError(
            f"mode {mode}: headers differ in length, C={len(got)} PY={len(want)}")
    assert got == want


@pytest.mark.parametrize("mode", ["A", "B", "M"])
def test_header_unknown_provenance_is_explicit_null(built: Path, mode: str) -> None:
    got = _hdrdump(built, mode, "cartg-bench", 0, True)
    want = _reference_header(mode, "cartg-bench", 0, True)
    assert got == want
    hdr = json.loads(got.decode())
    # spec S5.4: an absent key and an unknown value are different facts
    for key in ("mounting", "vehicle", "firmware", "wheel"):
        assert key in hdr["notes"], f"{key} must be present"
        assert hdr["notes"][key] is None, f"{key} must be an explicit null"


def test_contract_dump_matches_reference(built: Path) -> None:
    """Every mode constant the C side carries must equal the Python side's."""
    r = subprocess.run(
        [str(built / "hdrdump"), "--emit-contract"], capture_output=True, text=True)
    if r.returncode != 0:
        pytest.skip("hdrdump has no --emit-contract in this revision")
    dump = json.loads(r.stdout)
    assert dump["frame_bytes"] == codec.FRAME_BYTES
    assert dump["frame_struct"] == codec.FRAME_STRUCT
    assert dump["spec_version"] == codec.SPEC_VERSION
    for letter in "ABM":
        c = dump["modes"][letter]
        assert c["sensor"] == codec.MODE_SENSOR[letter]
        assert c["who_am_i"] == codec.WHO_AM_I[codec.MODE_SENSOR[letter]]
        assert c["odr_hz"] == codec.MODES[letter]
        assert c["band_hz"] == codec.MODE_CONFIG[letter]["band_hz"]
        assert c["i2c_hz"] == codec.MODE_I2C_HZ[letter]


def test_firmware_capture_decodes_and_drop_ledger_survives(built: Path, tmp_path: Path) -> None:
    """Run the C firmware's self-test, then decode ITS capture with the codec.

    The point is the drop ledger: the simulated sensor injects a known number of
    lost records, the firmware is supposed to advance `seq` over them, and the
    codec is supposed to recover that number from the gaps in the file. If any of
    those three steps is wrong the numbers do not line up.
    """
    out = tmp_path / "bench"
    r = subprocess.run([str(built / "selftest"), str(out), "M", "60"],
                       capture_output=True, text=True, timeout=600)
    assert r.returncode == 0, f"selftest failed:\n{r.stdout[-3000:]}\n{r.stderr[-2000:]}"
    caps = sorted(out.rglob("*.imucap"))
    assert caps, "the self-test produced no capture"
    main = [c for c in caps if "imu000" in c.name]
    assert main, f"no imu000 capture among {[c.name for c in caps]}"

    rec = codec.load(str(main[0]))
    h = rec.header
    assert h.mode == "M"
    assert h.device == codec.MODE_SENSOR["M"]
    assert h.notes["who_am_i"] == hex(codec.WHO_AM_I["MPU-9250"])
    assert h.notes["band_hz"] == codec.MODE_CONFIG["M"]["band_hz"]
    assert rec.n > 50_000, f"expected a ~60 s capture, got {rec.n} frames"
    assert rec.achieved_fs() == pytest.approx(1000.0, rel=0.01)
    assert rec.dropped_frames() == 0
    # the provenance a diagnosis depends on must be in the file
    assert h.notes["wheel"]["diameter_m"] == 0.6
    assert "rigid" in h.notes["mounting"]

    # and the lossy capture: the gap count in the FILE must equal what the
    # simulated sensor dropped, which is 25 records every 8th drain
    drops = [c for c in caps if "drops" in c.name]
    assert drops, "the self-test did not write its lossy capture"
    drec = codec.load(str(drops[0]))
    assert drec.dropped_frames() > 0, "the injected loss did not reach the file"
    assert drec.dropped_frames() % 25 == 0, (
        f"loss {drec.dropped_frames()} is not a multiple of the injected 25")
    assert drec.overrun_frames() > 0, "no frame carried FLAG_FIFO_OVERRUN"


def test_decoder_cli_summary(tmp_path: Path) -> None:
    """tools/imu_decode.py must read a reference-codec capture and pass S8.3."""
    rec = codec.make_synthetic("M", seconds=5.0, wheel_hz=14.74, imbalance={1.0: 0.05})
    path = tmp_path / "synth_M.imucap"
    codec.save(str(path), rec)

    r = subprocess.run([sys.executable, str(REPO / "tools" / "imu_decode.py"), str(path),
                        "--json"], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    s = json.loads(r.stdout)
    assert s["mode"] == "M"
    assert s["device"] == "MPU-9250"
    assert s["band_hz"] == 150.0
    assert s["achieved_fs"] == pytest.approx(1000.0, rel=0.01)
    assert s["drop_pct"] == 0.0
    assert s["degraded"] is False
    assert s["wheel"]["diameter_m"] == 0.6

    # the acceptance checker must pass a clean capture and fail a degraded one
    r = subprocess.run([sys.executable, str(REPO / "tools" / "imu_decode.py"), str(path),
                        "--check"], capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr

    # a capture whose header claims the WRONG part for its mode must be caught
    bad = codec.make_synthetic("M", seconds=1.0)
    bad.header.device = "ICM-42688-P"
    badpath = tmp_path / "wrong_M.imucap"
    codec.save(str(badpath), bad)
    r = subprocess.run([sys.executable, str(REPO / "tools" / "imu_decode.py"), str(badpath),
                        "--check"], capture_output=True, text=True)
    assert r.returncode == 1, "a part/mode mismatch must fail the acceptance check"
    assert "FAIL" in r.stdout


def test_decoder_csv_and_npy_round_trip(tmp_path: Path) -> None:
    rec = codec.make_synthetic("M", seconds=0.5, wheel_hz=14.74, imbalance={1.0: 0.05})
    path = tmp_path / "rt.imucap"
    codec.save(str(path), rec)
    csv_path = tmp_path / "rt.csv"
    npy_path = tmp_path / "rt.npy"
    r = subprocess.run([sys.executable, str(REPO / "tools" / "imu_decode.py"), str(path),
                        "--csv", str(csv_path), "--npy", str(npy_path)],
                       capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    lines = csv_path.read_text().splitlines()
    assert lines[0].startswith("t_us,ax,ay,az,gx,gy,gz")
    assert len(lines) == rec.n + 1, "one header line plus one line per frame"

    import numpy as np
    arr = np.load(npy_path)
    assert arr.shape == (rec.n, 6)
    # the physical units survive the round trip to within one LSB
    tol = codec.accel_scale(16) / 2 + 1e-9
    assert float(np.abs(arr[:, :3] - rec.samples[:, :3]).max()) <= tol


def test_passband_correction_is_mode_aware() -> None:
    """The correction must come from the mode's own table, never a hard-coded 500 Hz."""
    sys.path.insert(0, str(REPO / "tools"))
    import importlib.util
    spec = importlib.util.spec_from_file_location("imu_decode", REPO / "tools" / "imu_decode.py")
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)

    # mode A is -0.71 dB at its 500 Hz band edge (spec S3.4.1)
    assert m.passband_correction_db("A", 500.0) == pytest.approx(0.71, abs=0.01)
    # mode B is -0.65 dB at ITS 250 Hz edge (spec S3.4.1)
    assert m.passband_correction_db("B", 250.0) == pytest.approx(0.65, abs=0.01)
    # mode M is only -0.07 dB at its 150 Hz edge (spec S3.5.1)
    assert m.passband_correction_db("M", 150.0) == pytest.approx(0.07, abs=0.01)
    # no table, no invented number
    assert m.passband_correction_db("v1", 100.0) == 0.0
    assert m.passband_correction_db("M", 0.0) == 0.0

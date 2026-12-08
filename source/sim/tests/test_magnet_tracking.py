import numpy as np
import pytest

from model.magnet_tracking import fit_time_offset, read_serial_log, unwrap_periodic


def test_unwrap_recovers_fast_spin_seen_modulo_90_with_gaps():
    t = np.arange(0, 6, 1 / 60)
    true = np.where(t < 1, 0.0, 240.0 * (t - 1)) - 200.0 * np.clip(t - 4, 0, None) * 2.4
    seen = true % 90.0
    seen[200:206] = np.nan            # six missing frames while spinning
    out = unwrap_periodic(t, seen, 90.0)
    ok = ~np.isnan(seen)
    assert np.isnan(out[203])
    assert np.allclose(out[ok] - out[0], true[ok] - true[0], atol=1e-9)


def test_fit_time_offset_recovers_offset_and_scale():
    t_log = np.arange(0, 100, 0.1)
    x_log = 10 * np.sin(t_log / 3.0) + 0.05 * t_log
    t_vid = np.arange(0, 60, 1 / 60)
    px = 11.0 * np.interp(t_vid + 31.2, t_log, x_log) + 500.0
    fit = fit_time_offset(t_vid, px, t_log, x_log, np.arange(20, 40, 0.01))
    assert fit["offset"] == pytest.approx(31.2, abs=0.011)
    assert fit["scale"] == pytest.approx(11.0, rel=1e-3)
    assert fit["rms"] < 0.05


def test_read_serial_log_keeps_last_boot_and_signs_spin(tmp_path):
    p = tmp_path / "log.md"
    p.write_text("time\\_ms,x\\_mm,y\\_mm,spin\\_rpm,spin\\_dir  \n100,0.00,0.00,0.00,stop  \n200,1.00,0.00,5.00,CW  \n"
                 "100,0.00,0.00,0.00,stop  \n\\# position reset to center  \n200,-0.50,0.00,30.00,CCW  \n300,0.50,0.00,30.00,CW\n")
    log = read_serial_log(p)
    assert np.allclose(log["t"], [0.1, 0.2, 0.3])
    assert np.allclose(log["x_mm"], [0.0, -0.5, 0.5])
    assert np.allclose(log["rpm"], [0.0, -30.0, 30.0])     # CW positive, CCW negative
    assert log["resets"] == [0.1]                          # time of the last row before each "#" marker

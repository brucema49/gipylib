from types import SimpleNamespace

import numpy as np

from src.core.gnss.rtklib.rtkcmn import prn2sat, uGNSS
from src.core.tc.tc_measurement import SppTcMeas
from src.core.tc.tc_state_index import TcStateIndex


def _cfg():
    return {
        "ins": {},
        "gnss": {
            "nf": 1,
            "gnss_t": ["GPS", "GLO", "GAL", "BDS"],
        },
    }


def test_spp_clock_block_matches_rtklib_constellation_layout():
    si = TcStateIndex.from_config(_cfg(), mode="spp")

    # The bundled pntpos uses GPS common clock plus GLO/GAL/BDS biases.
    assert si.clk_bias == 15
    assert si.dim == 19


def test_spp_clock_column_is_independent_for_glo_gal_bds():
    meas = SppTcMeas(_cfg())

    assert meas._sys_clk_offset(prn2sat(uGNSS.GPS, 1)) == 0
    assert meas._sys_clk_offset(prn2sat(uGNSS.GLO, 1)) == 1
    assert meas._sys_clk_offset(prn2sat(uGNSS.GAL, 1)) == 2
    assert meas._sys_clk_offset(prn2sat(uGNSS.BDS, 1)) == 3


def test_spp_measurement_accepts_configured_non_gps_systems(monkeypatch):
    """SPP-TC must use configured multi-system observations after init."""
    import src.core.tc.tc_measurement as tc_measurement

    gps = prn2sat(uGNSS.GPS, 1)
    gal = prn2sat(uGNSS.GAL, 1)
    obs = SimpleNamespace(
        sat=np.array([gps, gal]),
        P=np.array([[20_000_000.0], [20_000_001.0]]),
        L=np.zeros((2, 1)),
        D=np.zeros((2, 1)),
        S=np.full((2, 1), 50.0),
        t=SimpleNamespace(time=0, sec=0.0),
    )
    nav = SimpleNamespace(
        nf=1,
        efact=np.ones(uGNSS.GNSSMAX),
        ion=np.zeros(8),
        elmin=0.0,
        excsats=[],
        gnss_t=[uGNSS.GPS, uGNSS.GLO, uGNSS.GAL, uGNSS.BDS],
        freq=[1.57542e9],
        sysprn={gps: (uGNSS.GPS, 1), gal: (uGNSS.GAL, 1)},
        obs_idx=[{uGNSS.GPS: 0, uGNSS.GAL: 0}],
    )
    state = SimpleNamespace(
        pos_e=np.array([0.0, 0.0, 0.0]),
        vel_e=np.zeros(3),
        C_b_e=np.eye(3),
        leverarm=np.zeros(3),
    )
    rs = np.array([
        [21_000_000.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        [0.0, 21_000_000.0, 0.0, 0.0, 0.0, 0.0],
    ])
    monkeypatch.setattr(
        tc_measurement, "satposs",
        lambda _obs, _nav: (rs, np.zeros(2), np.zeros(2), np.zeros(2, dtype=int)),
    )
    monkeypatch.setattr(
        tc_measurement, "geodist",
        lambda sat_pos, receiver: (float(np.linalg.norm(sat_pos - receiver)),
                                    (sat_pos - receiver) /
                                    np.linalg.norm(sat_pos - receiver)),
    )
    monkeypatch.setattr(
        tc_measurement, "satazel",
        lambda _pos, _los: (0.0, np.pi / 2),
    )
    monkeypatch.setattr(
        tc_measurement, "prange",
        lambda _nav, _obs, i: float(obs.P[i, 0]),
    )
    monkeypatch.setattr(
        tc_measurement, "ionmodel", lambda *_args: 0.0,
    )
    monkeypatch.setattr(
        tc_measurement, "tropmodel", lambda *_args: (0.0, 0.0, 0.0),
    )
    monkeypatch.setattr(
        tc_measurement, "tropmapf", lambda *_args: (0.0, 0.0),
    )

    si = TcStateIndex.from_config(_cfg(), mode="spp")
    v, H, _R, info = SppTcMeas(_cfg()).build(state, obs, nav, si,
                                               x=np.zeros(si.dim))

    assert set(info["sats"]) == {gps, gal}
    gal_row = info["sats"].index(gal)
    assert H[gal_row, si.clk_bias + 2] == 1.0
    # RTKLIB's non-GPS model is GPS common clock + constellation bias.
    assert H[gal_row, si.clk_bias + 0] == 1.0
    assert len(v) == 2

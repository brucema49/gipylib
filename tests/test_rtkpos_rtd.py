"""RTD measurement-model regressions against RTKLIB."""
from types import SimpleNamespace

import numpy as np
import pytest

from src.core.gnss.rtklib_config_adapter import build_params
from src.core.gnss.rtklib.rtkcmn import satexclude, uGNSS
from src.core.gnss.rtklib.rtkpos import ddcov, ddres, varerr


def test_cnr_weighting_enters_nominal_double_difference_covariance():
    gnss = dict.fromkeys((
        "maxinno", "maxcode", "maxage", "maxout", "thresdop", "thresslip",
        "accelh", "accelv", "prnbias", "sig_p0", "sig_v0", "sig_n0", "armode",
        "thresar", "thresar1", "glo_hwbias", "elmaskar", "var_holdamb", "minfix",
        "minfixsats", "minholdsats", "mindropsats", "sing_p0", "sing_v0", "sing_elmin",
    ), 0)
    gnss.update(nf=1, pmode="kinematic", filtertype="forward", use_sing_pos=False,
                elmin=7, cnr_min=[0, 0], interp_base=False, eratio=[300, 100],
                snrmax=45, err_base=.003, err_el=.003, err_satclk=5e-12,
                efact_gps=1, efact_glo=1.5, efact_gal=1, gnss_t=["GPS"],
                freq_table=[1575.42e6, 1176.45e6], dfreq_glo=[562500, 437500],
                freq_ix0={"GPS": 0}, freq_ix1={"GPS": 1},
                rb=[0, 0, 0], rr_f=[0]*6, rr_b=[0]*6)
    disabled = build_params(gnss)
    assert disabled["err"][4] == 0
    gnss["err_snr"] = .002
    enabled = build_params(gnss)
    nav = SimpleNamespace(nf=1, eratio=enabled["eratio"],
                          efact=enabled["efact"], snrmax=enabled["snrmax"],
                          err=np.array(enabled["err"]))
    base = varerr(nav, uGNSS.GPS, np.pi/4, 1, 0, 0, 45, 45)
    weak = varerr(nav, uGNSS.GPS, np.pi/4, 1, 0, 0, 25, 45)
    assert weak - base == pytest.approx((300*.002)**2 * (100-1))
    r = ddcov([2], 1, np.array([base, base]), np.array([base, weak]), 2)
    assert r[0, 1] == pytest.approx(base)
    assert r[1, 1] > r[0, 0]
    nav.err = np.array(disabled["err"])
    assert varerr(nav, uGNSS.GPS, np.pi/4, 1, 0, 0, 25, 45) == pytest.approx(
        varerr(nav, uGNSS.GPS, np.pi/4, 1, 0, 0, 45, 45))
    for value in (-.001, np.nan, np.inf):
        gnss["err_snr"] = value
        with pytest.raises(ValueError, match="err_snr"):
            build_params(gnss)


def test_rtd_ddres_position_jacobian_uses_rover_line_of_sight_only():
    """The DD position derivative must match RTKLIB's rover-only formula."""
    maxsat = uGNSS.MAXSAT
    nav = SimpleNamespace(
        nf=1,
        gnss_t=[uGNSS.GPS],
        na=9,
        nx=9 + maxsat,
        sig_n0=30.0,
        maxinno=[1.0, 30.0],
        efact={uGNSS.GPS: 1.0},
        eratio=[100.0, 100.0],
        err=np.array([0.0, 0.003, 0.003, 0.0, 0.0, 0.0, 5e-12]),
        snrmax=45.0,
        rcvstd=np.zeros((maxsat, 2)),
        SNR_rover=np.full((maxsat, 1), 45.0),
        SNR_base=np.full((maxsat, 1), 45.0),
        vsat=np.zeros((maxsat, 1), dtype=int),
        rejc=np.zeros((maxsat, 1), dtype=int),
        slip=np.zeros((maxsat, 1), dtype=int),
        lock=np.zeros((maxsat, 1), dtype=int),
        glo_hwbias=0.0,
        dfreq_glo=[0.5625e6, 0.4375e6],
        sysprn={1: (uGNSS.GPS, 1), 2: (uGNSS.GPS, 2)},
        obs_idx=[{uGNSS.GPS: 0}, {uGNSS.GPS: 1}],
        freq=[1.57542e9, 1.17645e9],
    )
    sats = np.array([1, 2])
    rover_los = np.array([[0.1, 0.2, 0.3], [0.4, 0.5, 0.6]])
    base_los = np.array([[0.7, 0.8, 0.9], [0.2, 0.1, 0.0]])

    _, H, _ = ddres(
        nav,
        np.zeros(nav.nx),
        np.eye(nav.nx),
        np.array([[0.0, 10.0], [0.0, 20.0]]),
        base_los,
        np.array([[0.0, 30.0], [0.0, 40.0]]),
        rover_los,
        sats,
        np.deg2rad([30.0, 60.0]),
        0.0,
        None,
        use_phase=False,
    )

    # Satellite 2 is the elevation reference. RTKLIB uses -e_rover(ref) +
    # e_rover(other), never the base-station line-of-sight vector.
    assert np.allclose(H[:3, 0], -rover_los[1] + rover_los[0])


def test_nav_gnss_t_filters_spp_and_relative_position_satellites():
    """The YAML constellation list must have RTKLIB navsys semantics."""
    nav = SimpleNamespace(
        gnss_t=[uGNSS.GPS, uGNSS.BDS],
        excsats=[],
    )

    gps_sat = uGNSS.GPS + 1
    gal_sat = uGNSS.GPSMAX + uGNSS.GLOMAX + 1
    bds_sat = uGNSS.GPSMAX + uGNSS.GLOMAX + uGNSS.GALMAX + 1

    assert satexclude(gps_sat, 0.0, 0, nav) == 0
    assert satexclude(bds_sat, 0.0, 0, nav) == 0
    assert satexclude(gal_sat, 0.0, 0, nav) == 1

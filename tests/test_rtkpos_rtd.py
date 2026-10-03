"""RTD measurement-model regressions against RTKLIB."""
from types import SimpleNamespace

import numpy as np

from src.core.gnss.rtklib.rtkcmn import satexclude, uGNSS
from src.core.gnss.rtklib.rtkpos import ddres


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

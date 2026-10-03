import importlib.util
from pathlib import Path

import numpy as np


def _load_error_ignav_module():
    path = Path(__file__).parents[1] / "data" / "plot" / "error-ignav.py"
    spec = importlib.util.spec_from_file_location("error_ignav_plot", path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def test_integer_second_selection_uses_nearest_time_and_ignores_qins():
    module = _load_error_ignav_module()
    week = np.array([2046, 2046, 2046, 2046, 2046], dtype=float)
    sow = np.array(
        [358082.990, 358082.996, 358083.006, 358084.004, 358084.006],
        dtype=float,
    )

    selected = module.select_integer_second_indices(week, sow)

    # 358082.996 is 4 ms from 358083, closer than 358083.006 (6 ms).
    # The selector has no Qins argument, so the result is independent of Qins.
    np.testing.assert_array_equal(selected, [1, 3])
    assert len(np.unique(selected)) == len(selected)


def test_integer_second_selection_breaks_ties_by_earlier_sample():
    module = _load_error_ignav_module()
    week = np.array([2046, 2046], dtype=float)
    sow = np.array([100.990, 101.010], dtype=float)

    selected = module.select_integer_second_indices(week, sow)

    np.testing.assert_array_equal(selected, [0])


def test_error_statistics_use_only_green_samples():
    module = _load_error_ignav_module()
    results = {
        "e_error": np.array([1.0, 100.0]),
        "n_error": np.array([2.0, 100.0]),
        "u_error": np.array([3.0, 100.0]),
    }
    green = np.array([True, False])

    stats = module.generate_error_statistics(results, green)

    assert stats["e"]["rmse"] == 1.0
    assert stats["n"]["rmse"] == 2.0
    assert stats["u"]["rmse"] == 3.0
    assert stats["hor"]["rmse"] == np.sqrt(5.0)
    assert stats["threeD"]["rmse"] == np.sqrt(14.0)


def test_ignav_file_selects_the_example_sample(tmp_path):
    module = _load_error_ignav_module()
    path = tmp_path / "rtktc.rslt"
    path.write_text(
        "% GPST x y z Q Qins\n"
        "2046 358082.990 1.0 2.0 3.0 2 3\n"
        "2046 358082.996 4.0 5.0 6.0 2 2\n"
        "2046 358083.006 7.0 8.0 9.0 2 3\n"
        "2046 358084.004 10.0 11.0 12.0 2 2\n",
        encoding="utf-8",
    )

    data = module.read_ignav_rslt(path)
    selected = module.select_integer_second_indices(data["week"], data["sow"])
    example = np.flatnonzero(
        np.isclose(data["sow"], 358082.996, rtol=0.0, atol=1e-9)
    )

    np.testing.assert_allclose(data["xyz"],
                               [[1, 2, 3], [4, 5, 6], [7, 8, 9], [10, 11, 12]])
    np.testing.assert_array_equal(selected, [1, 3])
    assert example.size == 1
    assert int(example[0]) in set(selected.tolist())


def test_time_window_indices_include_both_gp_st_endpoints():
    module = _load_error_ignav_module()
    week = np.array([2045, 2046, 2046, 2046, 2046], dtype=float)
    sow = np.array([359999.9, 358999.999, 359000.0, 359100.0, 359100.001])

    selected = module.select_time_window_indices(
        week, sow, start_week=2046, start_sec=359000,
        end_week=2046, end_sec=359100,
    )

    np.testing.assert_array_equal(selected, [2, 3])


def test_truth_xyz_is_linearly_interpolated_at_evaluation_times():
    module = _load_error_ignav_module()
    truth_time = np.array([0.0, 1.0, 2.0])
    truth_xyz = np.array(
        [[0.0, 10.0, 20.0], [10.0, 30.0, 50.0], [20.0, 50.0, 80.0]]
    )
    query_time = np.array([0.5, 1.5])

    interpolated = module.interpolate_truth_xyz(truth_time, truth_xyz, query_time)

    np.testing.assert_allclose(
        interpolated,
        [[5.0, 20.0, 35.0], [15.0, 40.0, 65.0]],
    )

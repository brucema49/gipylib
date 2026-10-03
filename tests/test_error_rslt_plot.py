import importlib.util
from datetime import datetime, timedelta
from pathlib import Path

import numpy as np


def _load_error_rslt_module():
    path = Path(__file__).parents[1] / "data" / "plot" / "error-rslt.py"
    spec = importlib.util.spec_from_file_location("error_rslt_plot", path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def test_read_eval_file_preserves_all_qins_states(tmp_path):
    module = _load_error_rslt_module()
    rslt = tmp_path / "sample.rslt"
    rslt.write_text(
        "% GPST latitude longitude height Q Qins ns\n"
        "2046 357453.000 34.2202 117.1439 40.0 5 0 0\n"
        "2046 357453.010 34.2202 117.1439 40.1 5 2 0\n"
        "2046 357454.000 34.2202 117.1439 40.2 5 3 4\n",
        encoding="utf-8",
    )

    result = module.read_eval_file(str(rslt), pos_type="llh")

    assert result is not None
    np.testing.assert_array_equal(result["qins"], [0, 2, 3])
    np.testing.assert_allclose(result["height"], [40.0, 40.1, 40.2])


def test_plot_uses_method_two_colors_for_qins_states(monkeypatch):
    module = _load_error_rslt_module()

    class FakeAxis:
        def __init__(self):
            self.scatter_calls = []

        def scatter(self, *args, **kwargs):
            self.scatter_calls.append((args, kwargs))

        def set_ylabel(self, *args, **kwargs):
            pass

        def grid(self, *args, **kwargs):
            pass

        def set_ylim(self, *args, **kwargs):
            pass

        def legend(self, *args, **kwargs):
            pass

        def text(self, *args, **kwargs):
            pass

        def set_title(self, *args, **kwargs):
            pass

        def set_xlabel(self, *args, **kwargs):
            pass

    class FakeFigure:
        def tight_layout(self):
            pass

        def savefig(self, *args, **kwargs):
            pass

    axes = [FakeAxis(), FakeAxis(), FakeAxis()]
    monkeypatch.setattr(module.plt, "subplots", lambda *args, **kwargs: (FakeFigure(), axes))
    monkeypatch.setattr(module.plt, "close", lambda *args, **kwargs: None)

    errors = {
        "datetime": np.array([0, 1, 2]),
        "qins": np.array([0, 2, 3]),
        "e_error": np.array([1.0, 2.0, 3.0]),
        "n_error": np.array([4.0, 5.0, 6.0]),
        "u_error": np.array([7.0, 8.0, 9.0]),
    }
    module.plot_enu_error_time_series(errors, {})

    for axis, base_color in zip(axes, ["#0072BD", "#D95319", "#77AC30"]):
        assert [call[1]["label"] for call in axis.scatter_calls] == [
            "Qins=0", "Qins=2", "Qins=3"
        ]
        assert [call[1]["color"] for call in axis.scatter_calls] == [
            base_color, "red", "green"
        ]
        np.testing.assert_array_equal(axis.scatter_calls[1][0][0], [1])


def test_interpolated_match_keeps_qins_for_error_plot():
    module = _load_error_rslt_module()
    start = datetime(2020, 1, 1)
    ref_data = {
        "datetime": np.array(
            [start + timedelta(seconds=i) for i in range(3)], dtype=object
        ),
        "x": np.array([1.0, 2.0, 3.0]),
        "y": np.array([4.0, 5.0, 6.0]),
        "z": np.array([7.0, 8.0, 9.0]),
    }
    eval_data = {
        "datetime": np.array([start + timedelta(seconds=t)
                              for t in (0.0, 0.5, 1.5)], dtype=object),
        "lat": np.array([34.0, 34.0, 34.0]),
        "lon": np.array([117.0, 117.0, 117.0]),
        "height": np.array([40.0, 40.0, 40.0]),
        "qins": np.array([0, 2, 3]),
    }

    matched, aligned = module.match_ref_to_eval_interp(ref_data, eval_data)

    assert aligned is not None
    np.testing.assert_array_equal(aligned["qins"], [0, 2, 3])
    np.testing.assert_allclose(matched["x"], [1.0, 1.5, 2.5])
    np.testing.assert_allclose(matched["y"], [4.0, 4.5, 5.5])
    np.testing.assert_allclose(matched["z"], [7.0, 7.5, 8.5])

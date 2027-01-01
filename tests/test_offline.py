import importlib.util
import itertools
from pathlib import Path
import sys
import types
from unittest.mock import patch
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from dataset_audit import audit
from embedded_mlp import evaluate_blend, load_models, predict

# The original supervisor imports pyserial at module import time. For a test
# that never opens the serial connection, a minimal stub is sufficient when
# pyserial is absent in an offline environment.
spec = importlib.util.spec_from_file_location("supervisor", ROOT / "python/ball_plate_fuzzy_supervisor_clean.py")
sup = importlib.util.module_from_spec(spec)
if importlib.util.find_spec("serial") is None:
    with patch.dict(sys.modules, {"serial": types.ModuleType("serial")}):
        spec.loader.exec_module(sup)
else:
    spec.loader.exec_module(sup)


def test_archive_numeric_rows():
    rows = list(audit())
    assert len(rows) == 43
    assert sum(r["numeric_rows"] for r in rows) == 35284
    assert all(r["invalid_rows"] == 0 for r in rows)


def test_networks_and_blended_output():
    models = load_models()
    assert set(models) == {"pid", "sf", "ismc"}
    for m in models.values():
        np.testing.assert_allclose(predict(m, m["scale_means"]),
                                   np.maximum(0, np.maximum(0, m["b1"]) @ m["W2"] + m["b2"]) @ m["W3"] + m["b3"])
    outputs, blend, angles = evaluate_blend([10, -5, 15, 2], [.16, .57, .27], models)
    np.testing.assert_allclose(blend, [.16, .57, .27] @ outputs)
    assert np.all((70 <= angles) & (angles <= 200))


def test_fuzzy_weights():
    for E, V, D in itertools.product(np.linspace(0, 1, 5), repeat=3):
        w = sup.weights_from(E, V, D)
        assert np.isfinite(w).all() and (w > 0).all()
        np.testing.assert_allclose(w.sum(), 1)
    assert sup.weights_from(0, 0, 0)[1] > sup.weights_from(0, 0, 0)[2]
    assert sup.weights_from(1, 1, 1)[2] > sup.weights_from(1, 1, 1)[1]


def test_features_and_smoother():
    features = sup.Features()
    smoother = sup.WeightSmoother()
    for i in range(10):
        E, V, D = features.update(.02*i, 10-i, 6, 2, -8)
        assert all(0 <= v <= 1 for v in (E,V,D))
        w = smoother.update(.02*i, sup.weights_from(E,V,D))
        assert np.all(w >= 0)
        np.testing.assert_allclose(w.sum(), 1)

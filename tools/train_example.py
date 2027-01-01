"""Optional NEW MLP training experiment on the supplied workbooks.

This is not the original training pipeline. The split is by worksheet, not
adjacent samples; only finite rows are retained. The historical filtering,
outlier selection and exact train/validation split were not supplied.
"""
import argparse
import json
from pathlib import Path

import numpy as np
from sklearn.model_selection import GroupShuffleSplit
from sklearn.neural_network import MLPRegressor
from sklearn.preprocessing import StandardScaler

from dataset_audit import FILES, ROOT, sessions


def train(controller, data_dir, output, epochs, seed):
    states, targets, groups = [], [], []
    for sheet, rows, _ in sessions(data_dir / FILES[controller]):
        a = np.asarray(rows)
        if len(a):
            states.append(a[:, 1:5])
            targets.append(a[:, 7:9])
            groups.extend([sheet] * len(a))
    x, y = np.vstack(states), np.vstack(targets)
    groups = np.array(groups)
    tr, va = next(GroupShuffleSplit(n_splits=1, test_size=0.2, random_state=seed).split(x, y, groups))
    scale = StandardScaler().fit(x[tr])
    model = MLPRegressor(hidden_layer_sizes=(16, 16), activation="relu", solver="adam",
                         max_iter=epochs, random_state=seed, early_stopping=False)
    model.fit(scale.transform(x[tr]), y[tr])
    error = model.predict(scale.transform(x[va])) - y[va]
    output.mkdir(parents=True, exist_ok=True)
    np.savez(output / f"{controller}_example.npz", means=scale.mean_, stds=scale.scale_,
             W1=model.coefs_[0], W2=model.coefs_[1], W3=model.coefs_[2],
             b1=model.intercepts_[0], b2=model.intercepts_[1], b3=model.intercepts_[2])
    report = {"provenance": "New illustrative training; not the paper's training result",
              "controller": controller, "seed": seed, "epochs": model.n_iter_,
              "training_sheets": sorted(set(groups[tr])), "validation_sheets": sorted(set(groups[va])),
              "training_rows": len(tr), "validation_rows": len(va),
              "validation_command_rmse_deg": np.sqrt(np.mean(error**2, axis=0)).tolist()}
    (output / f"{controller}_example.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--controller", choices=FILES, required=True)
    p.add_argument("--data-dir", type=Path, default=ROOT / "datasets")
    p.add_argument("--out", type=Path, default=ROOT / "runs/training")
    p.add_argument("--epochs", type=int, default=50)
    p.add_argument("--seed", type=int, default=42)
    a = p.parse_args()
    if a.epochs < 1:
        p.error("--epochs must be positive")
    train(a.controller, a.data_dir, a.out, a.epochs, a.seed)


if __name__ == "__main__":
    main()

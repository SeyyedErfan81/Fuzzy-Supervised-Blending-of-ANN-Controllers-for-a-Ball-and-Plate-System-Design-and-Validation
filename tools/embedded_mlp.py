"""Inspect trained arrays from the original Final_MLP firmware; no serial device required."""
import argparse
import json
import re
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
FIRMWARE = ROOT / "arduino/Final_MLP/Final_MLP.ino"
SHAPES = {"scale_means": (4,), "scale_stds": (4,), "W1": (4, 16),
          "b1": (16,), "W2": (16, 16), "b2": (16,), "W3": (16, 2), "b3": (2,)}
MODELS = ("pid", "sf", "ismc")
NUM = re.compile(r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?")


def load_models(path=FIRMWARE):
    text = Path(path).read_text()
    models = {}
    for model in MODELS:
        arrays = {}
        for key, shape in SHAPES.items():
            name = f"{model}_{key}"
            match = re.search(r"\b" + name + r"(?:\s*\[\d+\])+\s+MODEL_STORAGE\s*=\s*\{(.*?)\};",
                              text, re.S)
            if not match:
                raise ValueError(f"Unable to locate array {name}")
            arrays[key] = np.array([float(v) for v in NUM.findall(match.group(1))]).reshape(shape)
        if not all(np.isfinite(v).all() for v in arrays.values()) or (arrays["scale_stds"] <= 0).any():
            raise ValueError(f"Invalid arrays for {model}")
        models[model] = arrays
    return models


def predict(model, state):
    """One or more states already expressed in the model's training coordinates."""
    z = (np.asarray(state, dtype=float) - model["scale_means"]) / model["scale_stds"]
    h1 = np.maximum(0., z @ model["W1"] + model["b1"])
    h2 = np.maximum(0., h1 @ model["W2"] + model["b2"])
    return h2 @ model["W3"] + model["b3"]


def evaluate_blend(state, weights, models=None):
    """Reproduce the firmware's network inputs and weighted (pre-clamp) angle offsets.
    The input is the physical-state convention of Final_MLP, not raw ADC or an
    unfiltered touchscreen sample. ISMC gets y and vy in its separate scaled frame.
    """
    state = np.array(state, dtype=float)
    weights = np.array(weights, dtype=float)
    if state.shape != (4,) or weights.shape != (3,) or not np.isfinite(state).all():
        raise ValueError("Expected finite x,y,vx,vy and three weights")
    if not np.isfinite(weights).all() or np.any(weights < 0) or not np.isclose(weights.sum(), 1):
        raise ValueError("Weights must be nonnegative and sum to one")
    models = models or load_models()
    ismc_state = state * [1, 200 / 124, 1, 200 / 124]
    offsets = np.stack([predict(models["pid"], state), predict(models["sf"], state),
                        predict(models["ismc"], ismc_state)])
    blended = weights @ offsets
    # Match the center offsets, signs, clamp and positive-angle integer cast in the sketch.
    servo_angles = np.clip(np.array([163, 120]) - blended, 70, 200).astype(int)
    return offsets, blended, servo_angles


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--state", nargs=4, type=float, default=[0, 0, 0, 0],
                        metavar=("X", "Y", "VX", "VY"))
    parser.add_argument("--weights", nargs=3, type=float, default=[.16, .57, .27],
                        metavar=("PID", "SF", "ISMC"))
    args = parser.parse_args()
    offsets, blended, angles = evaluate_blend(args.state, args.weights)
    print(json.dumps({"state": args.state, "weights": args.weights,
                      "model_offsets_deg": dict(zip(MODELS, offsets.tolist())),
                      "blended_offsets_deg": blended.tolist(),
                      "servo_angles_deg": angles.tolist()}, indent=2))


if __name__ == "__main__":
    main()

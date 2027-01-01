"""Audit the archived workbooks without modifying any row or joining sessions."""
import argparse
import csv
import math
from pathlib import Path
from openpyxl import load_workbook

ROOT = Path(__file__).resolve().parents[1]
FIELDS = ("time", "x", "y", "xdot", "ydot", "xdesired", "ydesired", "ux", "uy")
FILES = {"PID": "PID.xlsx", "SF": "State_Feedback.xlsx", "ISMC": "ISMC.xlsx"}


def sessions(path):
    """Yield sheet name, valid numeric records, and count of invalid nonblank rows."""
    wb = load_workbook(path, read_only=True, data_only=True)
    try:
        for ws in wb:
            rows = ws.iter_rows(values_only=True)
            header = tuple(next(rows, ()))[:len(FIELDS)]
            if header != FIELDS:
                raise ValueError(f"{path.name}/{ws.title}: unexpected header {header}")
            records, invalid = [], 0
            for row in rows:
                if not any(value is not None for value in row):
                    continue
                vals = row[:len(FIELDS)]
                if len(vals) == len(FIELDS) and all(
                    isinstance(v, (int, float)) and math.isfinite(v) for v in vals
                ):
                    records.append(tuple(float(v) for v in vals))
                else:
                    invalid += 1
            yield ws.title, records, invalid
    finally:
        wb.close()


def audit(data_dir=ROOT / "datasets"):
    for controller, filename in FILES.items():
        for sheet, rows, invalid in sessions(data_dir / filename):
            times = [r[0] for r in rows]
            yield {
                "controller": controller, "workbook": filename, "sheet": sheet,
                "numeric_rows": len(rows), "invalid_rows": invalid,
                "negative_timestamps": sum(t < 0 for t in times),
                "nonincreasing_timestamp_pairs": sum(b <= a for a, b in zip(times, times[1:])),
            }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data-dir", type=Path, default=ROOT / "datasets")
    parser.add_argument("--output", type=Path, default=ROOT / "runs/dataset_inventory.csv")
    args = parser.parse_args()
    rows = list(audit(args.data_dir))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("w", newline="") as out:
        writer = csv.DictWriter(out, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    print(f"{sum(r['numeric_rows'] for r in rows)} numeric rows in {len(rows)} sheets: {args.output}")


if __name__ == "__main__":
    main()

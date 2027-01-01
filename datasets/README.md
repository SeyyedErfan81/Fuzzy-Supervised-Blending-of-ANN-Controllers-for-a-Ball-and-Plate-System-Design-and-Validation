# Original experimental datasets

| Workbook | Controller | Worksheets | Numeric data rows (excluding header) |
|---|---|---:|---:|
| PID.xlsx | PID | 18 | 12,011 |
| State_Feedback.xlsx | State feedback | 12 | 11,401 |
| ISMC.xlsx | ISMC | 13 | 11,872 |
| Total | | 43 | 35,284 |

The workbooks are unchanged. Each sheet includes nine columns: time, x, y, xdot, ydot, xdesired, ydesired, ux, uy. The experiment and sketches use seconds, mm, mm/s and servo command angles (degrees); consult the particular sketch for scale/calibration conventions. The sheets contain non-contiguous names, negative timestamps and non-increasing timestamp pairs. Do not treat absolute time across sheets as a continuous timeline or assume all columns use the same physical calibration across controllers. The audit retains sheet boundaries and counts these timestamp characteristics without editing any data.

The paper describes filtering and removal of outliers and samples before loss of the ball. Original preprocessing code, a precise row-selection ledger, original split assignment and training scripts were not supplied. All valid numeric rows remain archived; this repository does not label them as the final curated training set. The optional retraining example uses a deterministic worksheet-level split and standardizes only training features. It does not claim to reproduce the paper's loss curves or exact model parameters.

See [inventory.csv](inventory.csv) for the sheet-by-sheet audit. The original trained arrays are in the MLP sketches. The workbooks are not raw records of the seven individual comparison runs or the fuzzy blend run.

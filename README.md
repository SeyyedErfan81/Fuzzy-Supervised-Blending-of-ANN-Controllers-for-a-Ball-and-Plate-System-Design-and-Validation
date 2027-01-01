# Design and Experimental Validation of Fuzzy-Supervised Blending of ANN-Based Controllers for a Ball-and-Plate System

**Amir Hajibeygi · Seyyed Erfan Hosseini · Ehsan Vafa**  
Sharif University of Technology, Tehran, Iran — Departments of Chemical and Petroleum Engineering and Aerospace Engineering

[Manuscript (PDF)](manuscript/manuscript.pdf) · [LaTeX source](manuscript/source/) · [All figures](docs/figure-index.md) · [Paper results](results/paper/) · [Dataset inventory](datasets/inventory.csv) · [Experiment video](https://github.com/SeyyedErfan81/Fuzzy-Supervised-Blending-of-ANN-Controllers-for-a-Ball-and-Plate-System-Design-and-Validation/releases)

This research repository accompanies an experimental study of a ball-and-plate control system. Three classical controllers — proportional–integral–derivative (PID), state feedback (SF), and integral sliding-mode control (ISMC) — are imitated by small multilayer perceptrons (MLPs). A Mamdani fuzzy supervisor combines their commands according to the ball's operating condition. The original controller code, embedded trained ANN arrays, experimental workbooks, manuscript, figures, reported results, and demonstration footage are archived here.

| Experimental device | Blended controller (paper Figure 14) |
|:---:|:---:|
| ![Photograph of experimental device](docs/figures/Fig_02.png) | ![Ball position, trajectory, fuzzy inputs and controller weights](docs/figures/Fig_22.png) |

## Method

The physical system uses a 235 × 145 mm plate, a resistive touchscreen, two servo motors and an Arduino. The computer computes the weights; three MLPs are evaluated in parallel on the Arduino. Each network uses four standardized inputs (position and velocity), two 16-unit ReLU hidden layers and two linear servo-command outputs.

![Three-layer architecture](docs/figures/Fig_03.png)

The three fuzzy inputs are normalized position error, speed and acceleration. The supervisor uses five Gaussian membership levels for each input and **125 rules**, min–max inference, centroid defuzzification and normalization. SF dominates near the target; ISMC is favored for large deviations; PID retains a small contribution. In the paper's 60 s trial, reported mean weights are 0.16 PID / 0.57 SF / 0.27 ISMC.

| MLP architecture | Fuzzy supervisor |
|:---:|:---:|
| ![4–16–16–2 MLP](docs/figures/Fig_08.png) | ![Fuzzy supervisor architecture](docs/figures/Fig_16.png) |

## Results reported in the paper

The fuzzy blend kept the ball on the plate for the entire 60 s test. Starting from the plate edge, it reduced post-transient position RMSE to **11.5 mm**, compared with **27.3 mm** for the best individual controller (ISMC-MLP), a reduction of approximately **58%**. The blend was within 20 mm of the target for 92.8% of the recorded samples as reported.

| Controller | Residence (s) | RMSE all (mm) | RMSE after 5 s (mm) | Median (mm) | 95th percentile (mm) | Within 20 mm (%) | Within 30 mm (%) |
|---|---:|---:|---:|---:|---:|---:|---:|
| PID | 8 | 33.9 | 44.8 | 27.6 | 58.5 | 41.6 | 53.2 |
| PID-MLP | 45 | 28.4 | 28.7 | 20.9 | 53.5 | 48.0 | 69.2 |
| State feedback | 60 | 36.0 | 36.6 | 27.3 | 66.3 | 34.9 | 54.6 |
| SF-MLP | 60 | 34.9 | 35.7 | 29.8 | 61.4 | 24.0 | 50.3 |
| ISMC | 60 | 37.3 | 38.4 | 30.8 | 64.4 | 26.1 | 48.2 |
| ISMC-MLP | 60 | 26.6 | 27.3 | 22.2 | 46.8 | 41.9 | 72.0 |
| **Fuzzy blend** | **60** | **15.3** | **11.5** | **7.7** | **23.5** | **92.8** | **96.5** |

*Source: manuscript Table 1. The PID run ended after 8 s. The separate nine-condition baseline evaluation is summarized in the reported-results folder. These statistics are not newly computed from the baseline training workbooks.*

![Reported comparison; derived chart from Table 1](docs/figures/reported_comparison.png)

The manuscript analyzes the idealized unsaturated model-based blend using a common quadratic Lyapunov function for admissible weight signals and plant gain multipliers in the interval [1, 1.4]. Proposition B4 describes a conditional practical-stability and invariant-region result for the ANN blend, requiring uniform approximation and disturbance bounds. This is **not** an unconditional certificate of the uploaded firmware or physical system. See [reproducibility and implementation notes](docs/reproducibility.md) and Appendix B of the manuscript.

## Experimental demonstration

[![Original ball-and-plate demonstration preview](media/demo-preview.jpg)](https://github.com/SeyyedErfan81/Fuzzy-Supervised-Blending-of-ANN-Controllers-for-a-Ball-and-Plate-System-Design-and-Validation/releases)

The supplied demonstration is an original 55.8 s, 1080 × 1920, 30 fps MP4. Download the unchanged video from the repository's [Releases](https://github.com/SeyyedErfan81/Fuzzy-Supervised-Blending-of-ANN-Controllers-for-a-Ball-and-Plate-System-Design-and-Validation/releases) page. The video is an illustrative demonstration; the manuscript's 60 s result is a separate reported measurement.

## Setup and usage

Python 3.10+ and the Arduino IDE or CLI. The exact board model is not specified in the supplied materials. Use the board and Servo library appropriate to your physical setup.

~~~bash
python -m venv .venv
# Linux/macOS:
source .venv/bin/activate
# Windows PowerShell: .venv\Scripts\Activate.ps1
python -m pip install -r requirements.txt
~~~

For offline analysis (no hardware):

~~~bash
python tools/dataset_audit.py
python tools/embedded_mlp.py --state 10 -5 15 2 --weights 0.16 0.57 0.27
python tools/plot_reported.py
~~~

To run the physical closed-loop ANN blend, open [Final_MLP.ino](arduino/Final_MLP/Final_MLP.ino) in Arduino IDE; review the board, sensor calibration, servo limits, wiring and safety precautions in [hardware guide](docs/hardware.md) before uploading. Then launch the computer supervisor, selecting the actual serial port:

~~~bash
# Windows example:
python python/ball_plate_fuzzy_supervisor_clean.py --port COM12 --baud 115200
# Linux example:
python python/ball_plate_fuzzy_supervisor_clean.py --port /dev/ttyACM0 --baud 115200
~~~

Stop the acquisition with Ctrl+C; the original script writes CSV logs and PDF plots beside itself. These are new experimental outputs, not the paper's historic results.

Optional **new** example training using the supplied sheets (not the original training pipeline):

~~~bash
python -m pip install -r requirements-dev.txt
python tools/train_example.py --controller SF --epochs 50 --seed 42
python -m pytest -q
~~~

Choose PID, SF or ISMC with --controller. The output is stored under ignored runs/; it does not overwrite the actual embedded models. The raw training scripts, exact original preprocessing/splits and seven comparison-run logs were not supplied. Refer to [dataset documentation](datasets/README.md).

## Repository layout

~~~text
arduino/            Eight original Arduino sketches
python/             Original fuzzy supervisor and logging/plotting code
datasets/           Original Excel workbooks and generated sheet inventory
manuscript/         Supplied PDF, editable LaTeX and all source figures
docs/               Hardware, figure index, reproduction notes, figure previews
results/paper/      CSV transcriptions of manuscript Tables 1–3 and other results
tools/              Supplemental offline audits, firmware inference, plotting, training example
tests/              Offline tests of the supplied data, ANN arrays and fuzzy logic
media/              Demonstration thumbnail and file integrity information
.github/workflows/  Offline checks
CITATION.cff        Citation metadata
~~~

## Citation and data availability

Amir Hajibeygi, Seyyed Erfan Hosseini, and Ehsan Vafa. *Design and Experimental Validation of Fuzzy-Supervised Blending of ANN-Based Controllers for a Ball-and-Plate System*. Supplied manuscript; publication venue and article DOI were not confirmed. The manuscript also lists the data/code archive at [Zenodo DOI 10.5281/zenodo.25719576](https://doi.org/10.5281/zenodo.25719576); this link is reproduced as reported in the paper, not independently verified.

See [CITATION.cff](CITATION.cff) for machine-readable citation metadata and [license notice](LICENSE-NOTICE.md) for attribution and rights notes. Physical hardware must be independently checked before use.

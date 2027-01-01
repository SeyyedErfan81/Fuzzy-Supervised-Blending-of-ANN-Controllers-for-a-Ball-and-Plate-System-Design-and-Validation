import os
import csv
import time
import math
import argparse

import serial
import numpy as np
import matplotlib.pyplot as plt

from matplotlib.collections import LineCollection
from matplotlib.colors import LinearSegmentedColormap


PORT = "COM12"
BAUD = 115200

SERIAL_TIMEOUT = 0.02


TX_PERIOD = 0.05


OUTPUT_DIR = os.path.dirname(os.path.abspath(__file__))

SUPERVISOR_LOG = os.path.join(
    OUTPUT_DIR,
    "supervisor_log.csv"
)

ARDUINO_LOG = os.path.join(
    OUTPUT_DIR,
    "arduino_state_log.csv"
)

TRAJECTORY_PDF = os.path.join(
    OUTPUT_DIR,
    "ball_trajectory.pdf"
)

FUZZY_INPUTS_PDF = os.path.join(
    OUTPUT_DIR,
    "fuzzy_inputs.pdf"
)

WEIGHTS_PDF = os.path.join(
    OUTPUT_DIR,
    "controller_weights.pdf"
)

MEMBERSHIP_PDF = os.path.join(
    OUTPUT_DIR,
    "membership_functions.pdf"
)

SUMMARY_PDF = os.path.join(
    OUTPUT_DIR,
    "fuzzy_supervisor_summary.pdf"
)


R_MAX = 100.0
V_MAX = 150.0
A_MAX = 700.0

TAU_V = 0.25
TAU_A = 0.50
TAU_W = 0.15

SIGMA = 0.15


LEVELS = [
    "VL",
    "L",
    "M",
    "H",
    "VH"
]

CENTERS = np.array([
    0.0,
    0.25,
    0.50,
    0.75,
    1.0
])

UNI = np.arange(
    0.0,
    1.0001,
    0.01
)

OUT_MF = np.stack([
    np.exp(
        -0.5 *
        ((UNI - c) / SIGMA) ** 2
    )
    for c in CENTERS
])


def build_rules():

    pid = np.zeros(
        (5, 5, 5),
        dtype=int
    )

    sf = np.zeros(
        (5, 5, 5),
        dtype=int
    )

    ismc = np.zeros(
        (5, 5, 5),
        dtype=int
    )

    for e in range(5):

        for v in range(5):

            for d in range(5):

                s = int(
                    np.floor(
                        (
                            2.0 * e
                            + 1.5 * v
                            + 1.0 * d
                        )
                        / 4.5
                        + 0.5
                    )
                )

                s = max(
                    0,
                    min(4, s)
                )

                ismc[e, v, d] = s + 1

                sf[e, v, d] = 5 - s

                pid[e, v, d] = (
                    2 if s == 0 else 1
                )

    return {
        "PID": pid,
        "SF": sf,
        "ISMC": ismc
    }


RULES = build_rules()


def _mf(x, c):

    return np.exp(
        -0.5 *
        ((x - c) / SIGMA) ** 2
    )


def weights_from(E, V, D):

    mu_E = _mf(
        E,
        CENTERS
    )

    mu_V = _mf(
        V,
        CENTERS
    )

    mu_D = _mf(
        D,
        CENTERS
    )

    fire = np.minimum(
        np.minimum(
            mu_E[:, None, None],
            mu_V[None, :, None]
        ),
        mu_D[None, None, :]
    )

    raw = []

    for name in (
        "PID",
        "SF",
        "ISMC"
    ):

        R = RULES[name]

        output_strengths = np.array([
            fire[R == (k + 1)].max()
            if np.any(R == (k + 1))
            else 0.0
            for k in range(5)
        ])

        aggregated = np.max(
            np.minimum(
                output_strengths[:, None],
                OUT_MF
            ),
            axis=0
        )

        denominator = aggregated.sum()

        if denominator > 1e-12:

            centroid = (
                aggregated * UNI
            ).sum() / denominator

        else:

            centroid = 0.0

        raw.append(centroid)

    raw = np.asarray(
        raw,
        dtype=float
    )

    total = raw.sum()

    if total < 1e-12:

        return np.array([
            0.0,
            0.0,
            1.0
        ])

    return raw / total


class Features:

    def __init__(self):

        self.t = None

        self.vfx = 0.0
        self.vfy = 0.0

        self.af = 0.0

    def update(
        self,
        t,
        x,
        y,
        xd,
        yd
    ):

        if self.t is None:

            self.t = t

            self.vfx = xd
            self.vfy = yd

        else:

            dt = max(
                t - self.t,
                1e-3
            )

            self.t = t

            k = (
                dt /
                (TAU_V + dt)
            )

            nvx = (
                self.vfx
                + k * (xd - self.vfx)
            )

            nvy = (
                self.vfy
                + k * (yd - self.vfy)
            )

            acceleration = (
                np.hypot(
                    nvx - self.vfx,
                    nvy - self.vfy
                )
                / dt
            )

            self.af += (
                dt /
                (TAU_A + dt)
                *
                (acceleration - self.af)
            )

            self.vfx = nvx
            self.vfy = nvy

        E = np.clip(
            np.hypot(x, y) /
            R_MAX,
            0.0,
            1.0
        )

        V = np.clip(
            np.hypot(
                self.vfx,
                self.vfy
            ) /
            V_MAX,
            0.0,
            1.0
        )

        D = np.clip(
            self.af /
            A_MAX,
            0.0,
            1.0
        )

        return (
            float(E),
            float(V),
            float(D)
        )


class WeightSmoother:

    def __init__(self):

        self.w = np.array([
            0.0,
            0.0,
            1.0
        ])

        self.t = None

    def update(
        self,
        t,
        w_raw
    ):

        if self.t is None:

            dt = 0.05

        else:

            dt = max(
                t - self.t,
                1e-3
            )

        self.t = t

        alpha = (
            dt /
            (TAU_W + dt)
        )

        self.w = (
            self.w
            + alpha *
            (
                np.asarray(
                    w_raw
                )
                - self.w
            )
        )

        self.w = np.clip(
            self.w,
            0.0,
            1.0
        )

        total = self.w.sum()

        if total < 1e-12:

            self.w = np.array([
                0.0,
                0.0,
                1.0
            ])

        else:

            self.w /= total

        return self.w.copy()


def save_pdf(
    fig,
    filename
):

    fig.savefig(
        filename,
        format="pdf",
        bbox_inches="tight"
    )

    plt.close(fig)

    print(
        f"Saved PDF:\n"
        f"  {os.path.abspath(filename)}"
    )

    print(
        f"  Exists: {os.path.exists(filename)}"
    )


def plot_trajectory(
    data,
    filename
):

    if len(data) == 0:

        print(
            "No trajectory data available."
        )

        return

    x = np.asarray(
        data["x"],
        dtype=float
    )

    y = np.asarray(
        data["y"],
        dtype=float
    )

    xdot = np.asarray(
        data["xdot"],
        dtype=float
    )

    ydot = np.asarray(
        data["ydot"],
        dtype=float
    )


    PLATE_MIN_X = -100
    PLATE_MAX_X = 100

    PLATE_MIN_Y = -62
    PLATE_MAX_Y = 62

    SPACING_SCALE = 0.15
    MIN_SPACING = 1.2

    GREEN_VELOCITY_CMAP = (
        LinearSegmentedColormap.from_list(
            "GreenVelocity",
            [
                "#FF6200",
                "#FFFF00",
                "#00FF26"
            ]
        )
    )

    plt.style.use(
        "dark_background"
    )

    fig, ax = plt.subplots(
        figsize=(8, 8)
    )


    ax.set_xlim(
        PLATE_MIN_X - 10,
        PLATE_MAX_X + 10
    )

    ax.set_ylim(
        PLATE_MIN_Y - 10,
        PLATE_MAX_Y + 10
    )

    ax.set_aspect(
        "equal",
        adjustable="box"
    )

    ax.grid(
        True,
        linestyle=":",
        color="#444444",
        alpha=0.7
    )


    plate_box = plt.Rectangle(
        (
            PLATE_MIN_X,
            PLATE_MIN_Y
        ),
        PLATE_MAX_X - PLATE_MIN_X,
        PLATE_MAX_Y - PLATE_MIN_Y,
        fill=False,
        color="#FFFFFF",
        linewidth=2,
        linestyle="--"
    )

    ax.add_patch(
        plate_box
    )


    ax.plot(
        0,
        0,
        "r+",
        markersize=14,
        markeredgewidth=2
    )


    x_data = []
    y_data = []
    c_data = []

    segments = []


    x_data.append(
        x[0]
    )

    y_data.append(
        y[0]
    )

    c_data.append(
        GREEN_VELOCITY_CMAP(0.0)
    )

    last_x = x[0]
    last_y = y[0]


    for i in range(
        1,
        len(x)
    ):

        fx = x[i]
        fy = y[i]

        dist = math.hypot(
            fx - last_x,
            fy - last_y
        )

        if dist < 0.01:

            continue


        norm_speed = min(
            dist / 15.0,
            1.0
        )

        color = (
            GREEN_VELOCITY_CMAP(
                norm_speed
            )
        )

        target_spacing = max(
            MIN_SPACING,
            dist * SPACING_SCALE
        )

        num_steps = max(
            1,
            int(
                np.ceil(
                    dist /
                    target_spacing
                )
            )
        )

        for j in range(
            1,
            num_steps + 1
        ):

            t = (
                j /
                num_steps
            )

            ix = (
                last_x
                + t *
                (fx - last_x)
            )

            iy = (
                last_y
                + t *
                (fy - last_y)
            )

            prev_x = x_data[-1]
            prev_y = y_data[-1]

            x_data.append(ix)
            y_data.append(iy)

            c_data.append(
                color
            )

            segments.append([
                [prev_x, prev_y],
                [ix, iy]
            ])

        last_x = fx
        last_y = fy


    line_path = LineCollection(
        segments,
        linewidths=1.5,
        alpha=0.8,
        zorder=1
    )

    if len(c_data) > 1:

        line_path.set_colors(
            c_data[1:]
        )

    ax.add_collection(
        line_path
    )


    if len(x_data) > 0:

        ax.scatter(
            x_data,
            y_data,
            s=35,
            c=c_data,
            edgecolors="white",
            linewidths=0.5,
            zorder=2
        )


    ax.plot(
        x[0],
        y[0],
        "o",
        markersize=8,
        markerfacecolor="none",
        markeredgecolor="cyan",
        markeredgewidth=2,
        label="Start"
    )

    ax.plot(
        x[-1],
        y[-1],
        "o",
        color="white",
        markersize=10,
        label="Final"
    )

    ax.set_xlabel(
        "X position"
    )

    ax.set_ylabel(
        "Y position"
    )

    ax.set_title(
        "Green Velocity-Colored Trajectory (-O-)",
        fontsize=14,
        color="white"
    )

    ax.legend()

    fig.tight_layout()

    save_pdf(
        fig,
        filename
    )


def plot_fuzzy_inputs(
    data,
    filename
):

    if len(data) == 0:
        return

    t = np.asarray(
        data["t"]
    )

    E = np.asarray(
        data["E"]
    )

    V = np.asarray(
        data["V"]
    )

    D = np.asarray(
        data["D"]
    )

    fig, ax = plt.subplots(
        figsize=(10, 5)
    )

    ax.plot(
        t,
        E,
        label="E"
    )

    ax.plot(
        t,
        V,
        label="V"
    )

    ax.plot(
        t,
        D,
        label="D"
    )

    ax.set_xlabel(
        "Time [s]"
    )

    ax.set_ylabel(
        "Normalized fuzzy input"
    )

    ax.set_ylim(
        0,
        1.05
    )

    ax.grid(
        True,
        alpha=0.3
    )

    ax.legend()

    ax.set_title(
        "Fuzzy Inputs"
    )

    fig.tight_layout()

    save_pdf(
        fig,
        filename
    )


def plot_weights(
    data,
    filename
):

    if len(data) == 0:
        return

    t = np.asarray(
        data["t"]
    )

    w_pid = np.asarray(
        data["w_pid"]
    )

    w_sf = np.asarray(
        data["w_sf"]
    )

    w_ismc = np.asarray(
        data["w_ismc"]
    )

    fig, ax = plt.subplots(
        figsize=(10, 5)
    )

    ax.plot(
        t,
        w_pid,
        label="PID"
    )

    ax.plot(
        t,
        w_sf,
        label="State Feedback"
    )

    ax.plot(
        t,
        w_ismc,
        label="ISMC"
    )

    ax.set_xlabel(
        "Time [s]"
    )

    ax.set_ylabel(
        "Controller weight"
    )

    ax.set_ylim(
        -0.02,
        1.02
    )

    ax.grid(
        True,
        alpha=0.3
    )

    ax.legend()

    ax.set_title(
        "Fuzzy Controller Weights"
    )

    fig.tight_layout()

    save_pdf(
        fig,
        filename
    )


def plot_memberships(
    filename
):

    fig, ax = plt.subplots(
        figsize=(10, 5)
    )

    for i, level in enumerate(
        LEVELS
    ):

        ax.plot(
            UNI,
            OUT_MF[i],
            label=level
        )

    ax.set_xlim(
        0,
        1
    )

    ax.set_ylim(
        0,
        1.05
    )

    ax.set_xlabel(
        "Normalized input"
    )

    ax.set_ylabel(
        "Membership"
    )

    ax.grid(
        True,
        alpha=0.3
    )

    ax.legend()

    ax.set_title(
        "Fuzzy Membership Functions"
    )

    fig.tight_layout()

    save_pdf(
        fig,
        filename
    )


def plot_summary(
    data,
    filename
):

    if len(data) == 0:
        return

    t = np.asarray(
        data["t"]
    )

    x = np.asarray(
        data["x"]
    )

    y = np.asarray(
        data["y"]
    )

    E = np.asarray(
        data["E"]
    )

    V = np.asarray(
        data["V"]
    )

    D = np.asarray(
        data["D"]
    )

    w_pid = np.asarray(
        data["w_pid"]
    )

    w_sf = np.asarray(
        data["w_sf"]
    )

    w_ismc = np.asarray(
        data["w_ismc"]
    )

    fig = plt.figure(
        figsize=(12, 10)
    )

    ax1 = fig.add_subplot(
        221
    )

    ax1.plot(
        x,
        y
    )

    ax1.plot(
        0,
        0,
        "r+",
        markersize=12
    )

    ax1.set_xlim(
        -110,
        110
    )

    ax1.set_ylim(
        -72,
        72
    )

    ax1.set_aspect(
        "equal",
        adjustable="box"
    )

    ax1.grid(
        True,
        alpha=0.3
    )

    ax1.set_title(
        "Ball Trajectory"
    )

    ax1.set_xlabel(
        "X"
    )

    ax1.set_ylabel(
        "Y"
    )


    ax2 = fig.add_subplot(
        222
    )

    ax2.plot(
        t,
        x,
        label="X"
    )

    ax2.plot(
        t,
        y,
        label="Y"
    )

    ax2.set_xlabel(
        "Time [s]"
    )

    ax2.set_ylabel(
        "Position"
    )

    ax2.grid(
        True,
        alpha=0.3
    )

    ax2.legend()

    ax2.set_title(
        "Ball Position"
    )


    ax3 = fig.add_subplot(
        223
    )

    ax3.plot(
        t,
        E,
        label="E"
    )

    ax3.plot(
        t,
        V,
        label="V"
    )

    ax3.plot(
        t,
        D,
        label="D"
    )

    ax3.set_xlabel(
        "Time [s]"
    )

    ax3.set_ylabel(
        "Normalized value"
    )

    ax3.set_ylim(
        0,
        1.05
    )

    ax3.grid(
        True,
        alpha=0.3
    )

    ax3.legend()

    ax3.set_title(
        "Fuzzy Inputs"
    )


    ax4 = fig.add_subplot(
        224
    )

    ax4.plot(
        t,
        w_pid,
        label="PID"
    )

    ax4.plot(
        t,
        w_sf,
        label="State Feedback"
    )

    ax4.plot(
        t,
        w_ismc,
        label="ISMC"
    )

    ax4.set_xlabel(
        "Time [s]"
    )

    ax4.set_ylabel(
        "Weight"
    )

    ax4.set_ylim(
        -0.02,
        1.02
    )

    ax4.grid(
        True,
        alpha=0.3
    )

    ax4.legend()

    ax4.set_title(
        "Controller Weights"
    )

    fig.suptitle(
        "Ball-and-Plate Fuzzy Supervisor Summary",
        fontsize=15
    )

    fig.tight_layout()

    save_pdf(
        fig,
        filename
    )


def create_all_plots(
    supervisor_data
):

    print()
    print("=" * 60)
    print("CREATING FINAL PLOTS")
    print("=" * 60)

    print(
        f"Output directory:\n{OUTPUT_DIR}"
    )


    plot_trajectory(
        supervisor_data,
        TRAJECTORY_PDF
    )


    plot_fuzzy_inputs(
        supervisor_data,
        FUZZY_INPUTS_PDF
    )


    plot_weights(
        supervisor_data,
        WEIGHTS_PDF
    )


    plot_memberships(
        MEMBERSHIP_PDF
    )


    plot_summary(
        supervisor_data,
        SUMMARY_PDF
    )

    print()
    print("=" * 60)
    print("ALL OUTPUT FILES")
    print("=" * 60)

    for filename in [
        SUPERVISOR_LOG,
        ARDUINO_LOG,
        TRAJECTORY_PDF,
        FUZZY_INPUTS_PDF,
        WEIGHTS_PDF,
        MEMBERSHIP_PDF,
        SUMMARY_PDF
    ]:

        print(
            os.path.abspath(filename)
        )

    print("=" * 60)


def send_weights(
    ser,
    weights
):

    w_pid = float(
        weights[0]
    )

    w_sf = float(
        weights[1]
    )

    w_ismc = float(
        weights[2]
    )


    w_pid = max(
        0.0,
        min(1.0, w_pid)
    )

    w_sf = max(
        0.0,
        min(1.0, w_sf)
    )

    w_ismc = max(
        0.0,
        min(1.0, w_ismc)
    )

    total = (
        w_pid
        + w_sf
        + w_ismc
    )

    if total <= 1e-12:

        w_pid = 0.0
        w_sf = 0.0
        w_ismc = 1.0

    else:

        w_pid /= total
        w_sf /= total
        w_ismc /= total

    message = (
        f"{w_pid:.6f},"
        f"{w_sf:.6f},"
        f"{w_ismc:.6f}\n"
    )

    data = message.encode(
        "ascii"
    )

    ser.write(
        data
    )


    ser.flush()

    return message


def run():

    print()
    print("=" * 60)
    print("BALL-AND-PLATE FUZZY SUPERVISOR")
    print("=" * 60)

    print(
        f"Opening Arduino on {PORT}"
    )

    print(
        f"Baud rate: {BAUD}"
    )

    print(
        f"Output directory:\n{OUTPUT_DIR}"
    )


    try:

        ser = serial.Serial(
            port=PORT,
            baudrate=BAUD,
            timeout=SERIAL_TIMEOUT,
            write_timeout=1.0
        )

    except Exception as exc:

        print()
        print(
            "ERROR: Could not open Arduino serial port."
        )

        print(
            f"Port: {PORT}"
        )

        print(
            f"Error: {exc}"
        )

        return


    time.sleep(2.0)


    ser.reset_input_buffer()

    print()
    print(
        "Serial connection established."
    )

    print(
        "Arduino should now be connected."
    )


    run_start = time.perf_counter()


    current_weights = np.array([
        0.0,
        0.0,
        1.0
    ])


    initial_message = send_weights(
        ser,
        current_weights
    )

    print()
    print(
        "INITIAL TX:"
    )

    print(
        repr(initial_message)
    )

    print(
        "If the Arduino RX LED is working, "
        "you should see activity here."
    )


    features = Features()

    smoother = WeightSmoother()


    supervisor_data = {
        "t": [],
        "x": [],
        "y": [],
        "xdot": [],
        "ydot": [],
        "E": [],
        "V": [],
        "D": [],
        "w_pid": [],
        "w_sf": [],
        "w_ismc": [],
        "compute_ms": [],
        "states_skipped": []
    }


    supervisor_file = open(
        SUPERVISOR_LOG,
        "w",
        newline=""
    )

    arduino_file = open(
        ARDUINO_LOG,
        "w",
        newline=""
    )

    supervisor_writer = csv.writer(
        supervisor_file
    )

    arduino_writer = csv.writer(
        arduino_file
    )

    supervisor_writer.writerow([
        "t",
        "x",
        "y",
        "xdot",
        "ydot",
        "E",
        "V",
        "D",
        "w_pid",
        "w_sf",
        "w_ismc",
        "compute_ms",
        "states_skipped"
    ])

    arduino_writer.writerow([
        "t",
        "x",
        "y",
        "xdot",
        "ydot"
    ])

    supervisor_file.flush()
    arduino_file.flush()


    next_tx_time = time.perf_counter()

    tx_count = 0

    last_tx_message = ""

    last_status_time = time.perf_counter()

    states_received = 0

    states_skipped = 0


    latest_x = 0.0
    latest_y = 0.0
    latest_xdot = 0.0
    latest_ydot = 0.0


    try:

        print()
        print("=" * 60)
        print("EXPERIMENT RUNNING")
        print("=" * 60)

        print(
            "Python -> Arduino transmission: 20 Hz"
        )

        print(
            "Press Ctrl+C to stop."
        )

        while True:

            now_clock = time.perf_counter()

            t_now = (
                now_clock
                - run_start
            )


            while ser.in_waiting > 0:

                try:

                    raw = ser.readline()

                except serial.SerialException:

                    raise

                if not raw:
                    break

                line = raw.decode(
                    "utf-8",
                    errors="ignore"
                ).strip()

                if not line:
                    continue


                if line.startswith(
                    "STATE:"
                ):

                    payload = line[
                        len("STATE:"):
                    ]

                    parts = payload.split(
                        ","
                    )

                    if len(parts) >= 4:

                        try:

                            x = float(
                                parts[0]
                            )

                            y = float(
                                parts[1]
                            )

                            xdot = float(
                                parts[2]
                            )

                            ydot = float(
                                parts[3]
                            )

                        except ValueError:

                            states_skipped += 1

                            continue


                        t_state = (
                            time.perf_counter()
                            - run_start
                        )

                        latest_x = x
                        latest_y = y
                        latest_xdot = xdot
                        latest_ydot = ydot

                        states_received += 1


                        arduino_writer.writerow([
                            f"{t_state:.6f}",
                            f"{x:.6f}",
                            f"{y:.6f}",
                            f"{xdot:.6f}",
                            f"{ydot:.6f}"
                        ])


                        compute_start = (
                            time.perf_counter()
                        )

                        E, V, D = features.update(
                            t_state,
                            x,
                            y,
                            xdot,
                            ydot
                        )

                        raw_weights = (
                            weights_from(
                                E,
                                V,
                                D
                            )
                        )

                        current_weights = (
                            smoother.update(
                                t_state,
                                raw_weights
                            )
                        )

                        compute_end = (
                            time.perf_counter()
                        )

                        compute_ms = (
                            compute_end
                            - compute_start
                        ) * 1000.0


                        supervisor_writer.writerow([
                            f"{t_state:.6f}",
                            f"{x:.6f}",
                            f"{y:.6f}",
                            f"{xdot:.6f}",
                            f"{ydot:.6f}",
                            f"{E:.6f}",
                            f"{V:.6f}",
                            f"{D:.6f}",
                            f"{current_weights[0]:.6f}",
                            f"{current_weights[1]:.6f}",
                            f"{current_weights[2]:.6f}",
                            f"{compute_ms:.4f}",
                            states_skipped
                        ])


                        supervisor_file.flush()
                        arduino_file.flush()


            current_time = time.perf_counter()

            if current_time >= next_tx_time:


                last_tx_message = send_weights(
                    ser,
                    current_weights
                )

                tx_count += 1


                next_tx_time = (
                    current_time
                    + TX_PERIOD
                )


            current_time = time.perf_counter()

            if (
                current_time
                - last_status_time
                >= 1.0
            ):

                last_status_time = (
                    current_time
                )

                print(
                    f"\r"
                    f"t={t_now:7.2f}s | "
                    f"STATE RX={states_received:6d} | "
                    f"TX={tx_count:6d} | "
                    f"x={latest_x:7.2f} | "
                    f"y={latest_y:7.2f} | "
                    f"E={supervisor_data['E'][-1] if supervisor_data['E'] else 0.0:.3f} | "
                    f"W=["
                    f"{current_weights[0]:.2f}, "
                    f"{current_weights[1]:.2f}, "
                    f"{current_weights[2]:.2f}"
                    f"] | "
                    f"LAST TX={last_tx_message.strip()}",
                    end="",
                    flush=True
                )


            time.sleep(
                0.001
            )

    except KeyboardInterrupt:

        print()
        print()
        print(
            "Manual interrupt detected."
        )

    except serial.SerialException as exc:

        print()
        print(
            "SERIAL COMMUNICATION ERROR:"
        )

        print(
            exc
        )

    finally:

        print()
        print(
            "Stopping experiment..."
        )


        try:

            safety_weights = np.array([
                0.0,
                0.0,
                1.0
            ])

            safety_message = send_weights(
                ser,
                safety_weights
            )

            print(
                "Final safety TX:",
                repr(safety_message)
            )

        except Exception as exc:

            print(
                "Could not send final safety command:",
                exc
            )


        try:

            ser.close()

        except Exception:
            pass


        try:

            supervisor_file.close()

        except Exception:
            pass

        try:

            arduino_file.close()

        except Exception:
            pass


        try:

            with open(
                SUPERVISOR_LOG,
                "r",
                newline=""
            ) as f:

                reader = csv.DictReader(f)

                for row in reader:

                    supervisor_data[
                        "t"
                    ].append(
                        float(row["t"])
                    )

                    supervisor_data[
                        "x"
                    ].append(
                        float(row["x"])
                    )

                    supervisor_data[
                        "y"
                    ].append(
                        float(row["y"])
                    )

                    supervisor_data[
                        "xdot"
                    ].append(
                        float(row["xdot"])
                    )

                    supervisor_data[
                        "ydot"
                    ].append(
                        float(row["ydot"])
                    )

                    supervisor_data[
                        "E"
                    ].append(
                        float(row["E"])
                    )

                    supervisor_data[
                        "V"
                    ].append(
                        float(row["V"])
                    )

                    supervisor_data[
                        "D"
                    ].append(
                        float(row["D"])
                    )

                    supervisor_data[
                        "w_pid"
                    ].append(
                        float(row["w_pid"])
                    )

                    supervisor_data[
                        "w_sf"
                    ].append(
                        float(row["w_sf"])
                    )

                    supervisor_data[
                        "w_ismc"
                    ].append(
                        float(row["w_ismc"])
                    )

                    supervisor_data[
                        "compute_ms"
                    ].append(
                        float(row["compute_ms"])
                    )

                    supervisor_data[
                        "states_skipped"
                    ].append(
                        int(row["states_skipped"])
                    )

        except Exception as exc:

            print(
                "Could not reload supervisor log:",
                exc
            )


        create_all_plots(
            supervisor_data
        )


        print()
        print("=" * 60)
        print("COMMUNICATION SUMMARY")
        print("=" * 60)

        print(
            f"Arduino states received: {states_received}"
        )

        print(
            f"Weight packets transmitted: {tx_count}"
        )

        print(
            f"Expected TX rate: "
            f"{1.0 / TX_PERIOD:.1f} Hz"
        )

        print(
            f"Last TX packet: "
            f"{last_tx_message.strip()}"
        )

        print()
        print(
            "If TX > 0, Python definitely sent "
            "weight packets to the serial port."
        )

        print(
            "If Arduino RX still never blinks, "
            "the next thing to check is the COM port/"
            "Arduino serial connection rather than "
            "the fuzzy algorithm."
        )

        print("=" * 60)


def main():

    global PORT
    global BAUD

    parser = argparse.ArgumentParser(
        description=(
            "Ball-and-plate fuzzy supervisor "
            "with continuous Arduino TX."
        )
    )

    parser.add_argument(
        "--port",
        default=PORT,
        help="Arduino serial port"
    )

    parser.add_argument(
        "--baud",
        type=int,
        default=BAUD,
        help="Arduino baud rate"
    )

    args = parser.parse_args()

    PORT = args.port
    BAUD = args.baud

    run()


if __name__ == "__main__":

    main()

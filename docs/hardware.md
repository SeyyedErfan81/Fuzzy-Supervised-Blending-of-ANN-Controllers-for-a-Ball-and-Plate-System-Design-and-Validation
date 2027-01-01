# Experimental setup and operation

The manuscript describes a 235 mm × 145 mm plate, 15 mm servo arms, a central pivot, ball, resistive touchscreen, two servo motors and an Arduino connected to a computer. See [Figure 1](figures/Fig_02.png) and [Figure 3](figures/Fig_04.png). The board model, power-supply rating, and complete circuit drawing are not provided. The firmware assumptions below are **not a substitute for bench calibration**.

| Sketch directory | Role |
|---|---|
| PID | Original PID |
| STATEFEEDBACK | Original state feedback |
| ISMC | Original integral sliding-mode controller |
| PID_MLP | PID ANN surrogate |
| STATEFEEDBACK_MLP | SF ANN surrogate |
| ISMC_MLP | ISMC ANN surrogate |
| Final | Model-based controller blending sketch |
| Final_MLP | Three original trained ANN controllers blended by serial weights |

Each folder contains the corresponding original .ino file. Arduino IDE requires the matching folder and file name, preserved here. The sketches use Servo.h and standard math functions. Compile against the actual board target.

## Final_MLP serial and pin conventions

| Item | Original code |
|---|---|
| Touchscreen wires | Y1=A3, Y2=A1, X1=A0, X2=A2 |
| Servo signal | X=4, Y=5 |
| Baud | 115200 |
| Nominal control interval | 20 ms (code returns while dt < 0.02 s) |
| Servo center | X=163°, Y=120° |
| Angle limits | X/Y: 70°–200° mapped to 500–2500 µs over 0–270° |
| Touch ADC calibration | X 50–870, Y 120–830 |
| Physical coordinates used for PID and SF | X from −100 to +100; Y from −62 to +62 (mm) |
| ISMC model coordinates | Y from −100 to +100 (separate filtered state) |

The host receives newline-terminated STATE:x,y,vx,vy and sends newline-terminated w_pid,w_sf,w_ismc (nonnegative, normalized). The script defaults to COM12, 115200 baud and nominal 50 ms transmission period. The firmware initializes the weights to ISMC only, normalizes valid packets and retains the most recent weights between packets. On loss of touchscreen contact it centers the servos and resets state filters; this does not guarantee safety under all failures.

## Running

1. Inspect connections, appropriate power supply, servo calibration and mechanical clearance; keep the ball removed initially.
2. Select your actual Arduino board and port, then compile and upload one sketch. Confirm safe unloaded movement and stop procedure, not just apparent correct wiring.
3. Close the serial monitor when using the Python supervisor (it needs exclusive serial access). Open the host script using the actual port. Confirm state messages and weight transmissions.
4. Only conduct a supervised experiment with a way to stop the system and a physical catch/edge guard to prevent an escaping ball or linkage injury. Do not rely on the analytical certificate to protect the hardware.
5. Interrupt the host script normally to collect output files; isolate actuator power before handling the equipment.

The repository does not claim hardware validation of its packaging or independent verification of the original calibration.

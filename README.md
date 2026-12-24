# One-Axis Balance System Using Arduino

A small cart sits on a 38 cm wooden board that is pivoted at its centre. An **MG996R servo** tilts the board, an **HC-SR04 ultrasonic sensor** measures how far the cart is from the sensor end, and an **Arduino Nano** runs a **PID loop every 40 ms** to drive the cart back to a chosen position and hold it there.

Course project for **MIM211 – Measurements and Instrumentation**, Fall 2026, Faculty of Engineering, Nahda University (Beni Suef, Egypt).

**Built by:** Hesham Mahmoud Abdelrahman, with a teammate

![The balance rig](images/hero.jpg)

## What it does

- The cart is held at one of **three setpoints** selected with a 10 kΩ potentiometer: **16 cm, 22 cm or 35.5 cm** from the sensor, with tolerances of **±2 cm, ±1 cm and ±2 cm**.
- The servo tilts the board; gravity slides the cart; the controller keeps correcting so the cart stays inside the tolerance band.
- Everything runs on a 5 V power bank feeding the breadboard rails. The Nano only carries signals.

## How it works

**1. Measurement.** Every 40 ms the HC-SR04 is triggered and the echo pulse is timed. A reading is thrown away if it is outside 2–38 cm, three readings are taken and the **median** is kept, and the result is blended with the previous estimate (50/50) so one bad echo cannot kick the controller.

**2. Setpoint.** The pot on A0 is read each loop and mapped to one of three levels. The level boundaries have gaps (hysteresis) so the setpoint does not flicker when the wiper sits on a threshold. Changing level resets the integral term.

**3. Control.** A PID controller on the position error produces a commanded board angle:

```
error = setpoint - position          (forced to 0 inside the tolerance band)
P     = Kp * error
I     = I + dt * Ki * error          (clamped to ±0.3 rad, frozen while saturated)
D     = (Kd / dt) * (position_prev - position)   (derivative on measurement, 45 % new / 55 % old)
U     = P + I + D                    (radians of tilt)
servo = 90° + U * 180 / π
```

Gains used in the build: **Kp = 5.5, Ki = 1.8, Kd = 2.4**.

**4. Safety and anti-stuck logic.** The servo command is limited to a dynamic range around neutral. If the cart sits still while it is outside the band, the limit on the side it needs to move towards is opened one degree per second, so the board keeps tilting until the cart actually moves. Near the sensor end a brake floor prevents the cart from being thrown into the sensor.

**5. Output.** The servo is driven with `writeMicroseconds()` (544–2400 µs), and commands smaller than 0.8° are ignored so the servo is not buzzed with tiny updates.

## Hardware

| Part | Role |
| --- | --- |
| Arduino Nano | Controller, 40 ms PID loop |
| MG996R servo (metal gear) | Tilts the board through a linkage arm offset from the pivot |
| HC-SR04 ultrasonic | Measures cart distance |
| 10 kΩ potentiometer | Selects one of three setpoints |
| 5 V power bank | Feeds the breadboard rails (Nano, servo, sensor, pot) |
| 38 cm wooden board + metal pivot shaft | The balance beam, pivoted at its centre |
| Cardboard frame, rails, breadboard | Structure, cart guide rails, wiring |

### Wiring

| Signal | Arduino Nano pin |
| --- | --- |
| HC-SR04 TRIG | D11 |
| HC-SR04 ECHO | D12 |
| Servo signal | D9 (PWM) |
| Potentiometer wiper | A0 |

## CAD model

[`cad/one-axis-balance-system.step`](cad/one-axis-balance-system.step) — the whole rig modelled in SolidWorks and exported as STEP (AP214), so the assembly opens in any CAD program. 611 KB.

| | |
| --- | --- |
| ![Isometric view of the CAD model](images/cad-isometric.jpg) | ![Front view of the CAD model](images/cad-front.jpg) |
| Isometric: the beam on its base plate | Front view |
| ![Top view of the CAD model](images/cad-top.jpg) | ![Isometric view with the beam tilted](images/cad-iso-tilted.jpg) |
| Top view | Isometric with the beam tilted |

## Code

[`code/one_axis_balance_system.ino`](code/one_axis_balance_system.ino) — open it in the Arduino IDE, select **Arduino Nano**, and upload. The serial monitor (115200 baud) prints setpoint, tolerance, position, error and servo angle every loop.

## What went wrong first

The first version oscillated around the setpoint and never settled. The PID maths was not the problem: the raw sensor and pot readings changed every time for the same physical position, so the controller was chasing noise. Filtering the measurements (median of three, range check, averaging with the previous sample) before they reached the controller is what made it hold.

## Simulation

![Tinkercad wiring simulation](images/tinkercad-simulation.jpg)

The circuit diagram above was drawn in **Tinkercad** as a **simulation** for the report. It shows an **Arduino Uno** because that is the board Tinkercad provides; the physical build uses an **Arduino Nano**, and the pin assignments are the same (TRIG D11, ECHO D12, servo D9, pot A0).

## Photos

| | |
| --- | --- |
| ![Side view](images/side-view.jpg) | ![Third angle](images/third-angle.jpg) |
| Side view of the rig | Third angle: board, pivot, servo and breadboard |

## Repo layout

```
.
├── index.html                          # project page (GitHub Pages)
├── README.md
├── cad/
│   └── one-axis-balance-system.step    # SolidWorks export (STEP AP214)
├── code/
│   └── one_axis_balance_system.ino     # Arduino sketch
└── images/
    ├── hero.jpg
    ├── side-view.jpg
    ├── third-angle.jpg
    ├── tinkercad-simulation.jpg
    ├── cad-isometric.jpg
    ├── cad-front.jpg
    ├── cad-top.jpg
    └── cad-iso-tilted.jpg
```

## Credits

Built by **Hesham Mahmoud Abdelrahman**, with a teammate, for MIM211 – Measurements and Instrumentation (Fall 2026), Faculty of Engineering, Nahda University, Beni Suef, Egypt.

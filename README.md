# Active Tremor Compensation

A spoon designed to stay steady in a shaking hand. A motion sensor in the handle measures the tremor, and two small servos turn the spoon the opposite way. It targets the 4–6 Hz tremor of Parkinson's disease and was built as a robotics project.

![The prototype: a black 3D-printed handle with a blue servo inside it, and a second servo on the bracket that carries the spoon](hardware/prototype.jpg)

*The prototype, opened up and without the spoon. The sensor and the inside servo sit in the handle. The outer servo rides on the moving bracket.*

> **Status:** the prototype was built and briefly tested with an earlier version of the firmware, but how much it reduces the shaking was not measured. The firmware here is a later rewrite. It compiles for the NodeMCU ESP8266, but so far it has only run in a simulation. The results below come from there.

## Test on the prototype

![A hand tilts the handle, and the two servos turn the spoon the other way, but too far](hardware/prototype_test.gif)

This clip shows the prototype with an earlier version of the firmware. The servos react to the hand, but the spoon does not stay level: when the handle tips down, the spoon tips up too far. That firmware had two problems:

- **Too much correction.** It used PID control with a gain of 1.65 to 1.9, depending on the version, so the servos turned much further than the hand. On this spoon, one degree of servo turns the spoon by one degree, so the gain has to be 1.
- **Too late.** It smoothed the servo targets and limited how quickly the servos could speed up. Both added to the servos' own delay.

The firmware in this repository was rewritten to fix both. Its gain is 1, and it aims for where the hand is about to be, which makes up for the servo delay.

## Simulation results

These numbers come from a simulation. None of them were measured on the real spoon.

In the simulation, the firmware cuts a steady 5 Hz tremor to about a fifth.

![Line chart: the spoon shakes as much as the handle until tremor cancelling is switched on, then stays within 2 degrees while the handle keeps swinging by about 5](experiments/results/tilt_over_time.svg)

The table shows how much of the hand's shake reaches the spoon. Lower is better.

| Simulated tremor | Cancelling off | Copying the hand | Look-ahead |
|---|---:|---:|---:|
| 5 Hz, steady hand | 93% | 104% | **18%** |
| 5 Hz, eating movement | 92% | 104% | **21%** |
| 4 Hz | 95% | 83% | **17%** |
| 6 Hz | 91% | 125% | **22%** |
| 5 Hz, small (2°) | 90% | 100% | **22%** |
| 5 Hz, strong (9°) | 93% | 113% | **28%** |
| Irregular | 95% | 104% | **57%** |

- **Cancelling off** only keeps the spoon level during slow movements.
- **Copying the hand** turns the spoon back by the angle the handle has just turned. It helps a little at 4 Hz but makes faster tremor worse, because the servos arrive too late.
- **Look-ahead** is how the firmware works: it aims for where the hand is about to be.

With no simulated tremor, the spoon is on average 0.7° off level (RMS) while the handle swings by about 15° each way.

Simulated faults make little difference. About 20% of the shake gets through with a bad sensor reading every half second, and also once the sensor has recovered from being unplugged or from a power dip. With the sensor mounted 10° crooked, it is 27%.

## How it works

```mermaid
flowchart LR
  sensor["MPU6050 sensor<br/>200 readings/s"] --> tilt["Tilt<br/>Kalman filter"]
  tilt --> tremor["Tremor<br/>tracker, 3–8 Hz"]
  tilt --> ahead["Look-ahead<br/>by the delay L"]
  tremor --> ahead
  ahead --> servos["Two SG90 servos<br/>50 pulses/s"]
```

1. **Tilt.** A Kalman filter on each axis combines the gyro, which is fast but drifts, with the accelerometer, which does not drift but is disturbed by shaking. The accelerometer only corrects slowly, so shaking does not make the spoon lean.
2. **Tremor.** Tremor repeats, so it can be predicted. The tracker follows two waves on each axis, one at the tremor frequency and one at twice that, and keeps matching their frequency, size and timing to the gyro. This is the idea behind the weighted-frequency Fourier linear combiner, used by [Riviere, Rader and Thakor (1998)](https://doi.org/10.1109/10.686791) to cancel hand tremor in microsurgery.
3. **Look-ahead.** The spoon arrives tens of milliseconds late, because the sensor, the servo pulses and the motor all take time. At 5 Hz, a delay of 35 ms is already about a sixth of a tremor cycle. The firmware turns the tracked waves forward by this delay, `L`, and sends the servos there.
4. **Servo pulses.** A hardware timer makes the pulses, so updating two servos never holds up the sensor readings.

This is feed-forward control, not PID: the only sensor is in the handle, so nothing tells the firmware where the spoon really is.

`L` has to match the servos. A servo that is faster or slower than expected needs a different value, so it is tuned on the real spoon:

![Line chart: shake reaching the spoon against the look-ahead L. The best value is 25 ms for a fast servo, 35 ms for a typical one and 60 ms for a slow one](experiments/results/look_ahead.svg)

## Hardware

- NodeMCU ESP8266 board
- MPU6050 sensor module, flat in the handle, chip side up, with its Y axis along the handle
- Two SG90 servos that drive their brackets directly. The inside servo twists the spoon about the handle's long axis, and the outer servo tips it up and down
- 5 V, 2 A supply for the servos. The prototype uses a battery and a buck converter that brings its voltage down to 5 V
- 3D-printed handle and brackets

![The test setup on a desk: a hand holds the spoon, next to a breadboard, a battery and a buck converter. A laptop shows a drawing of the spoon and its angles](hardware/test_setup.jpg)

*The test setup: the spoon in the hand, the breadboard, the battery with its buck converter, and a laptop showing the angles live. The dashboard on the laptop is not in this repository yet.*

| Connection | NodeMCU pin |
|---|---|
| MPU6050 VCC | 3V3 |
| MPU6050 GND and AD0 | GND |
| MPU6050 SDA | D2 |
| MPU6050 SCL | D1 |
| Inside servo signal | D5 |
| Outer servo signal | D6 |

Power the servos from the separate 5 V supply, not from the NodeMCU, and join all grounds.

The sketch also compiles for ESP32 boards. Their pins are set at the top of the file.

## Set it up

1. In the Arduino IDE, install the [ESP8266 board package](https://arduino-esp8266.readthedocs.io/en/latest/installing.html) and select **NodeMCU 1.0 (ESP-12E Module)**. No other libraries are needed.
2. Open [`firmware/tremor_spoon/tremor_spoon.ino`](firmware/tremor_spoon/tremor_spoon.ino) and upload it.
3. Open the Serial Monitor at 115200 baud, with the line ending set to Newline.
4. Set the resting angle of each servo, starting from `I 90` and `O 180`, until the spoon sits level. Send `S` to save.
5. Send `G` and hold the handle still in its eating position for two seconds. From now on this happens by itself at power-up.
6. Tilt the handle slowly each way. The spoon should stay level. If it leans further than the handle, change the sign of `INSIDE_DIRECTION` (twisting) or `OUTER_DIRECTION` (tipping up and down) at the top of the sketch.
7. Shake the handle and try values from `L 20` to `L 60`. Keep the one that leaves the spoon steadiest and send `S`.

To show the effect, shake the handle and switch between `T 0` (cancelling off) and `T 100` (on). The Serial Plotter draws the angles live.

| Command | What it does |
|---|---|
| `G` | Calibrate and start |
| `M` | Stop and return to the resting angles |
| `I <angle>` | Resting angle of the inside servo, 0 to 180 (when stopped) |
| `O <angle>` | Resting angle of the outer servo, 122 to 238, where 180 is flat (when stopped) |
| `L <ms>` | Servo delay to look ahead by, 0 to 120 |
| `T <%>` | Strength of the tremor cancelling, 0 to 150 |
| `K <%>` | Strength of the whole correction, 0 to 150 |
| `P` | Show the settings |
| `S` | Save the resting angles and settings |
| `?` | List the commands |

## Run the simulation

The simulation runs the real sketch, unchanged, on a PC. It needs the `g++` compiler and Python 3 with NumPy and Matplotlib:

```
python experiments/simulation/run.py
```

This takes under a minute, prints the numbers above and redraws both charts. Another compiler may give slightly different numbers.

- **Hand:** a tremor of about 5° with slowly changing size and frequency, plus sideways shaking. A second wave at twice the tremor frequency, 15% as large, makes it less regular. Every case except the first also has slow eating movements.
- **Sensor:** the MPU6050's registers, noise, offsets and filter delay, mounted about 2° crooked.
- **Servos:** each pulse gives the motor a short push. SG90 data sheets give 0.1 s per 60°, which is 600°/s. The typical model runs at 500°/s, and the results were also checked at 600°/s and 380°/s.
- **Timing:** sensor readings and serial messages take as long as they do at the real connection speeds. The calculations are assumed to take 1 ms per reading, an estimate for the NodeMCU. If they took 2.5 ms, 22% of the shake would get through instead of 20%.

"Shake" means the RMS tilt between 2.5 and 12 Hz, over both axes. Each number is the average of three random hands.

How the servos respond to small errors is an assumption, and the results depend on it.

## Limits

- The real reduction still has to be measured. A second MPU6050 on the spoon (AD0 to 3.3 V, address 0x69) would do it, but the sketch does not read one yet.
- Irregular tremor is hard to predict: more than half of it still gets through.
- The table assumes that `L` matches the servos. Left at 35 ms, 43% gets through with the fast servo and 66% with the slow one.
- This is a student prototype, not a medical device.

## Project layout

```
firmware/tremor_spoon/     Arduino sketch
experiments/simulation/    simulated hand, sensor and servos that run the sketch on a PC
experiments/results/       charts drawn by the simulation
hardware/                  photos and a clip of the prototype
```

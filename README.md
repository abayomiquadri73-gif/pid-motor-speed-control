# PID speed control of a DC motor (Arduino)

A closed-loop speed controller for a 12 V DC motor. The user types a target speed on a keypad, an encoder on the motor measures the actual speed, and a discrete PID controller on an Arduino Uno adjusts the PWM drive through an L298 H-bridge to hold the motor at that speed. The set speed and measured speed are shown on an I2C LCD, and the whole unit is mains-powered and housed in a 5 mm acrylic enclosure.

The controller was designed from a mathematical model of the motor and tuned with the Ziegler-Nichols step-response method, using speed data measured on the motor itself.

Built with Sakariyah Ibrahim Temitope.

| Finished unit | Inside the enclosure |
|---|---|
| ![Finished unit](images/07_finished_unit.jpg) | ![Inside the enclosure](images/06_enclosure_internal.jpg) |

## How it works

```
 Keypad ──► set speed ─┐
                       ▼
                ┌─────────────┐   PWM   ┌───────┐  voltage  ┌──────────┐
                │ Arduino Uno │ ──────► │ L298  │ ────────► │ DC motor │
                │  PID loop   │         └───────┘           └────┬─────┘
                └─────────────┘                                  │
                   ▲       │                                     │
   measured speed  │       └──► I2C LCD (set and actual rpm)     │
                   └────────────── encoder pulses ◄──────────────┘
```

1. The user types a speed in rpm and presses `#` to start. `D` stops the motor and `*` clears the input.
2. The encoder produces 11 pulses per motor revolution. An interrupt counts them, and every sample period the count is turned into rpm.
3. The PID controller compares the set speed with the measured speed and calculates a new speed command.
4. The command is converted to a PWM duty (0 to 255) on the L298 enable pin, which sets the average voltage across the motor.
5. The LCD shows the measured and set speeds, and each sample is printed to the serial port as a CSV line for logging.

## Hardware

| Part | Details |
|---|---|
| Microcontroller | Arduino Uno R3 (ATmega328P, 16 MHz) |
| Motor | JGA25-371 12 V DC gear motor, rated 750 mA, with an 11 PPR encoder |
| Motor driver | L298 dual H-bridge module (up to 46 V, 2 A per channel) |
| Input | 4x4 membrane keypad |
| Display | 16x2 LCD with I2C backpack (address 0x27) |
| Power | Two 12 V DC supplies from the mains: one for the L298 and motor, one for the Arduino |
| Enclosure | 5 mm clear acrylic box with the motor, keypad and LCD mounted on the panel |

![Circuit diagram](images/01_circuit_diagram.jpg)

### Pin connections

| Arduino pin | Connected to |
|---|---|
| D2 (INT0) | Encoder channel A |
| D3 | Encoder channel B |
| D4 | L298 IN1 (IN2 tied to GND, one direction) |
| D5 (PWM) | L298 ENA |
| D6 to D9 | Keypad columns |
| D10 to D13 | Keypad rows |
| A4, A5 | LCD SDA, SCL |

## Motor model

The armature circuit and the rotor give two equations, one electrical and one mechanical:

$$V = Ri + L\frac{di}{dt} + K\dot{\theta}, \qquad J\ddot{\theta} + b\dot{\theta} = Ki$$

where $V$ is the armature voltage, $i$ the current, $R$ and $L$ the armature resistance and inductance, $J$ the rotor inertia, $b$ the viscous friction, $\dot{\theta}$ the shaft speed and $K$ the torque and back-emf constant (equal in SI units). Taking Laplace transforms and eliminating the current gives the transfer function from voltage to speed:

$$\frac{\dot{\Theta}(s)}{V(s)} = \frac{K}{(Ls + R)(Js + b) + K^2}$$

With speed and current as states, the same model in state-space form is

$$\frac{d}{dt}\begin{bmatrix}\dot{\theta}\\ i\end{bmatrix} = \begin{bmatrix}-b/J & K/J\\ -K/L & -R/L\end{bmatrix}\begin{bmatrix}\dot{\theta}\\ i\end{bmatrix} + \begin{bmatrix}0\\ 1/L\end{bmatrix}V$$

The motor's datasheet does not give $R$, $L$, $J$ and $b$, so the controller was tuned from a measured step response instead.

## Controller design

### Ziegler-Nichols tuning

A step in PWM was applied with the loop open and the speed was logged. A tangent drawn at the steepest point of the response gives the apparent dead time $L$ and time constant $T$:

![Open-loop step response with tangent construction](images/02_open_loop_tangent_method.png)

From the plot, $L$ = 6 s and $T$ = 4 s. The Ziegler-Nichols step-response rules give:

| Parameter | Rule | Value |
|---|---|---|
| $K_p$ | $1.2\,T/L$ | 0.8 |
| $T_i$ | $2L$ | 12 s |
| $T_d$ | $0.5L$ | 3 s |
| $K_i = K_p/T_i$ | | 0.067 s⁻¹ |
| $K_d = K_p T_d$ | | 2.4 s |

The continuous controller is

$$C(s) = K_p + \frac{K_i}{s} + K_d s = 0.8 + \frac{0.067}{s} + 2.4s$$

### Discretisation

The Arduino runs the controller at a fixed sample time $T_s$ = 4 s. Replacing $s$ with the Tustin (bilinear) approximation

$$s = \frac{2}{T_s}\,\frac{z - 1}{z + 1}$$

and collecting terms over the common denominator $z^2 - 1$ gives

$$C(z) = \frac{2.134 - 2.132\,z^{-1} + 0.534\,z^{-2}}{1 - z^{-2}}$$

which becomes the difference equation run in the firmware:

$$u[k] = u[k-2] + 2.134\,e[k] - 2.132\,e[k-1] + 0.534\,e[k-2]$$

Here $e[k]$ is the speed error (set speed minus measured speed) and $u[k]$ is the speed command, which is limited to the motor's range and scaled to a PWM duty.

### Speed measurement

Over a sample period of $\Delta t$ milliseconds the encoder counts $n$ pulses, so the speed is

$$\text{rpm} = \frac{60\,000 \; n}{\text{PPR} \cdot \Delta t}, \qquad \text{PPR} = 11$$

The firmware measures $\Delta t$ with `millis()` instead of assuming it, and copies the pulse counter with interrupts briefly disabled so a pulse arriving mid-read cannot corrupt it.

## Measured results

The plots below come from speed data logged on the motor through the encoder and serial port, one sample per second, with the loop open. The raw data is in [`data/`](data) and the plots are made by [`scripts/analyse_open_loop.py`](scripts/analyse_open_loop.py).

![Open-loop speed at four PWM values](images/08_open_loop_pwm_tests.png)

| PWM duty | Duty (%) | 10 to 90% rise time (s) | Steady speed (rpm) |
|---|---|---|---|
| 60 | 23.5 | 10 | 1930 |
| 100 | 39.2 | 22 | 3089 |
| 150 | 58.8 | 37 | 4687 |
| 255 | 100 | 40 | 7614 |

Steady-state speed rises almost exactly in proportion to PWM duty: a straight-line fit gives 29.2 rpm per PWM step with R² = 0.999. This near-linear behaviour is what makes a fixed-gain PID controller a good fit for this motor across its speed range.

![Steady speed against PWM duty](images/09_speed_vs_pwm.png)

![Open-loop step test](images/10_open_loop_step_test.png)

## Testing

Each part was tested on its own before assembly:

- Motor driver: PWM duty was stepped from the Arduino and the motor speed followed the duty smoothly.
- Encoder: pulses were read by the interrupt and converted to rpm, giving the open-loop data above.
- LCD: set speed, measured speed and keypad input displayed correctly, with and without the backlight.
- Keypad: all 16 keys registered correctly on the serial monitor.

| Motor driver test | Encoder motor test |
|---|---|
| ![Motor driver test](images/03_motor_driver_test.jpg) | ![Encoder motor test](images/04_encoder_motor_test.jpg) |

![Enclosure before assembly](images/05_enclosure.jpg)

## Using the code

1. Install the Arduino IDE.
2. In the Library Manager, install **Keypad** (Mark Stanley, Alexander Brevig) and **LiquidCrystal I2C** (Frank de Brabander).
3. Open `code/pid_motor_speed/pid_motor_speed.ino`, select Arduino Uno and upload.
4. Type a speed on the keypad and press `#`.
5. To log a run, open the Serial Monitor at 9600 baud. Each line is `time_s,setpoint_rpm,speed_rpm,pwm`, ready to paste into Excel or load with pandas.

To regenerate the plots from the measured data:

```
pip install numpy pandas matplotlib
python scripts/analyse_open_loop.py
```

## Repository structure

```
pid-motor-speed-control/
├── README.md
├── code/pid_motor_speed/pid_motor_speed.ino   Arduino firmware
├── data/                                      Measured open-loop speed data (CSV)
├── scripts/analyse_open_loop.py               Plots and summary of the measured data
└── images/                                    Photos, circuit diagram and plots
```

## Possible improvements

- Run the controller much faster. A 4 s sample time is the same length as the motor's time constant, so the loop can only correct slowly. Sampling every 20 to 50 ms, with the gains re-derived for that sample time, would give a far quicker response.
- Use both encoder channels (quadrature decoding) to measure direction and double or quadruple the resolution.
- Add load tests that log closed-loop speed while a brake or extra mass is applied, to measure settling time and disturbance recovery.
- Estimate $R$, $L$, $J$ and $b$ from bench measurements, so the controller can be designed from the full model and checked in simulation before tuning on the hardware.
- Drive L298 IN2 from a spare pin so the motor can reverse, and add a current sensor for overload protection.

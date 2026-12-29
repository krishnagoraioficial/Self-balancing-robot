# Two-Wheeled Self-Balancing Robot with Mobile Manipulator (eYRC KrishiBalancer)

[![Status](https://img.shields.io/badge/Status-Completed_(Level_2)-success)](#competition-achievement--media)
[![Competition](https://img.shields.io/badge/eYRC_2025--26-KrishiBalancer_(Team_2183)-blue)](#competition-achievement--media)
[![Platform](https://img.shields.io/badge/MCU-Arduino_Nano_(ATmega328P)-00979D)](#hardware-architecture--pinout)
[![Control](https://img.shields.io/badge/Control-Cascaded_Dual--PID_(250Hz%20%2F%2025Hz)-orange)](#control-system-architecture)
[![App](https://img.shields.io/badge/Teleop-HC--05_Bluetooth_%2B_Android_APK-green)](#bluetooth-teleoperation--manipulator-fsm)

> **Control & Robotics Engineering Portfolio Project** — Full mathematical modeling, state-space linearization, sensor fusion, multi-rate cascaded PID stabilization, actuator nonlinearity compensation, and non-blocking embedded firmware for an underactuated two-wheeled inverted pendulum robot with a 2-DOF pick-and-place manipulator.

---

## Table of Contents

1. [Project Overview & Achievement](#project-overview--achievement)
2. [Video Demonstrations & Hardware Gallery](#video-demonstrations--hardware-gallery)
3. [Control System Architecture](#control-system-architecture)
4. [Mathematical Modeling of the Plant (Wheeled Inverted Pendulum)](#mathematical-modeling-of-the-plant-wheeled-inverted-pendulum)
5. [Sensor Fusion & Feedback Loops](#sensor-fusion--feedback-loops)
6. [Cascaded Dual-PID Controller Design & Equations](#cascaded-dual-pid-controller-design--equations)
7. [Firmware Implementation Highlights (Code Examples)](#firmware-implementation-highlights-code-examples)
8. [Iterative Gain Tuning Across Competition Tasks](#iterative-gain-tuning-across-competition-tasks)
9. [Bluetooth Teleoperation & Manipulator FSM](#bluetooth-teleoperation--manipulator-fsm)
10. [Hardware Architecture & Pinout](#hardware-architecture--pinout)
11. [Repository Structure](#repository-structure)
12. [Build & Deployment Instructions](#build--deployment-instructions)

---

## Project Overview & Achievement

Developed for the **e-Yantra Robotics Competition (eYRC 2025–26, IIT Bombay)** under the **KrishiBalancer (Theme KB)** track, this robot stabilizes an unstable two-wheeled inverted pendulum chassis while traversing agricultural terrain obstacles (bumps, ramps, and gravel strips) and executing remote pick-and-place delivery of 5×5×5 cm fertilizer payloads.

- **Team ID:** `2183`
- **Role & Authors:** **Krishna Gorai** (Lead — Control Theory, Tuning & Embedded Firmware, IIT Madras), Rahul Mahato, Uma Sankar Mahato, Sudeshna Sau
- **Result:** **Level 2 Certificate of Completion** — full hardware implementation ranked in the **Top 10–30 teams** nationally ([Certificate PDF](docs/certificate_krishna_gorai.pdf) | [Verify ID `EYRC2025-261776172423.267UXXPSK72`](http://certificate.e-yantra.org/validate/EYRC2025-261776172423.267UXXPSK72))

---

## Video Demonstrations & Hardware Gallery

- **Balancing & Stabilization Demo:** [Watch on YouTube](https://www.youtube.com/watch?v=VVW-HuKgiSw)
- **Final Task-6 Arena Implementation:** [Watch on YouTube](https://youtu.be/3Z3nIQWW60Y?si=QJvgUfsLYJI2SBg8)

| Front View (PCB, Nano & Buck) | Left View (2-DOF Manipulator) | Top View (Chassis Footprint) | Arena Setup (Task 3A) |
| :---: | :---: | :---: | :---: |
| <img src="media/front_view.jpg" width="210" alt="Front view of self-balancing robot"/> | <img src="media/left_view.jpg" width="210" alt="Left view showing arm and gripper"/> | <img src="media/top_view.jpg" width="210" alt="Top view of robot chassis"/> | <img src="docs/arena_setup.jpeg" width="210" alt="eYRC KrishiBalancer arena"/> |

---

## Control System Architecture

A two-wheeled inverted pendulum is **underactuated** (1 longitudinal control input via symmetric wheel torque, 2 coupled degrees of freedom: chassis pitch $\theta$ and linear position/velocity $x, \dot{x}$) and exhibits **non-minimum phase** behavior: to accelerate forward ($\ddot{x} > 0$), the wheels must initially reverse slightly to pitch the center of mass forward ($\theta > 0$).

To achieve simultaneous upright stabilization and velocity tracking, the firmware implements a **multi-rate cascaded dual-PID architecture** with a $10\times$ **time-scale separation** between the inner attitude loop ($250\text{ Hz}$, $T_{s,\theta} = 4\text{ ms}$) and the outer velocity loop ($25\text{ Hz}$, $T_{s,v} = 40\text{ ms}$):

```mermaid
flowchart LR
    Vref["Cmd Velocity v_target (F/B/O)"] --> Ramp["Slew-Rate Limiter (accel = 2.3/40ms)"]
    Ramp --> SumV((" + "))
    EncFb["Encoder Odometry v_enc (25 Hz)"] -->| - | SumV
    SumV -->|e_v| SpeedPID["Outer Speed PID (Kp=0.045, Ki=0.008, Kd=0.001)"]
    SpeedPID --> Sat["Tilt Saturation (-12 deg to +12 deg)"]
    Sat --> Trim["+ Equilibrium Trim (-0.729 deg)"]
    Trim -->|theta_ref| SumP((" + "))
    ImuFb["MPU6050 Complementary Filter (250 Hz)"] -->| - | SumP
    SumP -->|e_theta| PitchPID["Inner Pitch PID (Kp=45.5, Ki=0.04, Kd=1.34)"]
    PitchPID -->|u_pitch| Safety{"Fall Cutoff? abs(theta) > 35 deg"}
    Safety -->|No| MixL((" + "))
    Safety -->|No| MixR((" + "))
    Safety -->|Yes: u=0, Reset PIDs| Plant
    TurnCmd["Turn Offset u_turn (+/- 20 PWM)"] -->| + | MixL
    TurnCmd -->| - | MixR
    MixL --> DeadL["Deadband Gate (+/- 8 PWM) & H-Bridge"]
    MixR --> DeadR["Deadband Gate (+/- 8 PWM) & H-Bridge"]
    DeadL --> Plant["WIP Plant (L298N + N20 Motors + Chassis)"]
    DeadR --> Plant
    Plant -->|Angle Y| ImuFb
    Plant -->|Counts L,R| EncFb
```

---

## Mathematical Modeling of the Plant (Wheeled Inverted Pendulum)

### 1. Generalized Coordinates & Physical Parameters

Define the longitudinal generalized coordinates $\mathbf{q} = [x, \theta]^T$:

- $x = r_w \phi$: linear displacement of the wheel axle along the ground ($\phi$: wheel rotation angle, $r_w$: wheel radius).
- $\theta$: pitch angle of the chassis pendulum from the upright vertical ($\theta = 0$ at vertical; $\theta > 0$ pitched forward).
- $m_w, I_w$: mass and rotational inertia of the wheel assembly; $m_b, I_b$: mass and centroidal pitch inertia of the chassis; $l$: distance from the wheel axle to the chassis center of mass (CoM).

### 2. Euler-Lagrange Equations of Motion

The total kinetic energy $T$ combines wheel translation/rotation and body translation/rotation:

$$
T = \frac{1}{2}\left(m_w + \frac{I_w}{r_w^2}\right)\dot{x}^2 + \frac{1}{2}m_b\left[(\dot{x} + l\dot{\theta}\cos\theta)^2 + (l\dot{\theta}\sin\theta)^2\right] + \frac{1}{2}I_b\dot{\theta}^2
$$

Taking the ground plane at the wheel axle as zero potential, the gravitational potential energy is:

$$
V = m_b g l \cos\theta
$$

Forming the Lagrangian $\mathcal{L} = T - V$ and applying $\frac{d}{dt}\left(\frac{\partial \mathcal{L}}{\partial \dot{q}_i}\right) - \frac{\partial \mathcal{L}}{\partial q_i} = Q_i$ with generalized wheel traction force $F_x = \frac{\tau_w}{r_w}$ and reaction torque $-\tau_w$ on the body yields the coupled nonlinear dynamics:

$$
\left(m_w + m_b + \frac{I_w}{r_w^2}\right)\ddot{x} + m_b l \cos\theta\,\ddot{\theta} - m_b l \sin\theta\,\dot{\theta}^2 = \frac{\tau_w}{r_w} - b_x \dot{x}
$$

$$
m_b l \cos\theta\,\ddot{x} + \left(I_b + m_b l^2\right)\ddot{\theta} - m_b g l \sin\theta = -\tau_w - b_\theta \dot{\theta}
$$

where $\tau_w = \tau_L + \tau_R$ is the combined wheel torque from the geared N20 DC motors, and $b_x, b_\theta$ capture viscous rolling and bearing damping.

### 3. DC Motor & H-Bridge Actuator Model

For a geared DC motor with gear ratio $N$, torque constant $K_t$, back-EMF constant $K_e$, armature resistance $R_a$, and effective drive voltage $V_m = \frac{u_{\text{pwm}}}{255} V_{\text{bus}}$:

$$
\tau_w = \frac{2 N K_t}{R_a}\left(V_m - N K_e \frac{\dot{x}}{r_w}\right) = \alpha_m u_{\text{pwm}} - \beta_m \dot{x}
$$

Thus the PWM command acts approximately as a torque/force source with internal back-EMF velocity damping $\beta_m$.

### 4. Small-Angle Linearization & State-Space Representation

Linearizing around the upright equilibrium $(\theta, \dot{\theta}) \approx (0, 0)$ using $\sin\theta \approx \theta$, $\cos\theta \approx 1$, and $\dot{\theta}^2 \approx 0$:

$$
M_{\text{eff}} \ddot{x} + m_b l \ddot{\theta} = \frac{\tau_w}{r_w} - b_x \dot{x}
$$

$$
m_b l \ddot{x} + J_{\text{eff}} \ddot{\theta} - m_b g l \theta = -\tau_w - b_\theta \dot{\theta}
$$

where $M_{\text{eff}} = m_w + m_b + \frac{I_w}{r_w^2}$ and $J_{\text{eff}} = I_b + m_b l^2$. Solving the $2\times 2$ inertia matrix $\mathbf{M}$ (with determinant $\Delta = M_{\text{eff}} J_{\text{eff}} - (m_b l)^2 > 0$) yields the linear time-invariant (LTI) state-space model with state $\mathbf{x} = [x,\ \dot{x},\ \theta,\ \dot{\theta}]^T$ and control input $u = u_{\text{pwm}}$:

$$
\dot{\mathbf{x}} = \mathbf{A}\mathbf{x} + \mathbf{B}u, \qquad \mathbf{y} = \mathbf{C}\mathbf{x}
$$

$$
\mathbf{A} = \begin{bmatrix}
0 & 1 & 0 & 0 \\
0 & a_{22} & a_{23} & a_{24} \\
0 & 0 & 0 & 1 \\
0 & a_{42} & a_{43} & a_{44}
\end{bmatrix}, \qquad
\mathbf{B} = \begin{bmatrix}
0 \\ b_2 \\ 0 \\ b_4
\end{bmatrix}, \qquad
\mathbf{C} = \begin{bmatrix}
0 & 1 & 0 & 0 \\
0 & 0 & 1 & 0
\end{bmatrix}
$$

where the gravity-induced pitch stiffness term is strictly positive ($a_{43} = \frac{M_{\text{eff}} m_b g l}{\Delta} > 0$), placing an open-loop pole in the **Right-Half Plane (RHP)** at approximately:

$$
p_{\text{unstable}} \approx +\sqrt{a_{43}} = +\sqrt{\frac{M_{\text{eff}} m_b g l}{M_{\text{eff}} J_{\text{eff}} - (m_b l)^2}} > 0
$$

Because $p_{\text{unstable}} > 0$, the uncontrolled plant diverges exponentially ($\theta(t) \sim e^{p_{\text{unstable}} t}$), requiring fast derivative damping ($K_{d,\theta}$) and proportional restoring gain ($K_{p,\theta}$) to shift the closed-loop poles into the Left-Half Plane (LHP).

### 5. Transfer Functions & Why Cascaded Control Works

Taking the Laplace transform (neglecting light viscous damping to expose pole-zero structure), the pitch plant from torque input $U(s)$ to pitch angle $\Theta(s)$ has the form:

$$
G_{p,\theta}(s) = \frac{\Theta(s)}{U(s)} = \frac{-b_4 s}{s^3 + c_2 s^2 - a_{43} s - c_0}
$$

while the outer velocity dynamics coupled through the closed inner pitch loop follow the classic inverted-pendulum acceleration relation:

$$
\ddot{x} \approx -\frac{J_{\text{eff}} - m_b l r_w}{m_b l r_w}\ddot{\theta} + g\theta \quad \xrightarrow{\text{quasi-steady }\ddot{\theta}\approx 0} \quad G_{p,v}(s) = \frac{V(s)}{\Theta_{\text{ref}}(s)} \approx \frac{g}{s}
$$

This clean $g/s$ outer-loop relationship (tilt forward $\implies$ accelerate forward) is why controlling **velocity via target pitch angle** ($\theta_{\text{ref}}$) decouples locomotion from fast attitude stabilization.

---

## Sensor Fusion & Feedback Loops

```mermaid
flowchart TB
    subgraph IMU["Inner Feedback: Attitude (250 Hz)"]
        Acc["Accelerometer (a_x, a_y, a_z) + Acc Offsets"] --> Atan["Tilt Angle: atan2(a_x, sqrt(a_y^2 + a_z^2))"]
        Gyro["Gyroscope (omega_y) + Gyro Offsets"] --> Int["Discrete Integration: theta(k-1) + omega_y * dt"]
        Atan -->|"1 - alpha (low-freq drift anchor)"| CF["Complementary Filter (MPU6050_light)"]
        Int -->|"alpha ~ 0.98 (high-freq response)"| CF
        CF --> PitchVal["pitchAngle (deg)"]
    end

    subgraph Odom["Outer Feedback: Wheel Velocity (25 Hz)"]
        EncL["Left Encoder (Pins 7, 8)"] --> DiffL["dL = encL - lastEncL"]
        EncR["Right Encoder (Pins 2, 3)"] --> DiffR["dR = encR - lastEncR"]
        DiffL --> Avg["speedInput = 0.5 * (dL + dR)"]
        DiffR --> Avg
    end
```

1. **Attitude Estimation (`MPU6050_light`):**
   - Static calibration offsets stored in firmware: Gyro `(-1.06, -1.99, -1.14)` deg/s and Accel `(0.025, 0.025, -0.02)` g.
   - Complementary filter fuses high-pass filtered gyroscope integration with low-pass filtered accelerometer gravity projection every loop cycle:
   
   $$
   \theta[k] = \alpha\left(\theta[k-1] + (\dot{\theta}_y[k] - b_{g,y})\Delta t\right) + (1 - \alpha)\,\theta_{\text{acc}}[k]
   $$

2. **Encoder Odometry (`Encoder.h`):**
   - Right encoder uses hardware external interrupts (`D2`, `D3`); left encoder uses fast pin polling (`D7`, `D8`).
   - Sampled strictly on a $T_{s,v} = 40\text{ ms}$ clock to avoid quantization noise at low speeds:

   $$
   v_{\text{enc}}[k] = \frac{\left(e_L[k] - e_L[k-1]\right) + \left(e_R[k] - e_R[k-1]\right)}{2}
   $$

---

## Cascaded Dual-PID Controller Design & Equations

### 1. Outer Loop — Velocity & Obstacle-Push Control ($T_{s,v} = 40\text{ ms}$)

To prevent step commands (`F` / `B`) from inducing violent pitch impulses, the target velocity is first passed through a **slew-rate limiter** ($\Delta v_{\max} = 2.3$ counts per $40\text{ ms}$ step):

$$
v_{\text{sp}}[k] = \text{clip}\left(v_{\text{target}},\, v_{\text{sp}}[k-1] - a_{\max},\, v_{\text{sp}}[k-1] + a_{\max}\right), \qquad a_{\max} = 2.3
$$

With velocity error $e_v[k] = v_{\text{sp}}[k] - v_{\text{enc}}[k]$ and gains $K_{p,v} = 0.045$, $K_{i,v} = 0.008$, $K_{d,v} = 0.001$:

$$
u_{\text{speed}}[k] = K_{p,v} e_v[k] + K_{i,v} \sum_{j=0}^{k} e_v[j]\,T_{s,v} + K_{d,v}\frac{e_v[k] - e_v[k-1]}{T_{s,v}}
$$

The output is clamped to $\theta_{\max} = \pm 12^\circ$ (`MAX_TILT_FROM_SPEED = 12`) to ensure enough forward lean to climb bumps/ramps without exceeding the recovery envelope, and summed with the empirical center-of-mass trim $\theta_0 = -0.729^\circ$:

$$
\theta_{\text{ref}}[k] = \theta_0 + \text{sat}\left(u_{\text{speed}}[k],\, -12^\circ,\, +12^\circ\right)
$$

### 2. Inner Loop — High-Rate Pitch Stabilization ($T_{s,\theta} = 4\text{ ms}$)

With pitch error $e_\theta[k] = \theta_{\text{ref}}[k] - \theta[k]$ and tuned gains $K_{p,\theta} = 45.50$, $K_{i,\theta} = 0.040$, $K_{d,\theta} = 1.3400$:

$$
u_{\text{pitch}}[k] = \text{sat}\left(K_{p,\theta} e_\theta[k] + K_{i,\theta} \sum_{j=0}^{k} e_\theta[j]\,T_{s,\theta} + K_{d,\theta}\frac{e_\theta[k] - e_\theta[k-1]}{T_{s,\theta}},\; -255,\; +255\right)
$$

### 3. Differential Steering, Deadband & Anti-Windup Safety

Differential PWM offsets execute yaw rotation (`TURN_SPEED = 20`):

$$
u_L = u_{\text{pitch}} + u_{\text{turn}}, \qquad u_R = u_{\text{pitch}} - u_{\text{turn}}
$$

Each wheel channel passes through a **static friction deadband gate** ($\delta_{\text{db}} = 8$ PWM counts) and an **emergency fall cutoff + integrator reset** when $\lvert \theta \rvert > 35^\circ$:

$$
u_{\text{out}, i} =
\begin{cases}
0, & \lvert \theta \rvert > 35^\circ \text{ or } \lvert u_i \rvert < 8 \\
\text{sat}(u_i, -255, 255), & \text{otherwise}
\end{cases}
$$

---

## Firmware Implementation Highlights (Code Examples)

Full production firmware is in [`code/final-code.ino`](code/final-code.ino). Below are the core control patterns used on the ATmega328P.

### 1. Multi-Rate Cascaded Loop & Anti-Windup Safety Gate

```cpp
// Update complementary-filtered pitch from MPU6050
mpu.update();
pitchAngle = mpu.getAngleY();

// Fall safety cutoff & integrator anti-windup reset
if (abs(pitchAngle) > FALL_ANGLE) {
  rotateMotor(0, 0);
  targetSpeed = 0;
  speedSetpoint = 0;
  turnPWM = 0;
  noTone(BUZZER_PIN);

  // Toggling MANUAL -> AUTOMATIC clears accumulated PID integral terms
  pitchPID.SetMode(MANUAL);
  speedPID.SetMode(MANUAL);
  pitchPID.SetMode(AUTOMATIC);
  speedPID.SetMode(AUTOMATIC);
  return;
}

unsigned long now = millis();

// Outer Loop (25 Hz / 40 ms): Encoder velocity -> Target pitch tilt
if (now - lastSpeedTime >= 40) {
  long encL = encLeft.read();
  long encR = encRight.read();
  long dL = encL - lastEncL;
  long dR = encR - lastEncR;
  lastEncL = encL;
  lastEncR = encR;

  speedInput = (dL + dR) * 0.5;

  // Slew-rate limiter on speed setpoint
  if (speedSetpoint < targetSpeed) {
    speedSetpoint = min(speedSetpoint + acceleration, (double)targetSpeed);
  } else if (speedSetpoint > targetSpeed) {
    speedSetpoint = max(speedSetpoint - acceleration, (double)targetSpeed);
  }

  speedPID.Compute();
  lastSpeedTime = now;
}

// Cascade coupling: empirical CoM trim + bounded outer-loop tilt command
pitchSetpoint = -0.729 + speedOutput;

// Inner Loop (250 Hz / 4 ms): Pitch stabilization -> Wheel PWM
pitchPID.Compute();

rotateMotor((int)(pitchOutput + turnPWM), (int)(pitchOutput - turnPWM));
```

### 2. Deadband-Compensated Differential Motor Driver

```cpp
void rotateMotor(int left, int right) {
  if (abs(left) < MOTOR_DEADBAND) left = 0;
  if (abs(right) < MOTOR_DEADBAND) right = 0;

  left  = constrain(left, -255, 255);
  right = constrain(right, -255, 255);

  digitalWrite(IN1, left >= 0);
  digitalWrite(IN2, left < 0);
  digitalWrite(IN3, right < 0);
  digitalWrite(IN4, right >= 0);

  analogWrite(ENA, abs(left));
  analogWrite(ENB, abs(right));
}
```

### 3. Non-Blocking `millis()` Manipulator State Machine

Using `delay()` inside an inverted-pendulum loop would starve the 4 ms inner PID and cause immediate collapse. All pick (`G`) and place (`K`) sequences run asynchronously via non-blocking timers:

```cpp
void handleArmSequence() {
  if (sequenceState == 0) return;

  if (millis() - sequenceTimer > SEQUENCE_DELAY) {
    if (sequenceState == 1) {
      if (sequenceType == 1) servo2.write(gripOpen);       // Keep: release payload
      else if (sequenceType == 2) servo2.write(gripClose); // Grab: clamp payload
      sequenceState = 2;
      sequenceTimer = millis();
    } else if (sequenceState == 2) {
      currentArmPos = armUp;                               // Retract arm to safe carry height
      servo1.write(currentArmPos);
      sequenceState = 0;
    }
  }
}
```

---

## Iterative Gain Tuning Across Competition Tasks

All milestone firmwares are archived under [`code/task_progression/`](code/task_progression/), showing the systematic tuning progression from flat-ground balancing to obstacle-heavy arena traversal:

| Milestone | File | Inner Pitch ($K_p, K_i, K_d$) | Outer Speed ($K_p, K_i, K_d$) | Tilt Limit | Accel Ramp | Deadband | Notes |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **Task 3C** | [`task3c_balance_only.ino`](code/task_progression/task3c_balance_only.ino) | `38.5, 0.03, 0.80` | `0.100, 0.000, 0.0001` | `1.8°` | — | `8` | Static upright balance only |
| **Task 4A** | [`task4a_bluetooth_arm.ino`](code/task_progression/task4a_bluetooth_arm.ino) | `39.5, 0.035, 1.001` | `0.040, 0.008, 0.001` | `10°` | `1.7` | `5` | Added HC-05 + 2-DOF servo arm |
| **Task 4B** | [`task4b_obstacle_tuning.ino`](code/task_progression/task4b_obstacle_tuning.ino) | `39.5, 0.035, 1.001` | `0.040, 0.008, 0.001` | `10°` | `1.7` | `5` | Obstacle traversal & coding stds |
| **Task 5A** | [`task5a_smooth_accel.ino`](code/task_progression/task5a_smooth_accel.ino) | `40.1, 0.035, 1.001` | `0.045, 0.008, 0.001` | `10°` | `2.3` | `7` | Higher speed target (`95`) & turn (`17`) |
| **Task 5B** | [`task5b_arena_run.ino`](code/task_progression/task5b_arena_run.ino) | `45.30, 0.040, 1.345` | `0.045, 0.008, 0.001` | `12°` | `2.3` | `8` | Stiffer pitch damping for ramps/gravel |
| **Task 6 (Final)** | [`final-code.ino`](code/final-code.ino) | **`45.50, 0.040, 1.3400`** | **`0.045, 0.008, 0.001`** | **`12°`** | **`2.3`** | **`8`** | Safe boot (`Arm UP` + `Grip CLOSED`) |

---

## Bluetooth Teleoperation & Manipulator FSM

Navigation and pick-and-place commands are transmitted at `9600` baud over HC-05 from the custom MIT App Inventor Android controller ([`docs/Eyantra.apk`](docs/Eyantra.apk)):

```mermaid
stateDiagram-v2
    [*] --> IDLE: Boot with Arm UP 55 deg and Grip CLOSED 50 deg
    IDLE --> STATE_1_LOWER: Cmd K Keep or G Grab
    STATE_1_LOWER --> STATE_2_GRIP: 300 ms elapsed - Open K or Close G
    STATE_2_GRIP --> IDLE: 300 ms elapsed - Raise Arm UP 55 deg
```

| Command | Action | Firmware Effect |
| :---: | :--- | :--- |
| `F` / `B` | Drive Forward / Backward | Sets `targetSpeed = ±95` (ramped via `acceleration = 2.3`) |
| `L` / `R` | Turn Left / Right | Applies differential steering `turnPWM = ±20` |
| `O` | Stop | Resets `targetSpeed = 0`, `turnPWM = 0` |
| `G` | Grab Sequence | Non-blocking: Arm Down (`5°`) $\rightarrow$ 300 ms $\rightarrow$ Grip Close (`50°`) $\rightarrow$ 300 ms $\rightarrow$ Arm Up (`55°`) |
| `K` | Keep (Place) Sequence | Non-blocking: Arm Down (`5°`) $\rightarrow$ 300 ms $\rightarrow$ Grip Open (`0°`) $\rightarrow$ 300 ms $\rightarrow$ Arm Up (`55°`) |
| `U` / `D` | Manual Arm Trim | Steps arm servo angle by $\pm 5^\circ$ |
| `H` / `E` | Manual Gripper | Direct Gripper Close (`50°`) / Open (`0°`) |
| `V` / `v` | Buzzer | Acoustic feedback On (`2000 Hz`) / Off |

---

## Hardware Architecture & Pinout

- **Compute:** Arduino Nano (ATmega328P @ 16 MHz) mounted on the custom eYRC 2025-26 KrishiBalancer PCB
- **IMU:** MPU6050 6-Axis Accelerometer + Gyroscope (I2C)
- **Actuation:** Dual N20 Geared DC Motors with Quadrature Encoders via L298N Dual H-Bridge
- **Manipulator:** 2× MG90S Micro Servos (Arm Elevation + Parallel Gripper)
- **Telemetry / Radio:** HC-05 Bluetooth SPP Module (`9600` baud)
- **Power:** 3S 1000 mAh Li-Po Battery + XL4015 Buck Converter + Toggle Kill Switch

| Subsystem | Pin(s) | Function |
| :--- | :--- | :--- |
| **MPU6050 IMU** | `A4 (SDA)`, `A5 (SCL)` | I2C Accelerometer & Gyroscope Telemetry |
| **Left Motor (L298N)** | `D6 (ENA)`, `A2 (IN1)`, `A3 (IN2)` | Left Wheel PWM & H-Bridge Direction |
| **Right Motor (L298N)** | `D5 (ENB)`, `D9 (IN3)`, `D4 (IN4)` | Right Wheel PWM & H-Bridge Direction |
| **Left Encoder** | `D7`, `D8` | Quadrature Speed Feedback |
| **Right Encoder** | `D2`, `D3` | Interrupt-Driven Quadrature Speed Feedback |
| **Arm & Gripper Servos** | `D11` (Arm), `D10` (Gripper) | 2-DOF Manipulator PWM |
| **Buzzer** | `A1` | Command Ack & Telemetry Alert |
| **HC-05 Bluetooth** | `D0 (RX)`, `D1 (TX)` | 9600 baud Serial Command Link |

---

## Repository Structure

```text
Self-balancing-robot/
├── README.md
├── code/
│   ├── final-code.ino                        # Final Task-6 competition firmware
│   ├── task_progression/                     # Iterative firmware milestones (Task 3C -> Task 5B)
│   └── hardware_tests/                       # Unit sketches (MPU6050, Encoders, Motors, Servos, HC-05)
├── docs/
│   ├── Eyantra.apk                           # Custom Android Bluetooth controller app
│   ├── arena_setup.jpeg                      # Physical competition arena layout
│   ├── path_plan_task5b.pdf                  # Arena traversal & delivery trajectory plan
│   ├── task6_original_config.pdf             # Original competition configuration
│   ├── task6_bonus_config.pdf                # Bonus competition configuration
│   ├── component_checklist.pdf               # Official hardware BOM
│   ├── certificate_krishna_gorai.pdf         # eYRC 2025-26 Level 2 Certificate
│   └── obstacle_cad/                         # STL & engineering drawings for Bump, Ramp & Gravel obstacles
└── media/                                    # Robot build gallery (front, back, left, right, top)
```

---

## Build & Deployment Instructions

1. Install the **Arduino IDE** and the following libraries via Library Manager:
   - `MPU6050_light`
   - `PID` (`PID_v1.h` by Brett Beauregard)
   - `Encoder` (`Encoder.h` by Paul Stoffregen)
   - `Wire.h` and `Servo.h` (built-in)
2. Verify individual subsystems first using the sketches in [`code/hardware_tests/`](code/hardware_tests/) (always disconnect HC-05 `RX`/`TX` when flashing over USB).
3. Open [`code/final-code.ino`](code/final-code.ino), select **Arduino Nano (ATmega328P)**, and upload.
4. Install [`docs/Eyantra.apk`](docs/Eyantra.apk) on an Android device, pair with the HC-05 module, place the robot upright at power-on, and release once active balancing locks in.

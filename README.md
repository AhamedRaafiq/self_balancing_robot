# Autonomous Two-Wheeled Self-Balancing Robot (LQR & RL)

![Target](https://img.shields.io/badge/MCU-ESP32--S3--N8R8-blue)
![Framework](https://img.shields.io/badge/ESP--IDF-v6.0.2-red)
![Simulation](https://img.shields.io/badge/Physics-MuJoCo-green)
![Middleware](https://img.shields.io/badge/ROS%202-Jazzy-22314E)
![Control](https://img.shields.io/badge/Control-Discrete%20LQR%20%40%20500%20Hz-orange)
![License](https://img.shields.io/badge/License-MIT-lightgrey)

Two-wheeled inverted pendulum robot engineered with a custom 4-layer PCB (Flux.ai), ESP32-S3-N8R8 (500 Hz FreeRTOS), MPU-6500 IMU, JGA25-370 quadrature encoder gearmotors, and a TB6612FNG MOSFET H-bridge, backed by a MuJoCo digital twin, MATLAB/Python discrete LQR synthesis, and ROS 2 Jazzy configuration scaffolding.

<p align="center">
  <img src="assets/robot_hardware.png" alt="Self-Balancing Robot Prototype" width="420" />
</p>

> **Current Build Status:** Phase 3.4 is complete on `main` — dual-core ESP-IDF v6.0.2 scaffolding, TB6612FNG 20 kHz MCPWM driver, 4× PCNT encoder driver, battery ADC monitor, MPU-6500 400 kHz I²C driver with boot gyro calibration, and the 500 Hz complementary-filter / EMA state estimation loop are implemented. In `firmware/main/main.c`, motor standby (`STBY`) is currently held **LOW** for sensor-fusion bench testing ahead of closed-loop balancing bring-up.

---

## Table of Contents

- [System Architecture](#system-architecture)
- [Hardware Specifications](#hardware-specifications)
- [ESP32-S3 Pinout](#esp32-s3-pinout)
- [Dynamics & Discrete LQR Control](#dynamics--discrete-lqr-control)
- [Simulation & Validation Results](#simulation--validation-results)
- [Repository Structure](#repository-structure)
- [Setup, Build & Run](#setup-build--run)
- [Development Progress](#development-progress)
- [Known Consistency Notes](#known-consistency-notes)
- [License](#license)

---

## System Architecture

```mermaid
flowchart TB
    subgraph Offline["Design, Modeling & Simulation Pipeline"]
        M["MATLAB<br/>matlab/milestone2_lqr_design.m"]
        P["Python / MuJoCo Digital Twin<br/>sim/*.py & sim/robot_sbr.xml"]
        C["Codegen<br/>sim/generate_embedded_c.py"]
        R["ROS 2 Jazzy Config<br/>ros2_ws/src/sbr_bringup/config/lqr_params.yaml"]
        P --> C
        M -.->|"optional CSV gains"| C
        C --> H["firmware/main/lqr_gains.h"]
        C --> R
    end

    subgraph ESP32["ESP32-S3-N8R8 (FreeRTOS @ 1000 Hz tick, 240 MHz)"]
        subgraph Core0["Core 0 — Hard Real-Time (500 Hz / 2 ms)"]
            IMU["MPU-6500 Driver<br/>I²C 400 kHz (0x68)"]
            ENC["PCNT Quadrature Encoders<br/>4× decoding, 1 µs glitch filter"]
            EST["State Estimator<br/>Complementary Filter + EMA Velocity"]
            CTRL["Motor Output Stage<br/>(STBY held LOW in Step 3.4 bring-up)"]
            IMU --> EST
            ENC --> EST
            EST -.->|"next milestone"| CTRL
        end

        subgraph Core1["Core 1 — Comms & Diagnostics"]
            ADC["Battery ADC Monitor<br/>ADC1_CH0 (GPIO 1, 2 Hz poll)"]
            TEL["Serial Telemetry Task<br/>(20 Hz UART0)"]
            ADC --> TEL
        end

        EST -->|"g_robot_state"| TEL
    end

    H --> Core0

    subgraph HW["Hardware Plant"]
        MOT["TB6612FNG H-Bridge<br/>20 kHz MCPWM (1000 ticks)"]
        JGA["2× JGA25-370 12 V Gearmotors<br/>21.3:1 Gearbox + Hall Encoders"]
        PWR["3S 18650 + 20 A BMS<br/>LM2596 5 V Buck"]
        MOT --> JGA
        PWR --> MOT
        PWR --> ADC
    end

    CTRL --> MOT
    JGA --> ENC
```

---

## Hardware Specifications

Specifications below reflect the as-built parameters in `firmware/main/config.h`, `firmware/main/lqr_gains.h`, `sim/phase1_parameters.json`, and `sim/phase1_redesign_v2.json`.

### Electronics & Power

| Subsystem | Specification |
| --- | --- |
| **MCU & RTOS** | ESP32-S3-N8R8 (240 MHz dual-core, 8 MB DIO Flash @ 80 MHz, 8 MB Octal PSRAM @ 80 MHz), FreeRTOS (`CONFIG_FREERTOS_HZ=1000`) |
| **IMU** | MPU-6500 (`0x68`) over I²C @ 400 kHz; ±4 g accel (44.8 Hz DLPF), ±500 °/s gyro (41 Hz DLPF), 1 kHz internal sample rate |
| **Motor Driver** | TB6612FNG dual MOSFET H-bridge, driven by ESP32-S3 MCPWM @ 20 kHz (20 MHz timer, 1000-tick period) |
| **Actuators** | 2× JGA25-370 12 V brushed DC gearmotors with quadrature Hall encoders (21.3:1 gearbox, 70% efficiency) |
| **Power System** | 3S 18650 battery pack + 20 A BMS + LM2596 5 V converter |
| **Battery Monitor** | Voltage divider $R_1 = 21.5\text{ k}\Omega$, $R_2 = 5.1\text{ k}\Omega$ ($K = 5.215686$), ADC1_CH0 (GPIO 1), 12 dB attenuation; warnings at `9.9 V` (low) and `9.0 V` (critical) |

### Mechanical & Motor Parameters

| Parameter | Value | Source |
| --- | --- | --- |
| Total assembly mass ($m_{\text{total}}$) | `0.700 kg` | `lqr_gains.h`, `robot_sbr.xml` |
| Chassis / body mass ($m_{\text{body}}$) | `0.600 kg` | `lqr_gains.h`, `robot_sbr.xml` |
| Wheels mass ($m_{\text{wheels}}$, both) | `0.100 kg` (2 × `0.050 kg`) | `phase1_parameters.json` |
| Wheel radius ($R_w$) | `0.0335 m` (`33.5 mm`) | `lqr_gains.h`, `robot_sbr.xml` |
| Track width ($L$) | `0.1450 m` (`145.0 mm`) | `lqr_gains.h`, `robot_sbr.xml` |
| Measured assembly CoG height | `0.0900 m` (`90.0 mm` from ground) | `milestone2_lqr_design.m` |
| Isolated body axle-to-CoG ($l$) | `0.065917 m` (`65.9 mm`) | `lqr_gains.h`, `phase1_redesign_v2.json` |
| Chassis bounding box ($H \times D \times W$) | `0.180 × 0.055 × 0.120 m` | `phase1_parameters.json` |
| Body pitch inertia ($I_p$, about CoG) | `0.00177125 kg·m²` | `phase1_redesign_v2.json` |
| Reflected rotor inertia ($J_r$, total) | `0.00181476 kg·m²` (nominal prior) | `phase1_redesign_v2.json` |
| Armature resistance ($R_a$) | `10.0 Ω` | `lqr_gains.h` |
| Stall current ($I_{\text{stall}}$, per motor) | `1.20 A` | `lqr_gains.h` |
| Torque / back-EMF constant ($K_t = K_e$) | `0.017613 N·m/A` (`V·s/rad`) | `lqr_gains.h` |
| Total stall / continuous torque | `0.6303 N·m` / `0.3151 N·m` | `phase1_parameters.json` |
| No-load output speed | `280 RPM` (`29.32 rad/s`) | `phase1_parameters.json` |
| Safety tilt cutoff | `35.0°` | `lqr_gains.h`, `simulate_sbr.py` |
| Traction torque limit | `0.36 N·m` total (`0.18 N·m`/wheel) | `config.h`, `benchmark_gates.py` |

---

## ESP32-S3 Pinout

Defined in `firmware/main/config.h` and mirrored in the BSP drivers under `firmware/main/bsp/`:

| Peripheral | Signal | ESP32-S3 GPIO | Notes |
| --- | --- | --- | --- |
| **Battery Monitor** | `VBAT_SENSE` | `GPIO 1` | `ADC1_CH0`, divider ratio `5.215686` |
| **Right Motor (A)** | `PWMA` | `GPIO 4` | MCPWM @ 20 kHz |
| | `AIN1` | `GPIO 5` | Direction 1 |
| | `AIN2` | `GPIO 6` | Direction 2 |
| **Motor Driver Enable** | `STBY` | `GPIO 7` | Active HIGH (held LOW during boot/bring-up) |
| **MPU-6500 IMU** | `SDA` | `GPIO 8` | I²C0 @ 400 kHz, internal pull-up enabled |
| | `SCL` | `GPIO 9` | I²C0 @ 400 kHz, address `0x68` |
| **Left Motor (B)** | `BIN1` | `GPIO 15` | Direction 1 |
| | `BIN2` | `GPIO 16` | Direction 2 |
| | `PWMB` | `GPIO 17` | MCPWM @ 20 kHz |
| **Right Encoder** | `ENC_R_A` / `ENC_R_B` | `GPIO 18` / `GPIO 19` | PCNT 4× quadrature, `±20000` watch points |
| **Left Encoder** | `ENC_L_A` / `ENC_L_B` | `GPIO 20` / `GPIO 21` | PCNT 4× quadrature, `±20000` watch points |

---

## Dynamics & Discrete LQR Control

### State Vector & Plant Model

The linearized inverted-pendulum model tracks the four-element state vector:

$$\mathbf{x} = \begin{bmatrix} x & \dot{x} & \theta & \dot{\theta} \end{bmatrix}^T$$

where $x$ is ground-plane position (`m`), $\dot{x}$ is linear velocity (`m/s`), $\theta$ is pitch angle from vertical (`rad`), and $\dot{\theta}$ is pitch angular rate (`rad/s`).

In the v2 redesign (`sim/phase1_model_v2_redesign.py` and `matlab/milestone2_lqr_design.m`), the isolated body CoG distance from the wheel axle is computed from the full assembly measurement:

$$h_{\text{body}} = \frac{m_{\text{total}} h_{\text{total}} - m_{\text{wheels}} R_w}{m_{\text{body}}} = 0.099417\text{ m}, \qquad l = h_{\text{body}} - R_w = 0.065917\text{ m}$$

The model also includes relative reflected rotor inertia coupling ($J_r = 2 G^2 I_{\text{rotor}}$) and is discretized via zero-order hold at $T_s = 2\text{ ms}$ (500 Hz).

- **Open-loop stability audit (`sim/phase1_stability.json`, v1 baseline):** $\lambda_{\text{unstable}} = +10.19\text{ s}^{-1}$ (fall time constant $\tau \approx 98.1\text{ ms}$), controllability rank `4/4`, observability rank `4/4`.
- **Bryson's Rule weighting (`matlab/milestone2_lqr_design.m`):** $x_{\max} = 0.10\text{ m}$, $\dot{x}_{\max} = 0.50\text{ m/s}$, $\theta_{\max} = 5.0^\circ$, $\dot{\theta}_{\max} = 1.50\text{ rad/s}$, $\tau_{\max} = 0.25\text{ N·m}$.
- **On-board state estimation (`firmware/main/control/state_estimator.c`):**
  - Pitch complementary filter: $\theta_k = \gamma (\theta_{k-1} + \dot{\theta}_{\text{gyro}}\,\Delta t) + (1 - \gamma)\,\theta_{\text{acc}}$ with $\gamma = 0.996$
  - Linear velocity EMA filter: $\alpha = 0.1586$ (~15 Hz cutoff at 500 Hz)
  - Gyro bias zeroed at boot via a 500-sample stationary average.

### LQR Gain Sets Present in Repository

| Gain Set | $K_x$ | $K_{\dot{x}}$ | $K_\theta$ | $K_{\dot{\theta}}$ | Where Used |
| --- | ---: | ---: | ---: | ---: | --- |
| **Milestone 2.2 Discrete LQR (active)** | `-2.499878` | `-2.288220` | `-3.565860` | `-0.457813` | `firmware/main/lqr_gains.h`, `sim/simulate_sbr.py`, `sim/benchmark_gates.py` |
| **Phase 1 v2 Redesign (`dlqr`)** | `-2.398516` | `-1.857550` | `-4.501456` | `-0.465645` | `sim/phase1_redesign_v2.json` |
| **ROS 2 YAML (out of sync)** | `-1.664332` | `-5.623801` | `-29.747277` | `-1.577836` | `ros2_ws/src/sbr_bringup/config/lqr_params.yaml` |

---

## Simulation & Validation Results

The MuJoCo digital twin (`sim/robot_sbr.xml`) runs RK4 integration at `0.2 ms` (`5 kHz`) with the discrete controller updating every `2.0 ms` (`500 Hz`, 10 physics substeps per control step).

Validation artifacts generated by `sim/check_assembly_and_fall.py` and `sim/benchmark_gates.py` are stored under `sim/` and `data/sim_trajectories/`:

- **Gate 2.5.1 (Passive Fall Validation):** Simulated vs. theoretical fall trajectory (`data/sim_trajectories/passive_fall_validation.csv`).
- **Gate 2.5.2 (Nominal Step Disturbance Recovery):** Closed-loop recovery from a `+5.0°` initial pitch tilt over `3.0 s` (`data/sim_trajectories/gate_2_5_2_nominal_balance.png`).
- **Gate 2.5.4 (Extended 10 s Station Keeping):** Continuous balance under simulated IMU and encoder noise against the `±0.15°` pitch RMS target and `±30 mm/s` velocity RMS limit (`data/sim_trajectories/gate_2_5_4_continuous_balance.png`).
- **JGA25-370 Torque-Speed Curve:** Modeled axle torque vs. output shaft speed at `12 V` supply through the TB6612FNG driver (`data/sim_trajectories/motor_torque_speed_curve.png`).
- **MuJoCo Render:** Offscreen render of `sim/robot_sbr.xml` (`sim/robot_sbr_render.png`).

---

## Repository Structure

```text
self_balancing_robot/
├── assets/
│   └── robot_hardware.png                  # As-built prototype photo (white background)
├── data/
│   ├── sim_trajectories/
│   │   ├── gate_2_5_2_nominal_balance.png
│   │   ├── gate_2_5_4_continuous_balance.png
│   │   ├── motor_torque_speed_curve.png
│   │   └── passive_fall_validation.csv     # Gate 2.5.1 sim vs. theory fall trace
│   └── sysid_logs/                         # Motor step-response system identification logs
├── firmware/
│   ├── CMakeLists.txt
│   ├── sdkconfig.defaults                  # ESP32-S3-N8R8, 240 MHz, 8 MB Octal PSRAM, 1 kHz tick
│   └── main/
│       ├── CMakeLists.txt
│       ├── config.h                        # Pinout, loop rates, task priorities, Wi-Fi/UDP constants
│       ├── lqr_gains.h                     # Active hardware constants & LQR gains
│       ├── main.c                          # Dual-core FreeRTOS bring-up (Step 3.4)
│       ├── bsp/
│       │   ├── battery_adc.{c,h}           # ADC1_CH0 voltage monitor w/ calibration
│       │   ├── mcpwm_motor.{c,h}           # TB6612FNG 20 kHz MCPWM driver
│       │   ├── mpu6500_imu.{c,h}           # MPU-6500 400 kHz I²C driver & gyro calibration
│       │   └── pcnt_encoder.{c,h}          # Hardware 4× quadrature encoder driver
│       ├── comms/                          # Placeholder for Wi-Fi/UDP telemetry stack
│       └── control/
│           └── state_estimator.{c,h}       # Complementary filter + EMA velocity odometry
├── matlab/
│   └── milestone2_lqr_design.m             # Discrete LQR synthesis (c2d + dlqr @ Ts = 2 ms)
├── ros2_ws/
│   └── src/sbr_bringup/config/
│       └── lqr_params.yaml                 # ROS 2 parameter reference
├── sim/
│   ├── robot_sbr.xml                       # MuJoCo physics model
│   ├── robot_sbr_render.png                # Offscreen digital twin render
│   ├── actuator_dynamics.py                # DC motor electromechanical model
│   ├── sensor_pipeline.py                  # IMU/encoder noise models & attitude estimator
│   ├── simulate_sbr.py                     # Closed-loop multi-rate simulation runner
│   ├── benchmark_gates.py                  # Gates 2.5.2, 2.5.3 & 2.5.4 verification suite
│   ├── visualize_balance.py                # Interactive 3D MuJoCo viewer & keyboard teleop
│   ├── check_assembly_and_fall.py          # Mass/inertia audit & Gate 2.5.1 passive fall check
│   ├── generate_embedded_c.py              # LQR solver & C-header / YAML exporter
│   ├── phase1_*.py / phase1_*.json         # Dynamics, stability audit & v2 redesign outputs
│   ├── diagnose_physics.py
│   └── test_actuators.py
├── LICENSE
└── README.md
```

---

## Setup, Build & Run

### 1. MuJoCo Simulation & Benchmarks (Python)

Dependencies used across `sim/`: `numpy`, `scipy`, `matplotlib`, `mujoco`, and `control` (for `generate_embedded_c.py`).

```bash
# Run automated acceptance gates (2.5.2, 2.5.3, 2.5.4) and regenerate plots
python3 sim/benchmark_gates.py

# Launch interactive 3D MuJoCo viewer with keyboard teleop
# Controls: W/S drive, A/D steer, X stop, P push impulse, R reset, Q quit
python3 sim/visualize_balance.py

# Re-run Phase 1 v2 discrete LQR model redesign
python3 sim/phase1_model_v2_redesign.py
```

> **Path note:** `sim/simulate_sbr.py`, `sim/check_assembly_and_fall.py`, and `sim/generate_embedded_c.py` reference `~/self_balancing_robot/...`. Clone to `~/self_balancing_robot` or update those paths if running from another location.

### 2. MATLAB Discrete LQR Synthesis

Open MATLAB (with Control System Toolbox) and run:

```matlab
run('matlab/milestone2_lqr_design.m')
```

This builds the continuous-time model with relative rotor coupling, discretizes it at `Ts = 0.002 s` (`c2d` with ZOH), computes `dlqr` gains using Bryson's rule, and prints the discrete closed-loop pole magnitudes $|z|$.

### 3. ESP32-S3 Firmware (ESP-IDF v6.0.2)

```bash
cd firmware
idf.py set-target esp32s3
idf.py build
idf.py -p <PORT> flash monitor
```

Replace `<PORT>` with your serial device (e.g., `/dev/ttyACM0` on Linux or `COM3` on Windows). Keep the robot **still** on a flat bench for ~1–2 s after boot so the 500-sample gyro bias calibration completes cleanly.

Serial monitor output (20 Hz from Core 1):

```text
STATE: x=+0.000m v=+0.000m/s | Pitch= +0.02 deg (Rate= +0.1 dps) | Enc=[L:   +0 R:   +0] | Vbat=11.85V dt=2.001ms
```

### 4. ROS 2 Jazzy Config

`ros2_ws/src/sbr_bringup/config/lqr_params.yaml` currently holds parameter definitions only (`package.xml`, launch files, and ROS 2 nodes have not been committed yet).

---

## Development Progress

Based on the commit history on `main`:

| Phase | Milestone | Status | Summary |
| --- | --- | :---: | --- |
| **Phase 0** | LQR Pipeline Init | Done | Initial LQR codegen script & MATLAB sync (`b232942`) |
| **Phase 1** | Nonlinear Dynamics & Stability | Done | Euler–Lagrange derivation, state-space audit, controllability/observability (`b27c42b`) |
| **Phase 1 v2** | Model Redesign | Done | Isolated body CoG calibration, relative rotor coupling, Bryson `dlqr` (`266934c`) |
| **Phase 2** | MuJoCo Digital Twin | Done | `robot_sbr.xml`, motor/sensor models, acceptance gates 2.5.1–2.5.4, 3D teleop (`8d5de30`) |
| **Phase 3.1** | ESP-IDF v6.0.2 Scaffolding | Done | Dual-core RT config, PSRAM, 1 kHz tick, task watchdog (`93b9eb3`) |
| **Phase 3.2** | BSP Drivers (Actuators & Power) | Done | TB6612FNG 20 kHz MCPWM, 4× PCNT encoders, battery ADC (`407ea2a`) |
| **Phase 3.3** | IMU Driver & Calibration | Done | MPU-6500 400 kHz I²C driver & stationary gyro bias calibration (`6036a9a`) |
| **Phase 3.4** | State Estimation Bring-Up | Done | 500 Hz complementary filter & EMA velocity odometry on Core 0 (`62fa255`) |
| **Phase 3.5+** | Closed-Loop Balance & Comms | Planned | Enable LQR actuation, motor step-response SysID (`data/sysid_logs/`), Wi-Fi AP/UDP telemetry (`config.h` ports `9000`/`8888`) |
| **Phase 4** | ROS 2 Integration & RL | Planned | ROS 2 Jazzy nodes/TF2/RViz2 bring-up and RL policy exploration |

---

## Known Consistency Notes

A few minor mismatches exist across files from iterative milestones — useful to keep in mind when tuning or regenerating code:

- **LQR gains:** `firmware/main/lqr_gains.h` and `sim/benchmark_gates.py` share `K = [-2.499878, -2.288220, -3.565860, -0.457813]`, while `sim/phase1_redesign_v2.json` and `ros2_ws/src/sbr_bringup/config/lqr_params.yaml` hold different values (see table above).
- **Codegen macro names:** `sim/generate_embedded_c.py` emits macros named `LQR_K_POS`, `LQR_K_VEL`, `LQR_K_THETA`, `LQR_K_THETADOT`, whereas the current `firmware/main/lqr_gains.h` uses `LQR_GAIN_POS_X`, `LQR_GAIN_VEL_X`, `LQR_GAIN_PITCH_THETA`, `LQR_GAIN_PITCH_RATE_DOT`.
- **Encoder CPR & complementary filter weight:** `firmware/main/main.c` uses `encoder_ticks_per_rev = 1320.0f` and `comp_filter_gamma = 0.996f`; `sim/benchmark_gates.py` and `sim/simulate_sbr.py` use `cpr = 1022.4` and `alpha = 0.985`.
- **IMU DLPF:** `lqr_gains.h` defines `IMU_GYRO_DLPF_CONFIG_92HZ` (`0x02`), while `firmware/main/bsp/mpu6500_imu.c` configures `REG_CONFIG = 0x03` (41 Hz gyro DLPF).
- **Telemetry rate:** `config.h` defines `TELEM_RATE_HZ = 50`, while `firmware/main/main.c` currently prints serial telemetry at `20 Hz` (`50 ms` delay).

---

## License

This project is licensed under the [MIT License](LICENSE) — Copyright (c) 2026 Ahamed Raafiq.

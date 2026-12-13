# 4WD Electronic Differential & Reliability-Focused Slip Detection Specification
## High-Performance Real-Time Control for ESP32-S3

> Original design of the differential. The firmware has moved on (grip-limited yaw reference, gyro countersteer, rear torque vectoring, confirmation timers). Where they differ, [`src/electronic_diff.cpp`](src/electronic_diff.cpp) is right.

---

### 1. Executive Summary & Hardware Context

This specification defines the firmware requirements and exact mathematical formulations for an active **4WD Electronic Differential, True Geometric Ackermann Kinematics, and Reliability-Focused IMU Slip Detection** running on an **ESP32-S3 microcontroller** at `CONTROL_LOOP_FREQ_HZ`.

#### Hardware Architecture:
- **MCU**: ESP32-S3 dual-core Xtensa LX7 @ 240 MHz.
- **Actuators**: 4 independent brushless DC hub / drive motors controlled via closed-loop Field Oriented Control (FOC) drivers.
- **Control Interface**: Velocity setpoints in radians/second (or m/s linear) sent to each FOC motor controller. No phase ammeters/torque feedback are available, so motor speed tracking is stiff and guaranteed by local FOC PID.
- **Steering**: Front-wheel Ackermann steering driven by independent left/right servos or single servo linkage with a physical lock (`VEHICLE_MAX_STEER_RAD`).
- **IMU**: BNO08x 9-DOF IMU positioned near Center of Gravity (COG), reporting calibrated Z-axis yaw rate (rad/s) and lateral acceleration (m/s^2).
- **Host Interface (Raspberry Pi 4)**: Computes high-level path planning, obstacle avoidance, trajectory curvature, and lookahead speed profiling, streaming target forward speed `v` (m/s) and virtual center steering angle `delta` (rad) to the ESP32-S3 over UART/CAN.

---

### 2. Vehicle Geometric Parameters

The values are in `brain/vehicle_config.json`. `tools/sync_params.py` writes them to [`include/vehicle_params.h`](include/vehicle_params.h) under these names:

| Parameter | Symbol | Defined as | Description |
| :--- | :--- | :--- | :--- |
| **Wheelbase** | `L` | `VEHICLE_WHEELBASE_M` | Distance between front and rear axle centers |
| **Rear Track Width** | `W_r` | `VEHICLE_TRACK_REAR_M` | Distance between rear left and right tire centers |
| **Front Track Width** | `W_f` | `VEHICLE_TRACK_FRONT_M` | Distance between front left and right tire centers |
| **Kingpin Pivot Track** | `W_k` | `VEHICLE_TRACK_KINGPIN_M` | Distance between front steering kingpin pivot axes |
| **Wheel Rolling Radius** | `R_w` | `VEHICLE_WHEEL_RADIUS_M` | Effective rolling radius of tires |
| **Max Steering Angle** | `MAX_STEER` | `VEHICLE_MAX_STEER_RAD` | Steering lock limit |
| **Max Wheel Speed** | `v_max_wheel` | `VEHICLE_MAX_WHEEL_SPEED` | Wheel speed ceiling |
| **Slip Detection Gate** | `v_slip_gate` | `SLIP_GATE_SPEED_MPS` | Low-speed threshold to bypass IMU noise |
| **Spinout Threshold** | `thresh_spin` | `SLIP_THRESH_SPIN_RAD_S` | Gross yaw rate divergence limit for oversteer |

---

### 3. Mathematical Formulations

#### A. Input Clamping & Kinematic Yaw Rate Command
To eliminate all division-by-zero singularities (which occur on straightaways if using radius `R = L / tan(delta)`), compute the commanded kinematic yaw rate `omega_cmd` directly:

1. `delta_clamped = clamp(delta, -MAX_STEER, MAX_STEER)`
2. `omega_cmd = (v * tan(delta_clamped)) / L`

*Properties:*
- At straight running (`delta == 0`), `tan(0) = 0` => `omega_cmd = 0.0 rad/s`.
- At standstill (`v == 0`), `omega_cmd = 0.0 rad/s`.
- In reverse (`v < 0`), `omega_cmd` automatically inverts sign, naturally matching vehicle backing dynamics.

---

#### B. 100% Perfect Independent Front Ackermann Angles
For dual-servo or independent virtual steering actuators, calculate the exact geometric steering angle for inner and outer wheels based on kingpin spacing `W_k`:

If `abs(tan(delta_clamped)) > 1e-4`:
- `steer_left = atan2(L * sin(delta_clamped), L * cos(delta_clamped) - (W_k * 0.5) * sin(delta_clamped))`
- `steer_right = atan2(L * sin(delta_clamped), L * cos(delta_clamped) + (W_k * 0.5) * sin(delta_clamped))`
Else:
- `steer_left = delta_clamped`
- `steer_right = delta_clamped`

Clamp both to `[-MAX_STEER, MAX_STEER]`.

---

#### C. 4-Wheel Speed Allocation (Forward & Reverse)
Each wheel follows a unique kinematic circular arc around the Center of Instantaneous Rotation (CIR):

1. Direction sign:
   `sign_v = (v >= 0.0) ? 1.0 : -1.0`

2. Intermediate axle differentials:
   `half_Wr_omega = omega_cmd * (W_r * 0.5)`
   `half_Wf_omega = omega_cmd * (W_f * 0.5)`

3. Rear Axle Speeds (pure rolling along longitudinal heading):
   `v_RL = v - half_Wr_omega`
   `v_RR = v + half_Wr_omega`

4. Front Axle Speeds (along individual Ackermann wheel heading vectors):
   `fl_x = v - half_Wf_omega`
   `fr_x = v + half_Wf_omega`
   `front_y = L * omega_cmd`
   `v_FL = sign_v * sqrt(fl_x * fl_x + front_y * front_y)`
   `v_FR = sign_v * sqrt(fr_x * fr_x + front_y * front_y)`

---

#### D. Standstill Guard & Proportional RPM Saturation Scaling
1. **Standstill Guard:**
   If `fabs(v) < 0.001 m/s`:
   - Force `v_FL = v_FR = v_RL = v_RR = 0.0 m/s`.
   - Reset all slip detection debounce counters and filters.

2. **Proportional Saturation Scaling (ROS / ArduPilot approach):**
   In hard cornering at high speed, the outer wheels demand higher velocity than the vehicle center `v`. If any wheel exceeds physical motor limits, scale **all 4 wheels proportionally** so the vehicle turning radius is preserved without uncommanded yaw jerks:
   - `v_peak = max(fabs(v_FL), max(fabs(v_FR), max(fabs(v_RL), fabs(v_RR))))`
   - If `v_peak > v_max_wheel`:
     - `scale = v_max_wheel / v_peak`
     - `v_FL = v_FL * scale`
     - `v_FR = v_FR * scale`
     - `v_RL = v_RL * scale`
     - `v_RR = v_RR * scale`

3. **Rotational Output (rad/s):**
   - `omega_FL = (v_FL / R_w) * MOTOR_DIR`
   - `omega_FR = (v_FR / R_w) * MOTOR_DIR`
   - `omega_RL = (v_RL / R_w) * MOTOR_DIR`
   - `omega_RR = (v_RR / R_w) * MOTOR_DIR`

---

##### E. Reliability-Focused BNO08x Slip Detection Logic

Setting the reference target directly to `r_target = omega_cmd` removes the artificial baseline error across all steering angles (avoiding the small-angle tangent discrepancy that fails on small-scale vehicles).

1. **Low-Speed Gating:**
   If `fabs(v) < v_slip_gate`:
   - State is `SLIP_NORMAL`. (Sensor noise/vibration at crawl speed must never cause false tripping).

2. **Dynamic Threshold Scaling (Tire Slip Compliance):**
   The threshold is the larger of a base value (`thresh_spin`) and a fraction of the commanded yaw rate (`dyn_thresh` in the firmware).
   - Base threshold covers IMU noise at gentle turns.
   - At high speeds, tire slip angle naturally causes measured yaw rate to be lower than pure kinematic roll. Scaling prevents normal cornering lag from falsely tripping oversteer.

3. **Classification** (limits and confirmation times are in [`src/electronic_diff.cpp`](src/electronic_diff.cpp)):
   - **True Oversteer (Rotational Runaway in Turn Direction):** the measured yaw rate exceeds the commanded one by more than `dyn_thresh`, in the turn direction -> `SLIP_OVERSTEER`
   - **Counter-Steer Slide / Severe Spinout:** high yaw rate against the commanded direction -> `SLIP_OVERSTEER`
   - **Severe Understeer / Wall Plow:** wheels steered hard, but the yaw rate stays far below what grip allows -> `SLIP_UNDERSTEER`
   - **Normal Tracking:** anything else -> `SLIP_NORMAL`

---

### 4. Implementation

[`include/electronic_diff.h`](include/electronic_diff.h) and [`src/electronic_diff.cpp`](src/electronic_diff.cpp). The Webots copy is `5_webots/simulation/my_project/controllers/tof_path_planner/electronic_diff_4wd.py`.

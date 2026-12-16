#include "electronic_diff.h"

#ifndef PI_F
#define PI_F 3.14159265358979323846f
#endif

namespace {
// Yaw reference & gyro assist (400 Hz loop + 400 Hz SPI gyro; unwind tau matched to physical yaw decay)
constexpr float kGyroYawRefTauS = 0.055f;         // 55 ms chassis + servo yaw-rate buildup lag
constexpr float kGyroYawRefUnwindTauS = 0.045f;   // 45 ms yaw-rate unwind lag (prevents false oversteer kicks on turn exits)
constexpr float kTvYawRefTauS = 0.012f;           // 12 ms short-lag uncapped yaw target for Rear TV
constexpr float kYawAccelLpfTauS = 0.00531f;      // ~30 Hz 1st-order LPF on clock-beat yaw accel
constexpr float kGyroDeadbandRadS = 0.38f;        // IMU yaw-rate soft deadband for servo countersteer
constexpr float kGyroKpSteer = 0.105f;            // Proportional gyro countersteer gain at <= v_ref (rad / (rad/s))
constexpr float kGyroKdSteer = 0.004f;            // Derivative yaw damper gain at <= v_ref (rad / (rad/s^2))
constexpr float kGyroGainScaleVRefMps = 0.88f;    // 1/v gain-scheduling knee (keeps open-loop Kp*v/L ~ 0.70, ~3 dB margin)
constexpr float kGyroKdRecoveryScale = 0.15f;     // Attenuate D-term during spin recovery so it won't unwind countersteer
constexpr float kGyroMaxRateRadS = 12.0f;         // Countersteer slew cap (rad/s) kept high to avoid phase lag
constexpr float kGyroFullSpeedMps = 0.60f;        // Speed where gyro assist reaches 100% authority

// Reactive slip telemetry latch timers (used for telemetry diagnostics)
constexpr float kUndersteerConfirmTimeS = 0.065f;
constexpr float kOversteerConfirmTimeS = 0.035f;
constexpr float kSlipHoldTimeS = 0.035f;

// Steering cap & asymmetric turn-in slew
constexpr float kSteerGripMargin = 1.25f;         // Extra grip margin on speed-based steer cap
constexpr float kPeakFrontSlipRad = 0.16f;        // ~9.2 deg peak front slip angle allowance
constexpr float kSteerSlewVLowMps = 1.20f;        // Speed below which turn-in uses full servo slew rate
constexpr float kSteerSlewVHighMps = 3.80f;       // Speed where turn-in slew reaches minimum taper
constexpr float kSteerSlewMinScale = 0.70f;       // Minimum turn-in servo slew scale at high speed (unwind stays 1.0x)

// Torque-envelope TCS, SVPWM headroom & Feedforward gains (GM3506 @ 12V, 5.6 Ohm)
constexpr float kVtrqFullV = 6.93f;               // Linear SVPWM phase-peak voltage headroom (12V / sqrt(3))
constexpr float kEmergencyCornerMu = 1.30f;       // High-mu emergency sanity ceiling (above Shore A22 grip)
constexpr float kEnvAccelMaxMps2 = 11.28f;        // ~1.15 g max longitudinal accel ramp
constexpr float kEnvDecelMaxMps2 = 11.28f;        // ~1.15 g max longitudinal braking ramp
constexpr float kFfAccelMaxMps2 = 7.50f;          // ~0.76 g accel FF scale ceiling (~4.58 V launch)
constexpr float kFfDecelMaxMps2 = 7.85f;          // ~0.80 g brake FF scale ceiling
constexpr float kFfTrackTauS = 0.12f;             // Velocity error -> longitudinal accel FF horizon
constexpr float kOverspeedFloorRadS = 18.0f;      // ~0.50 m/s safety overspeed floor above v_est
constexpr float kUnderspeedFloorRadS = 16.0f;     // ~0.44 m/s ABS underspeed floor below v_est
constexpr float kSlipCeilingRatio = 0.15f;        // 15% high-speed longitudinal slip allowance

constexpr float kKa4wdFront = 0.61f;              // 4WD launch FF gain (V / (m/s^2))
constexpr float kKa4wdRear  = 0.61f;              // 4WD launch FF gain (V / (m/s^2))
constexpr float kKa3wdHealthyAxle = 0.72f;        // Boosted FF on surviving 2-wheel axle in 3WD
constexpr float kKa2wdHealthyAxle = 0.85f;        // Boosted FF on surviving 2-wheel axle in 2WD (RWD/FWD)
constexpr float kSingleFrontWheelVtrqCap = 1.50f; // Cap surviving front wheel torque in 3WD to prevent torque steer
constexpr float kSingleRearWheelVtrqCap  = 1.50f; // Cap surviving rear wheel torque in 3WD to prevent yaw pull

// Rear Torque Vectoring & Axle Envelope defaults
constexpr float kTvDeadbandRadS = 0.20f;          // +/- 0.20 rad/s deadband on yaw rate error
constexpr float kDefaultTvKpPsi = 4.0f;           // Rear TV proportional slip bias ((rad/s wheel) / (rad/s yaw))
constexpr float kDefaultTvKdPsi = 0.08f;          // Rear TV yaw acceleration damping ((rad/s wheel) / (rad/s^2))
constexpr float kDefaultTvMaxVff = 1.65f;         // Max rear TV feedforward torque voltage differential (V)
constexpr float kDefaultOversteerMuCap = 1.20f;   // Oversteer reference grip cap for Shore A22 silicone
constexpr float kTvSlipRatioMax = 0.10f;          // 10% wheel speed slip ceiling (8-12% Shore A22 peak)
constexpr float kTvSlipFloorRadS = 4.0f;          // 3-5 rad/s low-speed TV slip floor

// Front Kamm Friction Circle & Longitudinal/Lateral Weight Transfer
constexpr float kCogHeightM = 0.038f;             // Effective CoG height above ground (~38 mm)
constexpr float kAccelFwdLpfTauS = 0.050f;        // 50 ms LPF on IMU longitudinal accel for weight transfer
constexpr float kAccelClampMps2 = 15.0f;          // Reject impact spikes in weight-transfer accel estimate
constexpr float kWheelForcePerVoltN = (0.25f * VEHICLE_MASS_KG) / kKa4wdFront; // ~0.410 N/V per wheel (GM3506)
constexpr float kFrontKammMuDrive = 0.90f;        // Reserve ~10% steering margin on front throttle circle
constexpr float kFrontKammMuBrake = 0.95f;        // Use 95% of expanded front braking circle
constexpr float kFrontDriveMinFrac = 0.15f;       // Minimum 4WD front drive floor at full lateral saturation
constexpr float kFrontDriveMinFracFwd2wd = 0.45f; // Retain cornering drive authority in 2WD FWD fallback
constexpr float kFrontBrakeMinFrac = 0.25f;       // Floor on front braking authority at full lateral load
constexpr float kFrontLatLoadTransfer = 0.50f;    // Inside front wheel load taper at 1.0 lateral load
constexpr float kBrakeEngageLowMps = 0.05f;       // Speed deficit where front braking begins ramping in
constexpr float kBrakeEngageHighMps = 0.20f;      // Speed deficit for 100% front brake envelope authority

// Per-Wheel Smart ABS (Preventive Slip-Ratio Speed Floor + Reactive Torque Relief)
constexpr float kAbsEnableSpeedMps = 0.35f;       // Disable ABS below 0.35 m/s so full stops are crisp
constexpr float kAbsSlipClean = 0.11f;            // 11% optimal straight-line brake slip (clean Shore A22)
constexpr float kAbsSlipDust = 0.07f;             // 7% optimal straight-line brake slip (dusty floor)
constexpr float kAbsLatSlipTaper = 0.50f;         // Shrink target brake slip by up to 50% in hard turns
constexpr float kAbsMinDropMps = 0.06f;           // Ensure braking floor never stalls near 0.35 m/s
constexpr float kAbsReliefMargin = 0.03f;         // Reactive torque relief starts 3% past target slip
constexpr float kAbsReliefSpan = 0.12f;           // Ramp wheel braking torque -> 0 over next 12% excess slip
} // namespace

ElectronicDifferential4WD::ElectronicDifferential4WD(
    float wheelbase,
    float track_rear,
    float track_front,
    float track_kingpin,
    float wheel_radius,
    float max_steer,
    float max_servo_rate,
    float ackermann_pct,
    float motor_dir,
    float v_max,
    float slip_gate,
    float thresh_spin
) : L_(wheelbase),
    W_r_(track_rear),
    W_f_(track_front),
    W_k_(track_kingpin),
    R_w_(wheel_radius),
    max_steer_rad_(max_steer),
    max_servo_rate_(max_servo_rate),
    ackermann_percent_(ackermann_pct),
    motor_dir_(motor_dir),
    v_max_wheel_(v_max),
    v_slip_gate_(slip_gate),
    thresh_spin_(thresh_spin),
    current_steer_rad_(0.0f),
    driver_steer_rad_(0.0f),
    prev_delta_gyro_rad_(0.0f),
    rate_limited_speed_(0.0f),
    omega_ref_(0.0f),
    omega_tv_target_(0.0f),
    prev_gyro_z_(0.0f),
    gyro_z_dot_filt_(0.0f),
    accel_fwd_filt_(0.0f),
    prev_v_curr_(0.0f),
    has_prev_v_curr_(false),
    prev_gyro_seq_(0),
    prev_gyro_ts_us_(0),
    has_prev_gyro_(false),
    slip_state_(SLIP_NORMAL),
    slip_hold_timer_(0.0f),
    understeer_confirm_timer_(0.0f),
    oversteer_confirm_timer_(0.0f),
    gyro_assist_enabled_(true),
    rear_tv_enabled_(true),
    front_env_enabled_(true),
    smart_abs_enabled_(true),
    tv_kp_psi_(kDefaultTvKpPsi),
    tv_kd_psi_(kDefaultTvKdPsi),
    tv_max_vff_(kDefaultTvMaxVff),
    mu_os_cap_(kDefaultOversteerMuCap),
    servo_left_span_us_(SERVO_PULSE_NEUTRAL_US - SERVO_PULSE_MIN_US),
    servo_right_span_us_(SERVO_PULSE_MAX_US - SERVO_PULSE_NEUTRAL_US),
    steer_cap_override_rad_(0.0f),
    curve_count_{0, 0},
    curve_n_{},
    curve_s_{} {}

bool ElectronicDifferential4WD::setServoCurve(bool left_side, int count, const float* n, const float* s) {
    if (count < 0 || count > kServoCurveMaxKnots) return false;
    float prev_n = 0.0f;
    float prev_s = 0.0f;
    for (int i = 0; i < count; ++i) {
        if (!(n[i] > prev_n && n[i] < 1.0f && s[i] > prev_s && s[i] < 1.0f)) return false;
        prev_n = n[i];
        prev_s = s[i];
    }
    const int side = left_side ? 0 : 1;
    // Collapse to linear first so the 400 Hz loop never sees a half-written curve
    // with a stale count (it may see the old or the new curve for one cycle).
    curve_count_[side] = 0;
    for (int i = 0; i < count; ++i) {
        curve_n_[side][i] = n[i];
        curve_s_[side][i] = s[i];
    }
    curve_count_[side] = count;
    return true;
}

void ElectronicDifferential4WD::getServoCurve(bool left_side, int* count, float* n, float* s) const {
    const int side = left_side ? 0 : 1;
    *count = curve_count_[side];
    for (int i = 0; i < curve_count_[side]; ++i) {
        n[i] = curve_n_[side][i];
        s[i] = curve_s_[side][i];
    }
}

static IRAM_ATTR float curveInterp(const float* xs, const float* ys, int count, float x) {
    x = fmaxf(0.0f, fminf(1.0f, x));
    float x0 = 0.0f;
    float y0 = 0.0f;
    for (int i = 0; i <= count; ++i) {
        const float x1 = (i < count) ? xs[i] : 1.0f;
        const float y1 = (i < count) ? ys[i] : 1.0f;
        if (x <= x1) {
            return y0 + (x - x0) / fmaxf(1e-6f, x1 - x0) * (y1 - y0);
        }
        x0 = x1;
        y0 = y1;
    }
    return 1.0f;
}

float IRAM_ATTR ElectronicDifferential4WD::steerNormToSpanFrac(float n, bool left_side) const {
    const int side = left_side ? 0 : 1;
    return curveInterp(curve_n_[side], curve_s_[side], curve_count_[side], n);
}

float ElectronicDifferential4WD::spanFracToSteerNorm(float s, bool left_side) const {
    const int side = left_side ? 0 : 1;
    return curveInterp(curve_s_[side], curve_n_[side], curve_count_[side], s);
}

void ElectronicDifferential4WD::reset() {
    current_steer_rad_ = 0.0f;
    driver_steer_rad_ = 0.0f;
    prev_delta_gyro_rad_ = 0.0f;
    rate_limited_speed_ = 0.0f;
    omega_ref_ = 0.0f;
    omega_tv_target_ = 0.0f;
    prev_gyro_z_ = 0.0f;
    gyro_z_dot_filt_ = 0.0f;
    accel_fwd_filt_ = 0.0f;
    prev_v_curr_ = 0.0f;
    has_prev_v_curr_ = false;
    prev_gyro_seq_ = 0;
    prev_gyro_ts_us_ = 0;
    has_prev_gyro_ = false;
    slip_state_ = SLIP_NORMAL;
    slip_hold_timer_ = 0.0f;
    understeer_confirm_timer_ = 0.0f;
    oversteer_confirm_timer_ = 0.0f;
}

ElectronicDiffOutputs IRAM_ATTR ElectronicDifferential4WD::update(
    float target_v,
    float target_steer_rad,
    float gyro_z_rad_s,
    float dt,
    float mu,
    float v_curr,
    uint32_t gyro_seq,
    uint64_t gyro_ts_us,
    uint8_t wheel_health_mask,
    float accel_fwd_m_s2,
    const float* wheel_v_act_mps,
    float speed_cap_mps
) {
    ElectronicDiffOutputs out;
    out.abs_active_mask = 0;
    const float safe_dt = (dt > 1e-5f) ? dt : CONTROL_LOOP_DT_S;
    const float safe_mu = fmaxf(0.10f, mu);
    const bool imu_valid = std::isfinite(gyro_z_rad_s);
    const float safe_gyro_z = imu_valid ? gyro_z_rad_s : 0.0f;
    const float active_speed_cap = (std::isfinite(speed_cap_mps) && speed_cap_mps > 0.0f)
                                       ? fminf(v_max_wheel_, speed_cap_mps)
                                       : 0.0f;
    const float v_wheel_cap = (active_speed_cap > 0.0f) ? active_speed_cap : v_max_wheel_;

    const bool fl_ok = (wheel_health_mask & WHEEL_BIT_FL) != 0;
    const bool fr_ok = (wheel_health_mask & WHEEL_BIT_FR) != 0;
    const bool rl_ok = (wheel_health_mask & WHEEL_BIT_RL) != 0;
    const bool rr_ok = (wheel_health_mask & WHEEL_BIT_RR) != 0;
    const int front_ok_cnt = (fl_ok ? 1 : 0) + (fr_ok ? 1 : 0);
    const int rear_ok_cnt  = (rl_ok ? 1 : 0) + (rr_ok ? 1 : 0);
    out.wheel_health_mask = wheel_health_mask;

    float ka_front = kKa4wdFront;
    float ka_rear  = kKa4wdRear;
    bool effective_rear_tv = rear_tv_enabled_ && imu_valid;
    if (front_ok_cnt == 2 && rear_ok_cnt == 2) {
        // 4WD: symmetric 4WD + Rear TV + full front FF
        ka_front = kKa4wdFront;
        ka_rear  = kKa4wdRear;
    } else if (front_ok_cnt == 1 && rear_ok_cnt == 2) {
        // 3WD (1 front dead): zero front FF, boost rear FF, keep Rear TV
        ka_front = 0.0f;
        ka_rear  = kKa3wdHealthyAxle;
    } else if (front_ok_cnt == 2 && rear_ok_cnt == 1) {
        // 3WD (1 rear dead): disable Rear TV, boost front FF, zero rear FF
        ka_front = kKa3wdHealthyAxle;
        ka_rear  = 0.0f;
        effective_rear_tv = false;
    } else if (front_ok_cnt == 0 && rear_ok_cnt == 2) {
        // 2WD RWD: disable Rear TV, symmetric rear 2WD
        ka_front = 0.0f;
        ka_rear  = kKa2wdHealthyAxle;
        effective_rear_tv = false;
    } else if (front_ok_cnt == 2 && rear_ok_cnt == 0) {
        // 2WD FWD: disable Rear TV, symmetric front 2WD
        ka_front = kKa2wdHealthyAxle;
        ka_rear  = 0.0f;
        effective_rear_tv = false;
    } else {
        // Diagonal 2WD / fallback: zero FF and disable Rear TV
        ka_front = 0.0f;
        ka_rear  = 0.0f;
        effective_rear_tv = false;
    }

    // -------------------------------------------------------------------------
    // 1. Driver Steering Intent (Speed-Capped & Asymmetric Slew)
    // -------------------------------------------------------------------------
    // Steering-angle limit: calibrated max, or the raw-PWM calibration override if larger
    const float steer_lim = fmaxf(max_steer_rad_, steer_cap_override_rad_);
    float target_delta = fmaxf(-steer_lim, fminf(target_steer_rad, steer_lim));
    float max_d_steer = max_servo_rate_ * safe_dt;

    float v_for_steer = fmaxf(fabsf(v_curr), fabsf(rate_limited_speed_));
    float steer_cap_rad = steer_lim;
    if (v_for_steer > 0.50f) {
        float delta_grip = atanf((kSteerGripMargin * safe_mu * GRAVITY_G_CONST * L_) / (v_for_steer * v_for_steer));
        steer_cap_rad = fminf(steer_lim, delta_grip + kPeakFrontSlipRad);
    }
    float capped_target_delta = fmaxf(-steer_cap_rad, fminf(target_delta, steer_cap_rad));

    bool is_steer_unwinding = (fabsf(capped_target_delta) < fabsf(driver_steer_rad_)) ||
                              (capped_target_delta * driver_steer_rad_ < 0.0f);
    float slew_scale = 1.0f;
    if (!is_steer_unwinding && v_for_steer > kSteerSlewVLowMps) {
        float t = fminf(1.0f, (v_for_steer - kSteerSlewVLowMps) / (kSteerSlewVHighMps - kSteerSlewVLowMps));
        slew_scale = 1.0f - t * (1.0f - kSteerSlewMinScale);
    }
    float max_d_driver = max_servo_rate_ * slew_scale * safe_dt;

    float driver_diff = capped_target_delta - driver_steer_rad_;
    if (fabsf(driver_diff) <= max_d_driver) {
        driver_steer_rad_ = capped_target_delta;
    } else {
        driver_steer_rad_ += copysignf(max_d_driver, driver_diff);
    }
    driver_steer_rad_ = fmaxf(-steer_lim, fminf(driver_steer_rad_, steer_lim));
    out.driver_steer_rad = driver_steer_rad_;
    out.driver_steer_deg = driver_steer_rad_ * (180.0f / PI_F);

    // -------------------------------------------------------------------------
    // 2. Split Yaw References (Option C2) & Clock-Beat Guarded Yaw Accel
    // -------------------------------------------------------------------------
    // Always reference pre-countersteer driver_steer_rad_ and fused ground velocity
    float v_yaw = (fabsf(v_curr) > 0.05f) ? v_curr : rate_limited_speed_;
    float omega_kin_driver = (v_yaw * tanf(driver_steer_rad_)) / L_;

    // 2a. Short-lag (12 ms) uncapped kinematic yaw target for Rear TV turn-in
    float alpha_tv_ref = safe_dt / (kTvYawRefTauS + safe_dt);
    omega_tv_target_ += alpha_tv_ref * (omega_kin_driver - omega_tv_target_);
    out.omega_tv_target = omega_tv_target_;

    // 2b. Grip-capped (mu_os_cap_ ~ 1.20) & lagged reference for oversteer & gyro assist
    float omega_grip_max = (mu_os_cap_ * GRAVITY_G_CONST) / fmaxf(fabsf(v_yaw), 0.50f);
    float omega_ref_target = fmaxf(-omega_grip_max, fminf(omega_grip_max, omega_kin_driver));
    bool is_unwinding = (fabsf(omega_ref_target) < fabsf(omega_ref_)) || (omega_ref_target * omega_ref_ < 0.0f);
    float tau_ref = is_unwinding ? kGyroYawRefUnwindTauS : kGyroYawRefTauS;
    float alpha_ref = safe_dt / (tau_ref + safe_dt);
    omega_ref_ += alpha_ref * (omega_ref_target - omega_ref_);
    out.omega_ref = omega_ref_;

    // 2c. Clock-beat guard: differentiate gyro_z only on fresh BNO086 report with true inter-packet dt
    if (!imu_valid) {
        prev_gyro_z_ = 0.0f;
        gyro_z_dot_filt_ = 0.0f;
        has_prev_gyro_ = false;
    } else if (gyro_seq != 0U) {
        if (gyro_seq != prev_gyro_seq_) {
            if (has_prev_gyro_ && gyro_ts_us > prev_gyro_ts_us_) {
                float dt_gyro = (float)(gyro_ts_us - prev_gyro_ts_us_) * 1e-6f;
                if (dt_gyro <= 0.050f) {
                    float safe_dt_gyro = fmaxf(0.0015f, dt_gyro);
                    float d_gyro_raw = (safe_gyro_z - prev_gyro_z_) / safe_dt_gyro;
                    float alpha_d = safe_dt_gyro / (kYawAccelLpfTauS + safe_dt_gyro);
                    gyro_z_dot_filt_ += alpha_d * (d_gyro_raw - gyro_z_dot_filt_);
                }
            }
            prev_gyro_z_ = safe_gyro_z;
            prev_gyro_seq_ = gyro_seq;
            prev_gyro_ts_us_ = gyro_ts_us;
            has_prev_gyro_ = true;
        }
    } else {
        if (has_prev_gyro_) {
            float d_gyro_raw = (safe_gyro_z - prev_gyro_z_) / safe_dt;
            float alpha_d = safe_dt / (kYawAccelLpfTauS + safe_dt);
            gyro_z_dot_filt_ += alpha_d * (d_gyro_raw - gyro_z_dot_filt_);
        }
        prev_gyro_z_ = safe_gyro_z;
        has_prev_gyro_ = true;
    }
    out.yaw_accel_filt = gyro_z_dot_filt_;

    // -------------------------------------------------------------------------
    // 3. Coordinated Continuous PD Gyro-Assisted Steering (Option B1)
    // -------------------------------------------------------------------------
    // Strictly zero throughout normal turn-in / understeer [0 .. omega_ref_]
    float excess_yaw = 0.0f;
    if (imu_valid) {
        if (omega_ref_ > 1e-4f) {
            if (safe_gyro_z > omega_ref_) {
                excess_yaw = safe_gyro_z - omega_ref_;
            } else if (safe_gyro_z < 0.0f) {
                excess_yaw = safe_gyro_z;
            }
        } else if (omega_ref_ < -1e-4f) {
            if (safe_gyro_z < omega_ref_) {
                excess_yaw = safe_gyro_z - omega_ref_;
            } else if (safe_gyro_z > 0.0f) {
                excess_yaw = safe_gyro_z;
            }
        } else {
            excess_yaw = safe_gyro_z;
        }
    }

    float speed_abs = fabsf(v_yaw);
    float gyro_fade = 0.0f;
    if (speed_abs > v_slip_gate_) {
        gyro_fade = fminf(1.0f, (speed_abs - v_slip_gate_) / fmaxf(0.05f, kGyroFullSpeedMps - v_slip_gate_));
    }
    float speed_sign = (v_yaw >= 0.0f) ? 1.0f : -1.0f;

    float raw_delta_gyro = 0.0f;
    if (imu_valid && gyro_assist_enabled_ && gyro_fade > 0.0f && fabsf(excess_yaw) > kGyroDeadbandRadS) {
        float excess_db = copysignf(fabsf(excess_yaw) - kGyroDeadbandRadS, excess_yaw);
        float d_weight = fminf(1.0f, fabsf(excess_db) / 0.25f);
        float kd_scale = (excess_yaw * gyro_z_dot_filt_ >= 0.0f) ? 1.0f : kGyroKdRecoveryScale;
        float gyro_speed_scale = (speed_abs > kGyroGainScaleVRefMps) ? (kGyroGainScaleVRefMps / speed_abs) : 1.0f;
        float pd_raw = gyro_speed_scale * (
            -(kGyroKpSteer * excess_db) - (d_weight * kd_scale * kGyroKdSteer * gyro_z_dot_filt_)
        );
        if (excess_yaw > 0.0f) {
            pd_raw = fminf(0.0f, pd_raw);
        } else {
            pd_raw = fmaxf(0.0f, pd_raw);
        }
        raw_delta_gyro = gyro_fade * speed_sign * pd_raw;
    }

    float max_d_gyro = kGyroMaxRateRadS * safe_dt;
    float gyro_diff = raw_delta_gyro - prev_delta_gyro_rad_;
    if (fabsf(gyro_diff) <= max_d_gyro) {
        prev_delta_gyro_rad_ = raw_delta_gyro;
    } else {
        prev_delta_gyro_rad_ += copysignf(max_d_gyro, gyro_diff);
    }
    float delta_gyro = prev_delta_gyro_rad_;
    out.delta_gyro_rad = delta_gyro;

    // Physical servo dynamics (22.0 rad/s)
    float stabilized_target = fmaxf(-steer_lim, fminf(driver_steer_rad_ + delta_gyro, steer_lim));
    float steer_diff = stabilized_target - current_steer_rad_;
    if (fabsf(steer_diff) <= max_d_steer) {
        current_steer_rad_ = stabilized_target;
    } else {
        current_steer_rad_ += copysignf(max_d_steer, steer_diff);
    }
    current_steer_rad_ = fmaxf(-steer_lim, fminf(current_steer_rad_, steer_lim));

    out.steer_rad = current_steer_rad_;
    out.steer_deg = current_steer_rad_ * (180.0f / PI_F);

    float norm_steer = fmaxf(-1.0f, fminf(1.0f, current_steer_rad_ / fmaxf(1e-4f, max_steer_rad_)));
    // Per-side CAD linkage curve: steer fraction -> servo span fraction
    if (norm_steer >= 0.0f) {
        out.servo_pulse_us = SERVO_PULSE_NEUTRAL_US - steerNormToSpanFrac(norm_steer, true) * servo_left_span_us_;
    } else {
        out.servo_pulse_us = SERVO_PULSE_NEUTRAL_US + steerNormToSpanFrac(-norm_steer, false) * servo_right_span_us_;
    }
    out.servo_pulse_us = fmaxf(500.0f, fminf(2500.0f, out.servo_pulse_us));

    // -------------------------------------------------------------------------
    // 4. Torque-Envelope Speed Target, Overspeed Ceiling & V_trq,ff (Option A1)
    // -------------------------------------------------------------------------
    float effective_target_v = target_v;
    if (active_speed_cap > 0.0f) {
        effective_target_v = fmaxf(-active_speed_cap, fminf(active_speed_cap, effective_target_v));
    }
    // Emergency-only high-mu sanity ceiling (1.30 g); SL-MPC owns normal corner speeds
    float steer_for_cap = fmaxf(fabsf(driver_steer_rad_), fabsf(capped_target_delta));
    float tan_steer_cap = fabsf(tanf(steer_for_cap));
    if (tan_steer_cap > 0.05f) {
        float v_emerg = sqrtf((kEmergencyCornerMu * GRAVITY_G_CONST * L_) / tan_steer_cap);
        v_emerg = fmaxf(0.80f, v_emerg);
        if (effective_target_v > 0.0f) {
            effective_target_v = fminf(effective_target_v, v_emerg);
        } else if (effective_target_v < 0.0f) {
            effective_target_v = fmaxf(effective_target_v, -v_emerg);
        }
    }

    // Directional collision resync (never snap across zero away from effective_target_v)
    const float resync_hi = fmaxf(0.0f, v_curr) + 0.85f;
    const float resync_lo = fminf(0.0f, v_curr) - 0.85f;
    if (rate_limited_speed_ > resync_hi) {
        rate_limited_speed_ = fmaxf(fminf(effective_target_v, 0.0f), v_curr);
    } else if (rate_limited_speed_ < resync_lo) {
        rate_limited_speed_ = fminf(fmaxf(effective_target_v, 0.0f), v_curr);
    }

    if (effective_target_v <= v_curr) {
        if (rate_limited_speed_ > v_curr) {
            rate_limited_speed_ = fmaxf(effective_target_v, v_curr);
        }
    } else {
        if (rate_limited_speed_ < v_curr) {
            rate_limited_speed_ = fminf(effective_target_v, v_curr);
        }
    }

    float prev_v = rate_limited_speed_;
    float speed_err = effective_target_v - rate_limited_speed_;
    bool is_accel = (rate_limited_speed_ >= 0.0f && speed_err > 0.0f) || (rate_limited_speed_ <= 0.0f && speed_err < 0.0f);
    float max_dv = (is_accel ? kEnvAccelMaxMps2 : kEnvDecelMaxMps2) * safe_dt;
    if (fabsf(speed_err) <= max_dv) {
        rate_limited_speed_ = effective_target_v;
    } else {
        rate_limited_speed_ += copysignf(max_dv, speed_err);
    }

    // Reasonable overspeed / monotonic ABS underspeed envelope (~18 rad/s floor, 15% high-speed margin)
    float max_overspeed = fmaxf(kOverspeedFloorRadS * R_w_, kSlipCeilingRatio * fabsf(v_curr));
    float max_underspeed = fmaxf(kUnderspeedFloorRadS * R_w_, kSlipCeilingRatio * fabsf(v_curr));
    if (rate_limited_speed_ > 0.0f) {
        rate_limited_speed_ = fminf(rate_limited_speed_, fmaxf(0.0f, v_curr) + max_overspeed);
    } else if (rate_limited_speed_ < 0.0f) {
        rate_limited_speed_ = fmaxf(rate_limited_speed_, fminf(0.0f, v_curr) - max_overspeed);
    }

    // Measured healthy-wheel median speed so anti-lock floors can never sit above actual wheels
    bool has_wheel_meas = false;
    float v_wheel_meas = 0.0f;
    if (wheel_v_act_mps != nullptr) {
        float w_act[4];
        int w_cnt = 0;
        const bool w_ok[4] = {fl_ok, fr_ok, rl_ok, rr_ok};
        for (int i = 0; i < 4; ++i) {
            if (w_ok[i] && std::isfinite(wheel_v_act_mps[i])) {
                w_act[w_cnt++] = wheel_v_act_mps[i];
            }
        }
        if (w_cnt > 0) {
            for (int i = 1; i < w_cnt; ++i) {
                float key = w_act[i];
                int j = i - 1;
                while (j >= 0 && w_act[j] > key) {
                    w_act[j + 1] = w_act[j];
                    j--;
                }
                w_act[j + 1] = key;
            }
            has_wheel_meas = true;
            if (w_cnt == 4) {
                v_wheel_meas = 0.5f * (w_act[1] + w_act[2]);
            } else if (w_cnt == 3) {
                v_wheel_meas = w_act[1];
            } else if (w_cnt == 2) {
                v_wheel_meas = 0.5f * (w_act[0] + w_act[1]);
            } else {
                v_wheel_meas = w_act[0];
            }
        }
    }

    // Guard ABS floor/ceiling to same-sign deceleration so biased/opposite-sign v_curr never traps
    // launches at 0 or holds negative RPMs during standstill braking, and never exceeds measured wheel speed.
    if (v_curr > 0.30f && prev_v > 0.0f && effective_target_v < v_curr && effective_target_v >= 0.0f) {
        float abs_floor = fminf(prev_v, v_curr - max_underspeed);
        if (has_wheel_meas) {
            abs_floor = fminf(abs_floor, fmaxf(0.0f, v_wheel_meas));
        }
        if (abs_floor > 0.0f) {
            rate_limited_speed_ = fmaxf(rate_limited_speed_, abs_floor);
        }
    } else if (v_curr < -0.30f && prev_v < 0.0f && effective_target_v > v_curr && effective_target_v < 0.0f) {
        float abs_ceil = fmaxf(prev_v, v_curr + max_underspeed);
        if (has_wheel_meas) {
            abs_ceil = fmaxf(abs_ceil, fminf(0.0f, v_wheel_meas));
        }
        if (abs_ceil < 0.0f) {
            rate_limited_speed_ = fminf(rate_limited_speed_, abs_ceil);
        }
    }
    if (active_speed_cap > 0.0f) {
        rate_limited_speed_ = fmaxf(-active_speed_cap, fminf(active_speed_cap, rate_limited_speed_));
    }
    out.rate_limited_v = rate_limited_speed_;

    // Longitudinal acceleration feedforward (V_trq,ff = Ka * a_x_cmd)
    float v_ff_target = (rate_limited_speed_ < -0.05f && effective_target_v >= 0.0f)
                            ? rate_limited_speed_
                            : effective_target_v;
    float v_err_long = v_ff_target - v_curr;
    float a_x_cmd = 0.0f;
    if (fabsf(v_err_long) > 0.05f) {
        a_x_cmd = fmaxf(-kFfDecelMaxMps2, fminf(kFfAccelMaxMps2, v_err_long / kFfTrackTauS));
    }
    float v_ff_front_base = ka_front * a_x_cmd;
    float v_ff_rear_base  = ka_rear  * a_x_cmd;

    // 50 ms LPF on longitudinal accel for physical weight-transfer estimation
    bool has_meas_accel = imu_valid && std::isfinite(accel_fwd_m_s2);
    float alpha_ax = safe_dt / (kAccelFwdLpfTauS + safe_dt);
    if (has_meas_accel) {
        float ax_clamped = fmaxf(-kAccelClampMps2, fminf(kAccelClampMps2, accel_fwd_m_s2));
        accel_fwd_filt_ += alpha_ax * (ax_clamped - accel_fwd_filt_);
    } else if (has_prev_v_curr_) {
        float dv_est = fmaxf(-kAccelClampMps2, fminf(kAccelClampMps2, (v_curr - prev_v_curr_) / safe_dt));
        accel_fwd_filt_ += alpha_ax * (dv_est - accel_fwd_filt_);
    } else {
        accel_fwd_filt_ = 0.65f * a_x_cmd;
    }
    prev_v_curr_ = v_curr;
    has_prev_v_curr_ = true;

    // -------------------------------------------------------------------------
    // 5. Kinematic Yaw Rate & 45% Geometric Ackermann Knuckle Headings
    // -------------------------------------------------------------------------
    float sin_d = sinf(current_steer_rad_);
    float cos_d = cosf(current_steer_rad_);
    float tan_d = tanf(current_steer_rad_);
    out.omega_cmd = (rate_limited_speed_ * tan_d) / L_;

    if (fabsf(tan_d) > 1e-4f) {
        float half_Wk_sin = (W_k_ * 0.5f) * sin_d;
        float L_cos = L_ * cos_d;
        float L_sin = L_ * sin_d;
        float steer_left_true = atan2f(L_sin, L_cos - half_Wk_sin);
        float steer_right_true = atan2f(L_sin, L_cos + half_Wk_sin);
        float knuckle_cap = fmaxf(VEHICLE_MAX_SERVO_RAD, steer_lim * 1.25f);
        out.steer_left_rad = fmaxf(-knuckle_cap, fminf(knuckle_cap, current_steer_rad_ + ackermann_percent_ * (steer_left_true - current_steer_rad_)));
        out.steer_right_rad = fmaxf(-knuckle_cap, fminf(knuckle_cap, current_steer_rad_ + ackermann_percent_ * (steer_right_true - current_steer_rad_)));
    } else {
        out.steer_left_rad = current_steer_rad_;
        out.steer_right_rad = current_steer_rad_;
    }

    // -------------------------------------------------------------------------
    // 6. Standstill Guard
    // -------------------------------------------------------------------------
    if (fabsf(rate_limited_speed_) < 0.001f &&
        (fabsf(v_curr) < 0.05f || (fabsf(effective_target_v) < 0.001f && v_curr < 0.05f))) {
        omega_ref_ = 0.0f;
        omega_tv_target_ = 0.0f;
        prev_delta_gyro_rad_ = 0.0f;
        accel_fwd_filt_ = 0.0f;
        prev_v_curr_ = 0.0f;
        has_prev_v_curr_ = false;
        slip_state_ = SLIP_NORMAL;
        slip_hold_timer_ = 0.0f;
        understeer_confirm_timer_ = 0.0f;
        oversteer_confirm_timer_ = 0.0f;
        out.omega_ref = 0.0f;
        out.omega_tv_target = 0.0f;
        out.delta_omega_tv = 0.0f;
        out.delta_vtrq_tv = 0.0f;
        out.v_FL = out.v_FR = out.v_RL = out.v_RR = 0.0f;
        out.omega_FL = out.omega_FR = out.omega_RL = out.omega_RR = 0.0f;
        out.rpm_FL = out.rpm_FR = out.rpm_RL = out.rpm_RR = 0.0f;
        out.vtrq_min_FL = out.vtrq_max_FL = out.vtrq_ff_FL = 0.0f;
        out.vtrq_min_FR = out.vtrq_max_FR = out.vtrq_ff_FR = 0.0f;
        out.vtrq_min_RL = out.vtrq_max_RL = out.vtrq_ff_RL = 0.0f;
        out.vtrq_min_RR = out.vtrq_max_RR = out.vtrq_ff_RR = 0.0f;
        out.scale_factor = 1.0f;
        out.slip_state = SLIP_NORMAL;
        out.yaw_error = 0.0f;
        out.is_countersteering = false;
        return out;
    }

    // -------------------------------------------------------------------------
    // 7. Reverse Guard (Symmetric 4WD kinematic allocation, zero TV)
    // -------------------------------------------------------------------------
    if (effective_target_v < -0.05f || (rate_limited_speed_ < -0.05f && v_curr < 0.05f)) {
        out.yaw_error = imu_valid ? (safe_gyro_z - omega_ref_) : 0.0f;
        out.slip_state = SLIP_NORMAL;
        out.is_countersteering = false;
        out.delta_omega_tv = 0.0f;
        out.delta_vtrq_tv = 0.0f;

        float half_Wr_omega = out.omega_cmd * (W_r_ * 0.5f);
        float half_Wf_omega = out.omega_cmd * (W_f_ * 0.5f);
        out.v_RL = rate_limited_speed_ - half_Wr_omega;
        out.v_RR = rate_limited_speed_ + half_Wr_omega;

        float fl_x = rate_limited_speed_ - half_Wf_omega;
        float fr_x = rate_limited_speed_ + half_Wf_omega;
        float front_y = L_ * out.omega_cmd;
        out.v_FL = fl_x * cosf(out.steer_left_rad) + front_y * sinf(out.steer_left_rad);
        out.v_FR = fr_x * cosf(out.steer_right_rad) + front_y * sinf(out.steer_right_rad);

        float v_peak = 0.0f;
        if (fl_ok) v_peak = fmaxf(v_peak, fabsf(out.v_FL));
        if (fr_ok) v_peak = fmaxf(v_peak, fabsf(out.v_FR));
        if (rl_ok) v_peak = fmaxf(v_peak, fabsf(out.v_RL));
        if (rr_ok) v_peak = fmaxf(v_peak, fabsf(out.v_RR));
        out.scale_factor = 1.0f;
        if (v_peak > v_wheel_cap) {
            out.scale_factor = v_wheel_cap / v_peak;
            out.v_FL *= out.scale_factor;
            out.v_FR *= out.scale_factor;
            out.v_RL *= out.scale_factor;
            out.v_RR *= out.scale_factor;
        }

        float max_omega = v_max_wheel_ / R_w_;
        out.omega_FL = fmaxf(-max_omega, fminf(max_omega, (out.v_FL / R_w_) * motor_dir_));
        out.omega_FR = fmaxf(-max_omega, fminf(max_omega, (out.v_FR / R_w_) * motor_dir_));
        out.omega_RL = fmaxf(-max_omega, fminf(max_omega, (out.v_RL / R_w_) * motor_dir_));
        out.omega_RR = fmaxf(-max_omega, fminf(max_omega, (out.v_RR / R_w_) * motor_dir_));

        const float rad_s_to_rpm = 60.0f / (2.0f * PI_F);
        out.rpm_FL = out.omega_FL * rad_s_to_rpm;
        out.rpm_FR = out.omega_FR * rad_s_to_rpm;
        out.rpm_RL = out.omega_RL * rad_s_to_rpm;
        out.rpm_RR = out.omega_RR * rad_s_to_rpm;

        float rev_f_cap = (front_ok_cnt == 1) ? kSingleFrontWheelVtrqCap : kVtrqFullV;
        float rev_r_cap = (rear_ok_cnt == 1)  ? kSingleRearWheelVtrqCap  : kVtrqFullV;
        out.vtrq_min_FL = out.vtrq_min_FR = -rev_f_cap;
        out.vtrq_max_FL = out.vtrq_max_FR =  rev_f_cap;
        out.vtrq_ff_FL  = out.vtrq_ff_FR  = (front_ok_cnt == 1) ? 0.0f : fmaxf(-rev_f_cap, fminf(rev_f_cap, v_ff_front_base));
        out.vtrq_min_RL = out.vtrq_min_RR = -rev_r_cap;
        out.vtrq_max_RL = out.vtrq_max_RR =  rev_r_cap;
        out.vtrq_ff_RL  = out.vtrq_ff_RR  = (rear_ok_cnt == 1)  ? 0.0f : fmaxf(-rev_r_cap, fminf(rev_r_cap, v_ff_rear_base));

        if (!fl_ok) { out.v_FL = out.omega_FL = out.rpm_FL = 0.0f; out.vtrq_min_FL = out.vtrq_max_FL = out.vtrq_ff_FL = 0.0f; }
        if (!fr_ok) { out.v_FR = out.omega_FR = out.rpm_FR = 0.0f; out.vtrq_min_FR = out.vtrq_max_FR = out.vtrq_ff_FR = 0.0f; }
        if (!rl_ok) { out.v_RL = out.omega_RL = out.rpm_RL = 0.0f; out.vtrq_min_RL = out.vtrq_max_RL = out.vtrq_ff_RL = 0.0f; }
        if (!rr_ok) { out.v_RR = out.omega_RR = out.rpm_RR = 0.0f; out.vtrq_min_RR = out.vtrq_max_RR = out.vtrq_ff_RR = 0.0f; }
        return out;
    }

    // -------------------------------------------------------------------------
    // 8. Cornering State Classification (5-State Model + Hysteretic Telemetry)
    // -------------------------------------------------------------------------
    out.yaw_error = imu_valid ? (safe_gyro_z - omega_ref_) : 0.0f;
    float os_frac = 0.0f;
    float us_frac = 0.0f;
    VehicleSlipState raw_slip = SLIP_NORMAL;

    if (imu_valid && speed_abs >= v_slip_gate_) {
        os_frac = fmaxf(0.0f, fminf(1.0f, (fabsf(excess_yaw) - 0.25f) / 0.95f));

        if (os_frac <= 0.05f && fabsf(driver_steer_rad_) > 0.08f && fabsf(omega_tv_target_) > 0.60f) {
            float turn_sign = (driver_steer_rad_ >= 0.0f) ? 1.0f : -1.0f;
            float us_deficit = (omega_tv_target_ - safe_gyro_z) * turn_sign;
            us_frac = fmaxf(0.0f, fminf(1.0f, (us_deficit - 0.20f) / 1.80f));
        }

        float dyn_thresh = fmaxf(fmaxf(thresh_spin_ * 2.2f, 0.95f), 0.40f * fabsf(omega_ref_));
        if (omega_ref_ > 0.10f && (safe_gyro_z - omega_ref_) > dyn_thresh) {
            raw_slip = SLIP_OVERSTEER;
        } else if (omega_ref_ < -0.10f && (omega_ref_ - safe_gyro_z) > dyn_thresh) {
            raw_slip = SLIP_OVERSTEER;
        } else if (fabsf(safe_gyro_z) > fmaxf(1.35f, thresh_spin_ * 3.0f) && (safe_gyro_z * omega_ref_ <= 0.0f)) {
            raw_slip = SLIP_OVERSTEER;
        } else if (us_frac > 0.45f) {
            raw_slip = SLIP_UNDERSTEER;
        }
    }

    if (!imu_valid || speed_abs < v_slip_gate_) {
        slip_state_ = SLIP_NORMAL;
        slip_hold_timer_ = 0.0f;
        understeer_confirm_timer_ = 0.0f;
        oversteer_confirm_timer_ = 0.0f;
    } else if (raw_slip == SLIP_OVERSTEER) {
        oversteer_confirm_timer_ += safe_dt;
        understeer_confirm_timer_ = 0.0f;
        if (oversteer_confirm_timer_ >= kOversteerConfirmTimeS) {
            slip_state_ = SLIP_OVERSTEER;
            slip_hold_timer_ = kSlipHoldTimeS;
        }
    } else if (raw_slip == SLIP_UNDERSTEER) {
        understeer_confirm_timer_ += safe_dt;
        oversteer_confirm_timer_ = 0.0f;
        if (understeer_confirm_timer_ >= kUndersteerConfirmTimeS) {
            slip_state_ = SLIP_UNDERSTEER;
            slip_hold_timer_ = kSlipHoldTimeS;
        }
    } else {
        understeer_confirm_timer_ = 0.0f;
        oversteer_confirm_timer_ = 0.0f;
        if (slip_hold_timer_ > 0.0f) {
            slip_hold_timer_ = fmaxf(0.0f, slip_hold_timer_ - safe_dt);
        } else {
            slip_state_ = SLIP_NORMAL;
        }
    }
    out.slip_state = slip_state_;

    bool is_os = (os_frac > 0.05f);
    bool is_countersteering = is_os && ((current_steer_rad_ * safe_gyro_z) <= 0.03f * fabsf(safe_gyro_z));
    out.is_countersteering = is_countersteering;

    // -------------------------------------------------------------------------
    // 9. Front Axle Kamm Friction Circle (Weight Transfer + L/R Load Split)
    // -------------------------------------------------------------------------
    const float static_front_frac = fmaxf(0.25f, fminf(0.75f, (-VEHICLE_REAR_AXLE_OFFSET_M) / fmaxf(0.05f, L_)));
    const float a_y_meas = imu_valid ? fabsf(v_yaw * safe_gyro_z) : 0.0f;
    const float a_y_cmd  = fabsf(v_yaw * omega_tv_target_);
    const float a_y_front = imu_valid ? fmaxf(a_y_meas, 0.85f * a_y_cmd) : a_y_cmd;
    const float fy_front = static_front_frac * VEHICLE_MASS_KG * a_y_front;

    // Smooth brake engagement ramp (eliminates binary 0.10 m/s threshold chatter)
    float brake_frac = 0.0f;
    if (v_curr > 0.20f) {
        float brake_deficit = v_curr - effective_target_v;
        brake_frac = fmaxf(0.0f, fminf(1.0f, (brake_deficit - kBrakeEngageLowMps) /
                                             (kBrakeEngageHighMps - kBrakeEngageLowMps)));
    }
    const bool is_braking = (brake_frac > 0.01f);

    // Longitudinal weight transfer: measured accel + mild proactive anticipation
    const float max_mu_g = safe_mu * GRAVITY_G_CONST;
    const float a_x_xfer = fmaxf(-max_mu_g, fminf(max_mu_g, 0.75f * accel_fwd_filt_ + 0.25f * a_x_cmd));
    const float a_x_brk_est = (a_x_cmd < 0.0f) ? fminf(a_x_xfer, fmaxf(-max_mu_g, 0.65f * a_x_cmd)) : a_x_xfer;
    const float h_over_L = kCogHeightM / fmaxf(0.05f, L_);
    const float nf_min = 0.15f * VEHICLE_MASS_KG * GRAVITY_G_CONST;
    const float nf_max = 0.92f * VEHICLE_MASS_KG * GRAVITY_G_CONST;
    const float nf_drv = fmaxf(nf_min, fminf(nf_max, VEHICLE_MASS_KG * (GRAVITY_G_CONST * static_front_frac - a_x_xfer * h_over_L)));
    const float nf_brk = fmaxf(nf_min, fminf(nf_max, VEHICLE_MASS_KG * (GRAVITY_G_CONST * static_front_frac - a_x_brk_est * h_over_L)));

    const float cap_drv = kFrontKammMuDrive * safe_mu * nf_drv;
    const float cap_brk = kFrontKammMuBrake * safe_mu * nf_brk;
    const float fx_wh_drv = 0.5f * sqrtf(fmaxf(0.0f, cap_drv * cap_drv - fy_front * fy_front));
    const float fx_wh_brk = 0.5f * sqrtf(fmaxf(0.0f, cap_brk * cap_brk - fy_front * fy_front));

    const float front_drv_min_frac = (rear_ok_cnt == 0) ? kFrontDriveMinFracFwd2wd : kFrontDriveMinFrac;
    const float v_f_kamm_drv = fminf(kVtrqFullV, fmaxf(kVtrqFullV * front_drv_min_frac, fx_wh_drv / kWheelForcePerVoltN));
    const float v_f_kamm_brk = fminf(kVtrqFullV, fmaxf(kVtrqFullV * kFrontBrakeMinFrac, fx_wh_brk / kWheelForcePerVoltN));

    float v_f_max_base = front_env_enabled_ ? v_f_kamm_drv : kVtrqFullV;
    float v_f_min_base = -brake_frac * (front_env_enabled_ ? v_f_kamm_brk : kVtrqFullV);
    float v_f_ff_base  = (a_x_cmd > 0.0f && front_env_enabled_)
                             ? fminf(v_ff_front_base, v_f_max_base)
                             : v_ff_front_base;

    if (is_countersteering) {
        // Oversteer (countersteering): boost front V_trq_max + FF to drag nose straight
        v_f_max_base = kVtrqFullV * (0.65f + 0.35f * os_frac);
        v_f_min_base = 0.0f;
        v_f_ff_base  = fmaxf(v_ff_front_base, 1.5f + 2.5f * os_frac);
    } else if (is_os) {
        // Oversteer (still turned in): drop front drive, smoothly taper front brake (avoid 0 V cliff)
        const float os_brk_scale = 1.0f - 0.70f * os_frac;
        v_f_max_base = fminf(v_f_max_base, 0.20f + 0.80f * (1.0f - os_frac));
        v_f_min_base *= os_brk_scale;
        v_f_ff_base  = (a_x_cmd < 0.0f) ? fmaxf(v_f_min_base, v_ff_front_base * os_brk_scale) : 0.0f;
    } else if (us_frac > 0.0f && front_env_enabled_) {
        // Understeer: drop front drive toward freewheel; gradually taper front brake (never release into a wall)
        const float us_brk_scale = 1.0f - 0.50f * us_frac;
        v_f_max_base *= (1.0f - 0.85f * us_frac);
        v_f_min_base *= us_brk_scale;
        v_f_ff_base  = (a_x_cmd >= 0.0f)
                           ? (v_f_ff_base * (1.0f - us_frac))
                           : fmaxf(v_f_min_base, v_ff_front_base * us_brk_scale);
    }

    // Shared lateral load metrics for both front L/R split, rear L/R split, and smart ABS
    const float lat_sig = imu_valid
                              ? (v_yaw * safe_gyro_z + 0.35f * v_yaw * omega_tv_target_)
                              : (v_yaw * omega_tv_target_);
    const float lat_load = fmaxf(0.0f, fminf(1.0f, (imu_valid ? a_y_meas : a_y_cmd) / fmaxf(1.0f, safe_mu * GRAVITY_G_CONST)));

    float v_min_FL = v_f_min_base, v_max_FL = v_f_max_base;
    float v_min_FR = v_f_min_base, v_max_FR = v_f_max_base;
    if (front_env_enabled_ && front_ok_cnt == 2 && !is_countersteering) {
        const float inner_f_scale = 1.0f - kFrontLatLoadTransfer * lat_load;
        if (lat_sig >= 0.0f) {
            // Left turn: FL is unloaded inside wheel, FR is loaded outside wheel
            v_max_FL *= inner_f_scale;
            v_min_FL *= inner_f_scale;
        } else {
            // Right turn: FR is unloaded inside wheel, FL is loaded outside wheel
            v_max_FR *= inner_f_scale;
            v_min_FR *= inner_f_scale;
        }
    }

    if (front_ok_cnt == 1) {
        // 3WD / single surviving front wheel: cap torque and zero FF to prevent torque steer
        v_max_FL = fminf(v_max_FL, kSingleFrontWheelVtrqCap);
        v_min_FL = fmaxf(v_min_FL, -kSingleFrontWheelVtrqCap);
        v_max_FR = fminf(v_max_FR, kSingleFrontWheelVtrqCap);
        v_min_FR = fmaxf(v_min_FR, -kSingleFrontWheelVtrqCap);
        v_f_ff_base = 0.0f;
    }
    float v_ff_FL = fmaxf(v_min_FL, fminf(v_max_FL, v_f_ff_base));
    float v_ff_FR = fmaxf(v_min_FR, fminf(v_max_FR, v_f_ff_base));
    out.vtrq_min_FL = v_min_FL;
    out.vtrq_max_FL = v_max_FL;
    out.vtrq_ff_FL  = v_ff_FL;
    out.vtrq_min_FR = v_min_FR;
    out.vtrq_max_FR = v_max_FR;
    out.vtrq_ff_FR  = v_ff_FR;

    // -------------------------------------------------------------------------
    // 10. Rear Torque Vectoring (Bounded Slip Bias + Coordinated Yaw Damping)
    // -------------------------------------------------------------------------
    float delta_omega_tv = 0.0f;
    float delta_vtrq_tv = 0.0f;
    if (effective_rear_tv && speed_abs >= v_slip_gate_ && fabsf(rate_limited_speed_) >= 0.05f) {
        float e_psi = is_os ? (-excess_yaw) : (omega_tv_target_ - safe_gyro_z);
        float e_db = 0.0f;
        if (fabsf(e_psi) > kTvDeadbandRadS) {
            e_db = copysignf(fabsf(e_psi) - kTvDeadbandRadS, e_psi);
        }

        // Option B1 guardrail: zero Rear TV Kd while delta_gyro servo is actively countersteering
        float tv_kd_scale = fmaxf(0.0f, 1.0f - fabsf(delta_gyro) / 0.06f);
        float delta_omega_max = fmaxf(kTvSlipFloorRadS, kTvSlipRatioMax * (speed_abs / R_w_));
        float d_term_tv = (fabsf(e_psi) > 0.15f || fabsf(gyro_z_dot_filt_) > 3.0f)
                              ? (tv_kd_scale * tv_kd_psi_ * gyro_z_dot_filt_)
                              : 0.0f;

        delta_omega_tv = fmaxf(-delta_omega_max, fminf(delta_omega_max, tv_kp_psi_ * e_db - d_term_tv));
        delta_vtrq_tv = (delta_omega_tv / fmaxf(1.0f, delta_omega_max)) * tv_max_vff_;
    }
    out.delta_omega_tv = delta_omega_tv;
    out.delta_vtrq_tv = delta_vtrq_tv;

    // -------------------------------------------------------------------------
    // 11. Asymmetric Rear V_trq Bounds Across Cornering States
    // -------------------------------------------------------------------------
    float v_min_RL, v_max_RL, v_ff_RL;
    float v_min_RR, v_max_RR, v_ff_RR;

    if (is_os) {
        bool spin_left = (fabsf(safe_gyro_z) > 0.05f) ? (safe_gyro_z > 0.0f) : (excess_yaw > 0.0f);
        float outer_max = kVtrqFullV * fmaxf(0.0f, 1.0f - 1.4f * os_frac);
        float inner_max = is_countersteering
                              ? (kVtrqFullV * fmaxf(0.10f, 0.35f * (1.0f - 0.6f * os_frac)))
                              : (kVtrqFullV * 0.45f);

        if (spin_left) {
            // Left spin: RR is outer (cut V_trq -> 0); RL is inner
            v_min_RR = 0.0f;
            v_max_RR = outer_max;
            v_ff_RR  = 0.0f;

            v_min_RL = 0.0f;
            v_max_RL = inner_max;
            v_ff_RL  = is_countersteering ? 0.0f : fmaxf(0.0f, fminf(inner_max, v_ff_rear_base - delta_vtrq_tv));
        } else {
            // Right spin: RL is outer (cut V_trq -> 0); RR is inner
            v_min_RL = 0.0f;
            v_max_RL = outer_max;
            v_ff_RL  = 0.0f;

            v_min_RR = 0.0f;
            v_max_RR = inner_max;
            v_ff_RR  = is_countersteering ? 0.0f : fmaxf(0.0f, fminf(inner_max, v_ff_rear_base + delta_vtrq_tv));
        }
    } else if (front_ok_cnt == 0 && rear_ok_cnt == 2) {
        // Symmetric 2WD RWD fallback (no front axle)
        v_max_RL = v_max_RR = kVtrqFullV;
        v_min_RL = v_min_RR = is_braking ? -kVtrqFullV : -1.0f;
        v_ff_RL  = fmaxf(v_min_RL, fminf(v_max_RL, v_ff_rear_base));
        v_ff_RR  = fmaxf(v_min_RR, fminf(v_max_RR, v_ff_rear_base));
    } else {
        float outer_max = kVtrqFullV;
        float outer_min = is_braking ? (-kVtrqFullV * brake_frac) : -1.0f;
        float inner_max = kVtrqFullV * (1.0f - 0.60f * lat_load);
        float inner_min = is_braking ? (-kVtrqFullV * brake_frac * (1.0f - 0.50f * lat_load)) : 0.0f;

        if (lat_sig >= 0.0f) {
            // Left turn: RR loaded outside, RL unloaded inside
            v_min_RL = inner_min;
            v_max_RL = inner_max;
            v_min_RR = outer_min;
            v_max_RR = outer_max;
        } else {
            // Right turn: RL loaded outside, RR unloaded inside
            v_min_RL = outer_min;
            v_max_RL = outer_max;
            v_min_RR = inner_min;
            v_max_RR = inner_max;
        }
        v_ff_RL = fmaxf(v_min_RL, fminf(v_max_RL, v_ff_rear_base - delta_vtrq_tv));
        v_ff_RR = fmaxf(v_min_RR, fminf(v_max_RR, v_ff_rear_base + delta_vtrq_tv));
    }

    if (rear_ok_cnt == 1) {
        // 3WD (1 rear wheel dead): cap surviving rear wheel torque and zero FF to prevent yaw pull
        v_max_RL = fminf(v_max_RL, kSingleRearWheelVtrqCap);
        v_min_RL = fmaxf(v_min_RL, -kSingleRearWheelVtrqCap);
        v_ff_RL  = 0.0f;
        v_max_RR = fminf(v_max_RR, kSingleRearWheelVtrqCap);
        v_min_RR = fmaxf(v_min_RR, -kSingleRearWheelVtrqCap);
        v_ff_RR  = 0.0f;
    }

    out.vtrq_min_RL = v_min_RL;
    out.vtrq_max_RL = v_max_RL;
    out.vtrq_ff_RL  = v_ff_RL;
    out.vtrq_min_RR = v_min_RR;
    out.vtrq_max_RR = v_max_RR;
    out.vtrq_ff_RR  = v_ff_RR;

    // -------------------------------------------------------------------------
    // 12. 4-Wheel Speed Allocation + Bounded Rear TV Slip Bias
    // -------------------------------------------------------------------------
    float half_Wr_omega_rear = out.omega_cmd * (W_r_ * 0.5f);
    float half_Wf_omega = out.omega_cmd * (W_f_ * 0.5f);

    float v_tv_bias = delta_omega_tv * R_w_;
    out.v_RL = (rate_limited_speed_ - half_Wr_omega_rear) - v_tv_bias;
    out.v_RR = (rate_limited_speed_ + half_Wr_omega_rear) + v_tv_bias;

    // Front axle (zero L/R TV, vector projection along steered knuckle angles)
    float fl_x = rate_limited_speed_ - half_Wf_omega;
    float fr_x = rate_limited_speed_ + half_Wf_omega;
    float front_y = L_ * out.omega_cmd;
    out.v_FL = fl_x * cosf(out.steer_left_rad) + front_y * sinf(out.steer_left_rad);
    out.v_FR = fr_x * cosf(out.steer_right_rad) + front_y * sinf(out.steer_right_rad);

    // -------------------------------------------------------------------------
    // 12b. Per-Wheel Smart ABS (Layer 1: Slip-Ratio Floor, Layer 2: Torque Relief)
    // -------------------------------------------------------------------------
    if (smart_abs_enabled_ && is_braking && v_curr > kAbsEnableSpeedMps) {
        const float mu_t = fmaxf(0.0f, fminf(1.0f, (safe_mu - 0.50f) / 0.35f));
        const float s_base = kAbsSlipDust + mu_t * (kAbsSlipClean - kAbsSlipDust);
        const float s_abs = s_base * (1.0f - kAbsLatSlipTaper * lat_load);

        // Expected road speed at each contact patch using measured gyro_z (or kinematic omega_cmd if IMU stale)
        const float abs_yaw_rate = imu_valid ? safe_gyro_z : out.omega_cmd;
        const float fl_gx = v_curr - 0.5f * W_f_ * abs_yaw_rate;
        const float fr_gx = v_curr + 0.5f * W_f_ * abs_yaw_rate;
        const float front_gy = L_ * abs_yaw_rate;
        const float v_gnd[4] = {
            fmaxf(0.0f, fl_gx * cosf(out.steer_left_rad) + front_gy * sinf(out.steer_left_rad)),
            fmaxf(0.0f, fr_gx * cosf(out.steer_right_rad) + front_gy * sinf(out.steer_right_rad)),
            fmaxf(0.0f, v_curr - 0.5f * W_r_ * abs_yaw_rate),
            fmaxf(0.0f, v_curr + 0.5f * W_r_ * abs_yaw_rate)
        };
        float* v_cmd_ptrs[4]  = {&out.v_FL, &out.v_FR, &out.v_RL, &out.v_RR};
        float* vmin_ptrs[4]   = {&out.vtrq_min_FL, &out.vtrq_min_FR, &out.vtrq_min_RL, &out.vtrq_min_RR};
        float* vff_ptrs[4]    = {&out.vtrq_ff_FL, &out.vtrq_ff_FR, &out.vtrq_ff_RL, &out.vtrq_ff_RR};

        for (int i = 0; i < 4; ++i) {
            if (v_gnd[i] <= kAbsEnableSpeedMps) continue;

            // Layer 1: Preventive per-wheel slip-ratio speed floor (post-Ackermann, post-TV)
            float v_floor = fmaxf(0.0f, fminf(v_gnd[i] * (1.0f - s_abs), v_gnd[i] - kAbsMinDropMps));
            if (wheel_v_act_mps != nullptr && std::isfinite(wheel_v_act_mps[i])) {
                // Never allow an anti-lock floor above the wheel's own measured speed
                v_floor = fminf(v_floor, fmaxf(0.0f, wheel_v_act_mps[i]));
            }
            if (active_speed_cap > 0.0f) {
                v_floor = fminf(v_floor, active_speed_cap);
            }
            if (*v_cmd_ptrs[i] < v_floor) {
                *v_cmd_ptrs[i] = v_floor;
                out.abs_active_mask |= (uint8_t)(1u << i);
            }

            // Layer 2: Reactive per-wheel brake-torque relief if measured wheel dives past target slip
            if (wheel_v_act_mps != nullptr) {
                const float slip_act = (v_gnd[i] - wheel_v_act_mps[i]) / v_gnd[i];
                const float excess = slip_act - (s_abs + kAbsReliefMargin);
                if (excess > 0.0f) {
                    const float relief = fmaxf(0.0f, 1.0f - excess / kAbsReliefSpan);
                    *vmin_ptrs[i] *= relief;
                    if (*vff_ptrs[i] < 0.0f) {
                        *vff_ptrs[i] = fmaxf(*vmin_ptrs[i], (*vff_ptrs[i]) * relief);
                    }
                    out.abs_active_mask |= (uint8_t)(1u << i);
                }
            }
        }
    }

    // Proportional saturation scaling (preserve turning radius at speed limit / ramp cap)
    float v_peak = 0.0f;
    if (fl_ok) v_peak = fmaxf(v_peak, fabsf(out.v_FL));
    if (fr_ok) v_peak = fmaxf(v_peak, fabsf(out.v_FR));
    if (rl_ok) v_peak = fmaxf(v_peak, fabsf(out.v_RL));
    if (rr_ok) v_peak = fmaxf(v_peak, fabsf(out.v_RR));
    out.scale_factor = 1.0f;
    if (v_peak > v_wheel_cap) {
        out.scale_factor = v_wheel_cap / v_peak;
        out.v_FL *= out.scale_factor;
        out.v_FR *= out.scale_factor;
        out.v_RL *= out.scale_factor;
        out.v_RR *= out.scale_factor;
    }

    // Convert linear velocities to shaft angular velocities & RPM
    float max_omega = v_max_wheel_ / R_w_;
    out.omega_FL = fmaxf(-max_omega, fminf(max_omega, (out.v_FL / R_w_) * motor_dir_));
    out.omega_FR = fmaxf(-max_omega, fminf(max_omega, (out.v_FR / R_w_) * motor_dir_));
    out.omega_RL = fmaxf(-max_omega, fminf(max_omega, (out.v_RL / R_w_) * motor_dir_));
    out.omega_RR = fmaxf(-max_omega, fminf(max_omega, (out.v_RR / R_w_) * motor_dir_));

    const float rad_s_to_rpm = 60.0f / (2.0f * PI_F);
    out.rpm_FL = out.omega_FL * rad_s_to_rpm;
    out.rpm_FR = out.omega_FR * rad_s_to_rpm;
    out.rpm_RL = out.omega_RL * rad_s_to_rpm;
    out.rpm_RR = out.omega_RR * rad_s_to_rpm;

    if (!fl_ok) { out.v_FL = out.omega_FL = out.rpm_FL = 0.0f; out.vtrq_min_FL = out.vtrq_max_FL = out.vtrq_ff_FL = 0.0f; }
    if (!fr_ok) { out.v_FR = out.omega_FR = out.rpm_FR = 0.0f; out.vtrq_min_FR = out.vtrq_max_FR = out.vtrq_ff_FR = 0.0f; }
    if (!rl_ok) { out.v_RL = out.omega_RL = out.rpm_RL = 0.0f; out.vtrq_min_RL = out.vtrq_max_RL = out.vtrq_ff_RL = 0.0f; }
    if (!rr_ok) { out.v_RR = out.omega_RR = out.rpm_RR = 0.0f; out.vtrq_min_RR = out.vtrq_max_RR = out.vtrq_ff_RR = 0.0f; }

    return out;
}


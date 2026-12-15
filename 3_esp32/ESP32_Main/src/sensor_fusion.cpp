#include "sensor_fusion.h"
#include <utility>

#ifndef PI_F
#define PI_F 3.14159265358979323846f
#endif

IMUEncoderFusion::IMUEncoderFusion(
    float wheel_radius,
    float track_rear,
    float track_front,
    float wheelbase,
    float motor_dir,
    float dt
) : R_w_(wheel_radius),
    W_r_(track_rear),
    W_f_(track_front),
    L_(wheelbase),
    motor_dir_(motor_dir),
    dt_(dt),
    v_est_(0.0f),
    yaw_est_(0.0f),
    total_distance_m_(0.0f),
    slip_ratio_(0.0f) {}

void IMUEncoderFusion::reset() {
    v_est_ = 0.0f;
    yaw_est_ = 0.0f;
    total_distance_m_ = 0.0f;
    slip_ratio_ = 0.0f;
}

FusionOutputs IRAM_ATTR IMUEncoderFusion::update(
    float fl_rpm,
    float fr_rpm,
    float rl_rpm,
    float rr_rpm,
    float gyro_z_rad_s,
    float accel_fwd_m_s2,
    float steer_rad,
    float dt,
    float front_vtrq_avg,
    float rear_vtrq_avg,
    uint8_t wheel_health_mask,
    bool imu_valid
) {
    FusionOutputs out;
    float step_dt = (dt > 0.0f) ? dt : dt_;
    const bool use_imu = imu_valid && std::isfinite(gyro_z_rad_s) && std::isfinite(accel_fwd_m_s2);

    const bool fl_ok = (wheel_health_mask & WHEEL_BIT_FL) != 0;
    const bool fr_ok = (wheel_health_mask & WHEEL_BIT_FR) != 0;
    const bool rl_ok = (wheel_health_mask & WHEEL_BIT_RL) != 0;
    const bool rr_ok = (wheel_health_mask & WHEEL_BIT_RR) != 0;
    const bool has_front = fl_ok || fr_ok;
    const bool has_rear  = rl_ok || rr_ok;

    // 1. Convert shaft RPM to linear rolling speeds (m/s)
    // Motor direction convention: positive RPM moves vehicle forward with VEHICLE_MOTOR_DIR = 1.0
    const float rpm_to_mps = (2.0f * PI_F / 60.0f) * R_w_ * motor_dir_;
    float v_fl = fl_rpm * rpm_to_mps;
    float v_fr = fr_rpm * rpm_to_mps;
    float v_rl = rl_rpm * rpm_to_mps;
    float v_rr = rr_rpm * rpm_to_mps;

    // 2. Rear & Front Axle averages using only healthy wheels
    float cos_steer = cosf(steer_rad);
    float v_fl_proj = v_fl * cos_steer;
    float v_fr_proj = v_fr * cos_steer;

    float v_rear_avg = 0.0f;
    if (rl_ok && rr_ok) {
        v_rear_avg = 0.5f * (v_rl + v_rr);
    } else if (rl_ok) {
        v_rear_avg = v_rl;
    } else if (rr_ok) {
        v_rear_avg = v_rr;
    }

    float v_front_avg = 0.0f;
    if (fl_ok && fr_ok) {
        v_front_avg = 0.5f * (v_fl_proj + v_fr_proj);
    } else if (fl_ok) {
        v_front_avg = v_fl_proj;
    } else if (fr_ok) {
        v_front_avg = v_fr_proj;
    }

    if (!has_rear && has_front) v_rear_avg = v_front_avg;
    if (!has_front && has_rear) v_front_avg = v_rear_avg;
    out.v_rear_avg = v_rear_avg;
    out.v_front_avg = v_front_avg;

    // 4. Project each healthy wheel onto chassis centerline (sign: +gyro_z = left turn).
    // When IMU is stale/offline, derive kinematic yaw rate from healthy wheels + steer.
    const float v_kin_base = has_rear ? v_rear_avg : v_front_avg;
    const float eff_gyro_z = use_imu
                                 ? gyro_z_rad_s
                                 : ((v_kin_base * tanf(steer_rad)) / fmaxf(0.05f, L_));
    float w[4];
    int n = 0;
    if (rl_ok) w[n++] = v_rl + 0.5f * W_r_ * eff_gyro_z;
    if (rr_ok) w[n++] = v_rr - 0.5f * W_r_ * eff_gyro_z;
    if (fl_ok) w[n++] = v_fl_proj + 0.5f * W_f_ * eff_gyro_z;
    if (fr_ok) w[n++] = v_fr_proj - 0.5f * W_f_ * eff_gyro_z;

    // Insertion sort ascending over n <= 4 healthy wheels
    for (int i = 1; i < n; i++) {
        float key = w[i];
        int j = i - 1;
        while (j >= 0 && w[j] > key) {
            w[j + 1] = w[j];
            j--;
        }
        w[j + 1] = key;
    }

    // 5. Reference wheel selection by torque sign (4WD / 3WD / 2WD / 1WD)
    float v_trq_avg = 0.0f;
    if (has_front && has_rear) {
        v_trq_avg = 0.5f * (front_vtrq_avg + rear_vtrq_avg);
    } else if (has_front) {
        v_trq_avg = front_vtrq_avg;
    } else if (has_rear) {
        v_trq_avg = rear_vtrq_avg;
    }

    float v_wheel_ref = 0.0f;
    if (n == 4) {
        if (v_trq_avg > 0.35f) {
            // Positive drive: 2nd-lowest (rejects rear spin + 1 faulty low outlier)
            v_wheel_ref = w[1];
        } else if (v_trq_avg < -0.35f) {
            // Braking: 2nd-highest (rejects locking wheels + 1 faulty high outlier)
            v_wheel_ref = w[2];
        } else {
            // Coasting / light load: median of 4
            v_wheel_ref = 0.5f * (w[1] + w[2]);
        }
    } else if (n == 3) {
        if (v_trq_avg > 0.35f) {
            // Positive drive: lowest unless dead-zero guard trips
            v_wheel_ref = (fabsf(w[1]) > 0.30f && fabsf(w[0]) < 0.05f) ? w[1] : w[0];
        } else if (v_trq_avg < -0.35f) {
            // Braking / negative drive: highest unless single-wheel upward outlier
            v_wheel_ref = (fabsf(w[2] - w[1]) < 1.50f) ? w[2] : w[1];
        } else {
            v_wheel_ref = w[1];
        }
    } else if (n == 2) {
        if (v_trq_avg > 0.35f) {
            v_wheel_ref = (fabsf(w[1]) > 0.30f && fabsf(w[0]) < 0.05f) ? w[1] : w[0];
        } else if (v_trq_avg < -0.35f) {
            v_wheel_ref = (fabsf(w[1] - w[0]) < 1.50f) ? w[1] : w[0];
        } else {
            v_wheel_ref = 0.5f * (w[0] + w[1]);
        }
    } else if (n == 1) {
        v_wheel_ref = w[0];
    } else {
        v_wheel_ref = v_est_;
    }
    out.v_wheels = v_wheel_ref;

    // 6. Dynamic Slip Estimation (only across healthy pairs/axles)
    float diff_error = 0.0f;
    if (use_imu) {
        if (rl_ok && rr_ok) {
            float rear_diff_yaw_rate = (v_rr - v_rl) / fmaxf(0.01f, W_r_);
            diff_error = fabsf(rear_diff_yaw_rate - gyro_z_rad_s);
        } else if (fl_ok && fr_ok) {
            float front_diff_yaw_rate = (v_fr_proj - v_fl_proj) / fmaxf(0.01f, W_f_);
            diff_error = fabsf(front_diff_yaw_rate - gyro_z_rad_s);
        }
    }
    float axle_discrepancy = (has_front && has_rear) ? fabsf(v_front_avg - v_rear_avg) : 0.0f;
    float accel_mismatch = 0.0f;
    if (use_imu) {
        float wheel_accel = (v_wheel_ref - v_est_) / fmaxf(1e-4f, step_dt);
        accel_mismatch = fabsf(wheel_accel - accel_fwd_m_s2);
    }

    float slip_indicator = fminf(1.0f,
        (diff_error / 4.0f) * 0.40f +
        (axle_discrepancy / 0.50f) * 0.35f +
        (accel_mismatch / 8.0f) * 0.25f
    );
    slip_ratio_ = slip_indicator;
    out.slip_ratio = slip_indicator;
    out.slip_diff_err = diff_error;
    out.slip_axle_disc = axle_discrepancy;
    out.slip_accel_mismatch = accel_mismatch;

    // 7. Inertial Prediction & Torque/Slip-Gated Complementary Fusion
    float min_axle_vtrq = 0.0f;
    float max_axle_vtrq = 0.0f;
    if (has_front && has_rear) {
        min_axle_vtrq = fminf(fabsf(front_vtrq_avg), fabsf(rear_vtrq_avg));
        max_axle_vtrq = fmaxf(fabsf(front_vtrq_avg), fabsf(rear_vtrq_avg));
    } else if (has_front) {
        min_axle_vtrq = fabsf(front_vtrq_avg);
        max_axle_vtrq = fabsf(front_vtrq_avg);
    } else if (has_rear) {
        min_axle_vtrq = fabsf(rear_vtrq_avg);
        max_axle_vtrq = fabsf(rear_vtrq_avg);
    }
    float trq_t = fminf(1.0f, fmaxf(0.0f, (min_axle_vtrq - 0.80f) / (2.20f - 0.80f)));
    float beta_trq = 0.20f - trq_t * (0.20f - 0.035f);
    float beta_slip = 0.20f - 0.165f * slip_indicator;
    float beta = fminf(beta_trq, beta_slip);

    if (!use_imu) {
        // Wheel-only odometry fallback when IMU is stale or offline
        if (n == 0 || (fabsf(v_wheel_ref) < 0.02f && max_axle_vtrq < 0.50f)) {
            v_est_ = 0.0f;
        } else {
            v_est_ = v_wheel_ref;
        }
    } else {
        bool is_crash_impact = (fabsf(v_wheel_ref) < 0.20f && fabsf(accel_fwd_m_s2) > 20.0f);

        if (fabsf(v_wheel_ref) < 0.02f && fabsf(accel_fwd_m_s2) < 0.20f && max_axle_vtrq < 0.50f) {
            v_est_ = 0.0f;
        } else if (is_crash_impact) {
            v_est_ = 0.0f;
        } else {
            float v_pred = v_est_ + accel_fwd_m_s2 * step_dt;
            float envelope_margin = 1.50f;
            float v_pred_clamped = fminf(v_wheel_ref + envelope_margin,
                                         fmaxf(v_wheel_ref - envelope_margin, v_pred));

            v_est_ = (1.0f - beta) * v_pred_clamped + beta * v_wheel_ref;
        }
    }

    // 8. Distance and Heading Integration
    total_distance_m_ += v_est_ * step_dt;
    yaw_est_ += eff_gyro_z * step_dt;

    out.v_est = v_est_;
    out.yaw_rate = eff_gyro_z;
    out.yaw_est = yaw_est_;
    out.total_distance_m = total_distance_m_;

    return out;
}


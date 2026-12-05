/*
 * ==============================================================================
 *   FOLKRACE NATIVE C++ IMU TRACK FLOW ENGINE
 * ==============================================================================
 *   Zero-allocation, SIMD-friendly C++17 implementation of the 60 Hz hot path
 *   for brain/track_flow_mapper.py:
 *     1. tf_bayes_step       : 1D circular discrete Bayes histogram filter
 *                              (motion predict + Huber absolute heading +
 *                               multi-tap rotation-invariant shape + pitch +
 *                               circular-mean peak extraction)
 *     2. tf_query_lookahead  : Multi-horizon peak-preserving curvature cues,
 *                              approach setup, exit straightness, and braking
 *                              speed ceiling interpolation
 *     3. tf_rebuild_v_limit  : Circular backward-propagated friction-circle
 *                              speed envelope
 *
 *   Compiled directly into curvilinear_sl_mpc.{dll,so} for Windows (AVX2) and
 *   Raspberry Pi 4 (ARM64 Cortex-A72) with zero extra shared-library overhead.
 * ==============================================================================
 */

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#ifdef _WIN32
#define TF_EXPORT extern "C" __declspec(dllexport)
#else
#define TF_EXPORT extern "C" __attribute__((visibility("default")))
#endif

namespace {

constexpr double TF_PI = 3.14159265358979323846;
constexpr double TF_TWO_PI = 6.28318530717958647692;
constexpr int TF_MAX_BINS = 4096;

inline double tf_wrap_pi(double a) {
    a = std::fmod(a + TF_PI, TF_TWO_PI);
    if (a < 0.0) {
        a += TF_TWO_PI;
    }
    return a - TF_PI;
}

inline double sample_window_signed_curvature(
    const double* kappa_map,
    int M,
    double bin_ds_m,
    double start_bin,
    double d_min_m,
    double d_max_m
) {
    if (!kappa_map || M < 4) {
        return 0.0;
    }
    const int i0 = static_cast<int>(std::llround(d_min_m / bin_ds_m));
    const int i1 = std::max(i0 + 1, static_cast<int>(std::llround(d_max_m / bin_ds_m)));
    const int base = static_cast<int>(std::llround(start_bin));

    double num = 0.0;
    double den = 0.0;
    for (int off = i0; off <= i1; ++off) {
        int idx = (base + off) % M;
        if (idx < 0) {
            idx += M;
        }
        const double v = kappa_map[idx];
        const double w = std::fabs(v) + 0.25;
        num += v * w;
        den += w;
    }
    return (den > 1e-12) ? (num / den) : 0.0;
}

template <int STEP_DIR>
inline int tf_bayes_step_impl(
    int M,
    double* belief,
    const double* heading_map,
    const double* pitch_map,
    const double* map_dy_taps,
    int n_taps,
    const double* obs_dys,
    int has_shape,
    double yaw_adj,
    double pitch_now,
    double floor_w,
    int* out_peak_i,
    double* out_s_est,
    double* out_mass_near_peak,
    double* out_head_res,
    double* out_raw_conf,
    double* out_log_ev
) {
    if (M < 4 || M > TF_MAX_BINS || !belief || !heading_map) {
        return -1;
    }

    thread_local double b_pred[TF_MAX_BINS];
    thread_local double log_l[TF_MAX_BINS];

    const double one_minus_floor = 1.0 - floor_w;
    const double floor_term = floor_w / static_cast<double>(M);

    // 1. Circular shift by STEP_DIR (+1 forward, -1 reverse) and 3-tap diffusion [0.18, 0.64, 0.18]
    for (int i = 0; i < M; ++i) {
        int i1 = 0;
        int i2 = 0;
        if constexpr (STEP_DIR > 0) {
            i1 = (i >= 1) ? (i - 1) : (i - 1 + M);
            i2 = (i >= 2) ? (i - 2) : (i - 2 + M);
        } else {
            i1 = (i + 1 < M) ? (i + 1) : (i + 1 - M);
            i2 = (i + 2 < M) ? (i + 2) : (i + 2 - M);
        }
        const double p = 0.64 * belief[i1] + 0.18 * belief[i2] + 0.18 * belief[i];
        b_pred[i] = one_minus_floor * p + floor_term;
    }

    // 2. Observation log-likelihood (absolute heading + optional multi-tap shape + optional pitch)
    const double inv_abs_var = -0.5 / (0.36 * 0.36);
    const double inv_shape_var = (n_taps > 0) ? (-0.5 / (0.28 * 0.28 * static_cast<double>(n_taps))) : 0.0;
    const double inv_pitch_var = -0.5 / (0.14 * 0.14);

    double max_ll = -1e300;
    for (int i = 0; i < M; ++i) {
        double e_abs = std::fabs(tf_wrap_pi(yaw_adj - heading_map[i]));
        if (e_abs > 1.20) {
            e_abs = 1.20;
        }
        double ll = inv_abs_var * (e_abs * e_abs);

        if (has_shape && map_dy_taps && obs_dys && n_taps > 0) {
            double shape_sq = 0.0;
            for (int t = 0; t < n_taps; ++t) {
                double d = std::fabs(tf_wrap_pi(obs_dys[t] - map_dy_taps[t * M + i]));
                if (d > 1.00) {
                    d = 1.00;
                }
                shape_sq += d * d;
            }
            ll += inv_shape_var * shape_sq;
        }

        if (pitch_map) {
            double pe = std::fabs(pitch_now - pitch_map[i]);
            if (pe > 0.35) {
                pe = 0.35;
            }
            ll += inv_pitch_var * (pe * pe);
        }

        log_l[i] = ll;
        if (ll > max_ll) {
            max_ll = ll;
        }
    }

    // 3. Posterior update, marginal log-evidence, and normalization
    double s_sum = 0.0;
    for (int i = 0; i < M; ++i) {
        const double post = b_pred[i] * std::exp(log_l[i] - max_ll);
        belief[i] = post;
        s_sum += post;
    }
    const double log_ev = max_ll + std::log(std::max(s_sum, 1e-300));

    int peak_i = 0;
    if (s_sum > 1e-12) {
        const double inv_sum = 1.0 / s_sum;
        double best_b = -1.0;
        for (int i = 0; i < M; ++i) {
            const double val = belief[i] * inv_sum;
            belief[i] = val;
            if (val > best_b) {
                best_b = val;
                peak_i = i;
            }
        }
    } else {
        const double unif = 1.0 / static_cast<double>(M);
        for (int i = 0; i < M; ++i) {
            belief[i] = unif;
        }
    }

    // 4. Local circular mean within +/- 12 bins (+/- 0.60 m)
    double mass_near = 0.0;
    double weighted_off = 0.0;
    for (int off = -12; off <= 12; ++off) {
        int idx = (peak_i + off) % M;
        if (idx < 0) {
            idx += M;
        }
        const double w = belief[idx];
        mass_near += w;
        weighted_off += static_cast<double>(off) * w;
    }

    const double mean_off = (mass_near > 1e-6) ? (weighted_off / mass_near) : 0.0;
    double s_est = std::fmod(static_cast<double>(peak_i) + mean_off, static_cast<double>(M));
    if (s_est < 0.0) {
        s_est += static_cast<double>(M);
    }

    const double head_res = tf_wrap_pi(yaw_adj - heading_map[peak_i]);
    const double abs_head_res = std::fabs(head_res);
    const double head_conf = std::max(0.0, 1.0 - std::max(0.0, abs_head_res - 0.12) / 0.65);
    const double raw_conf = mass_near * head_conf;

    if (out_peak_i) *out_peak_i = peak_i;
    if (out_s_est) *out_s_est = s_est;
    if (out_mass_near_peak) *out_mass_near_peak = mass_near;
    if (out_head_res) *out_head_res = head_res;
    if (out_raw_conf) *out_raw_conf = raw_conf;
    if (out_log_ev) *out_log_ev = log_ev;
    return 0;
}

}  // namespace

TF_EXPORT int tf_bayes_step(
    int M,
    double* belief,
    const double* heading_map,
    const double* pitch_map,
    const double* map_dy_taps,
    int n_taps,
    const double* obs_dys,
    int has_shape,
    double yaw_adj,
    double pitch_now,
    double floor_w,
    int* out_peak_i,
    double* out_s_est,
    double* out_mass_near_peak,
    double* out_head_res,
    double* out_raw_conf,
    double* out_log_ev
) {
    return tf_bayes_step_impl<+1>(
        M, belief, heading_map, pitch_map, map_dy_taps, n_taps, obs_dys, has_shape,
        yaw_adj, pitch_now, floor_w, out_peak_i, out_s_est, out_mass_near_peak, out_head_res, out_raw_conf, out_log_ev
    );
}

TF_EXPORT int tf_bayes_step_rev(
    int M,
    double* belief_rev,
    const double* heading_map,
    const double* pitch_map,
    const double* map_dy_taps_rev,
    int n_taps,
    const double* obs_dys,
    int has_shape,
    double yaw_adj_rev,
    double neg_pitch_now,
    double floor_w,
    int* out_peak_i,
    double* out_s_est,
    double* out_mass_near_peak,
    double* out_head_res,
    double* out_raw_conf,
    double* out_log_ev
) {
    return tf_bayes_step_impl<-1>(
        M, belief_rev, heading_map, pitch_map, map_dy_taps_rev, n_taps, obs_dys, has_shape,
        yaw_adj_rev, neg_pitch_now, floor_w, out_peak_i, out_s_est, out_mass_near_peak, out_head_res, out_raw_conf, out_log_ev
    );
}

TF_EXPORT int tf_rebuild_v_limit(
    int M,
    const double* kappa_map,
    double* v_limit_out,
    double bin_ds_m,
    double mu_friction,
    double v_corner_scale,
    double brake_decel_scale
) {
    if (M < 10 || !kappa_map || !v_limit_out) {
        return -1;
    }

    const double mu = std::max(0.25, mu_friction);
    constexpr double g = 9.81;
    const double lat_lim = mu * g * std::max(0.35, v_corner_scale);
    const double a_brake = std::max(1.5, mu * g * std::max(0.35, brake_decel_scale));

    for (int i = 0; i < M; ++i) {
        const double ak = std::max(std::fabs(kappa_map[i]), 0.05);
        double v = std::sqrt(lat_lim / ak);
        if (v < 0.80) v = 0.80;
        if (v > 10.0) v = 10.0;
        v_limit_out[i] = v;
    }

    const double two_a_ds = 2.0 * a_brake * bin_ds_m;
    for (int pass = 0; pass < 2; ++pass) {
        for (int i = M - 1; i >= 0; --i) {
            const int inext = (i + 1 < M) ? (i + 1) : 0;
            const double v_next = v_limit_out[inext];
            const double v_lim = std::sqrt(v_next * v_next + two_a_ds);
            if (v_lim < v_limit_out[i]) {
                v_limit_out[i] = v_lim;
            }
        }
    }
    return 0;
}

TF_EXPORT int tf_query_lookahead(
    int M,
    const double* kappa_map,
    const double* v_limit_profile,
    double bin_ds_m,
    double s_bin_cur,
    double v_est,
    double flow_lead_s,
    double lookahead_m,
    double* out_fields  // length 9: k_now, k_near, k_mid, k_far, turn_sign, raw_setup, exit_str, v_lim, dist_peak
) {
    if (M < 10 || !kappa_map || !out_fields) {
        return -1;
    }

    const double lead_m = flow_lead_s * std::max(0.0, v_est - 1.0);
    double s_bin = std::fmod(s_bin_cur + (lead_m / bin_ds_m), static_cast<double>(M));
    if (s_bin < 0.0) {
        s_bin += static_cast<double>(M);
    }

    const double k_now = sample_window_signed_curvature(kappa_map, M, bin_ds_m, s_bin, 0.00, 0.35);
    const double k_near = sample_window_signed_curvature(kappa_map, M, bin_ds_m, s_bin, 0.25, 0.85);
    const double k_mid = sample_window_signed_curvature(kappa_map, M, bin_ds_m, s_bin, 0.85, 1.80);
    const double k_far = sample_window_signed_curvature(kappa_map, M, bin_ds_m, s_bin, 1.80, 2.80);

    const double k_turn_blend = 0.55 * k_near + 0.35 * k_mid + 0.10 * k_far;
    const double turn_sign = std::tanh(k_turn_blend / 0.85);

    const double not_in_turn_gate = std::max(0.0, 1.0 - std::fabs(k_near) / 0.90);
    const double k_approach = 0.72 * k_mid + 0.28 * k_far;
    double raw_setup = 0.0;
    if (std::fabs(k_approach) >= 0.20) {
        const double eff_ka = std::copysign(std::fabs(k_approach) - 0.20, k_approach);
        raw_setup = std::tanh(eff_ka / 0.80) * not_in_turn_gate;
    }

    const double k_exit_max = std::max(std::fabs(k_mid), 0.75 * std::fabs(k_far));
    const double in_corner_frac = std::min(1.0, std::max(0.0, (std::max(std::fabs(k_now), std::fabs(k_near)) - 0.25) / 0.65));
    const double straight_ahead_frac = std::min(1.0, std::max(0.0, (0.45 - k_exit_max) / 0.35));
    const double exit_str = in_corner_frac * straight_ahead_frac;

    double v_lim = 10.0;
    if (v_limit_profile) {
        const double fbin = std::floor(s_bin);
        int i0 = static_cast<int>(fbin) % M;
        if (i0 < 0) i0 += M;
        const int i1 = (i0 + 1 < M) ? (i0 + 1) : 0;
        const double frac = s_bin - fbin;
        v_lim = (1.0 - frac) * v_limit_profile[i0] + frac * v_limit_profile[i1];
    }

    const int n_look = std::max(4, static_cast<int>(std::llround(lookahead_m / bin_ds_m)));
    const int base_bin = static_cast<int>(std::llround(s_bin));
    int peak_rel = 0;
    double peak_abs_k = -1.0;
    for (int off = 1; off <= n_look; ++off) {
        int idx = (base_bin + off) % M;
        if (idx < 0) idx += M;
        const double ak = std::fabs(kappa_map[idx]);
        if (ak > peak_abs_k) {
            peak_abs_k = ak;
            peak_rel = off - 1;
        }
    }
    const double dist_peak = (peak_abs_k > 0.35) ? (static_cast<double>(peak_rel + 1) * bin_ds_m) : lookahead_m;

    out_fields[0] = k_now;
    out_fields[1] = k_near;
    out_fields[2] = k_mid;
    out_fields[3] = k_far;
    out_fields[4] = turn_sign;
    out_fields[5] = raw_setup;
    out_fields[6] = exit_str;
    out_fields[7] = v_lim;
    out_fields[8] = dist_peak;
    return 0;
}

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

#include "mpc_qp_tables.hpp"
#include "sl_mpc_vehicle_params.hpp"
#include "osqp.h"
#include "workspace.h"
#include "types.h" // solver internals, for load_shared_solver()
#include "algebra_impl.h"

#if defined(_WIN32) || defined(__CYGWIN__)
#define SL_MPC_API __declspec(dllexport)
#else
#define SL_MPC_API __attribute__((visibility("default")))
#endif

// ==============================================================================
// VEHICLE & SOLVER CONSTANTS (Synced from vehicle_config.json via sl_mpc_vehicle_params.hpp)
// ==============================================================================
// kFfTrackTauS in 3_esp32/ESP32_Main/src/electronic_diff.cpp
static constexpr double ESP32_SPEED_FF_TAU_S = 0.12;
// kFfDecelMaxMps2 in the same file: the car cannot brake harder than this, whatever the grip
static constexpr double ESP32_MAX_BRAKE_MPS2 = 7.85;
// Braking the speed profile may rely on (margin for motor and wheel lag)
static constexpr double PLANNED_MAX_BRAKE_MPS2 = 0.90 * ESP32_MAX_BRAKE_MPS2;
static constexpr double PI_CONST = 3.14159265358979323846;
static constexpr double WHEELBASE_CONST = SL_MPC_WHEELBASE_M;
static constexpr double VEHICLE_MASS_CONST = SL_MPC_VEHICLE_MASS_KG;
static constexpr double IZ_CONST = SL_MPC_IZ_KG_M2;
static constexpr double LF_CONST = SL_MPC_LF_M;
static constexpr double LR_CONST = SL_MPC_LR_M;
static constexpr double C_AF_CONST = 34.0;
static constexpr double C_AR_CONST = 38.0;
static constexpr double TIRE_MU_CONST = SL_MPC_TIRE_MU;
static constexpr double GRAVITY_G_CONST = SL_MPC_GRAVITY_G;
static constexpr double MAX_STEERING_RAD_CONST =
    SL_MPC_MAX_STEERING_RAD; // Virtual center limit (max_steering_rad in vehicle_config.json)
static constexpr double MAX_SERVO_RATE_RAD_S_CONST =
    SL_MPC_MAX_SERVO_RATE_RAD_S; // Full PTK 9497 servo slew rate (matches SERVO_MAX_SPEED_RAD_S)
static constexpr double MPC_WEIGHT_SLACK_EPS_CONST = 500.0;
static constexpr double MPC_FRICTION_OCTAGON_C1_CONST = 1.2;
static constexpr double MPC_TARGET_SPEED_MPS_CONST = 4.50;
static constexpr double V_MIN_CRUISE_CONST = 0.60;
// Shield side choice in a corner (gap this far to the side; smaller offsets are gaps beside
// an obstacle): the gap side wins when it has this much free path and at least this fraction
// of the free path on the other side.
static constexpr double SHIELD_GAP_MIN_OFFSET_M = 0.80;
static constexpr double SHIELD_GAP_MIN_ROOM_M = 0.28;
static constexpr double SHIELD_GAP_MIN_ROOM_FRAC = 0.80;
static constexpr double V_MAX_CRUISE_CONST = 5.50;
static constexpr double DT_PLANNER_CONST = SL_MPC_DT_PLANNER_S;

// Maximum trajectory points capacity
static constexpr int MAX_TRAJ_POINTS = 64;

// Costmap Probing Function Pointer Signature
typedef int (*CostmapProbeFn)(void *handle, const float *xs, const float *ys,
                              int count);

struct HermiteState {
  double gx;
  double gy;
  double nx;
  double ny;
};

// Every planner in the process solves on the one code-generated OSQP workspace, so
// nothing from the previous solve may be left in it: a planner's result must depend
// only on its own problem and warm start. The scaling is set back to identity and
// computed again from this problem. Vectors go in first, because the scaling uses q.
static void load_shared_solver(const double *P, const double *q, const double *A,
                               const double *l, const double *u) {
  OSQPScaling *scaling = solver.work->scaling;
  scaling->c = 1.0;
  scaling->cinv = 1.0;
  std::fill_n(scaling->D->values, MPC_N_VARS, 1.0);
  std::fill_n(scaling->Dinv->values, MPC_N_VARS, 1.0);
  std::fill_n(scaling->E->values, MPC_N_CONSTR, 1.0);
  std::fill_n(scaling->Einv->values, MPC_N_CONSTR, 1.0);
  osqp_update_data_vec(&solver, q, l, u);
  osqp_update_data_mat(&solver, P, OSQP_NULL, MPC_NNZ_P, A, OSQP_NULL, MPC_NNZ_A);
}

// ==============================================================================
// OPTION 2: CURVILINEAR SL-MPC PLANNER CORE
// ==============================================================================
class CurvilinearSLMPCNative {
public:
  void *costmap_handle;
  CostmapProbeFn costmap_probe_func;

  int N;
  double dt;
  double q_progress;
  double q_cte;
  double q_heading;
  double r_steer;
  double r_accel;
  double r_steer_rate;
  double mu_friction;
  double base_mu_friction;
  double v_corner_factor;
  double v_cruise_max;
  double v_cruise_min;
  double base_v_cruise_min;
  double dt_actuator;
  double center_bias;

  // Tunable track/corridor/racing-line parameters (defaults = exact baseline)
  double track_width_cap_m;
  double corner_outer_bias;
  double inner_corner_margin_m;
  double blind_turn_kappa;
  double brake_decel_scale;
  double narrow_corridor_v_gain;
  bool use_corridor_flow;
  double pitch_rad;
  bool has_opposite_gap;
  bool fix_yaw_sign;
  double v_nom_min;

  // IMU Track-Flow Predictive Lookahead State & Tuning Parameters (0.0 = exact baseline)
  double flow_confidence;
  double flow_kappa_near;
  double flow_kappa_mid;
  double flow_approach_setup;
  double flow_exit_straightness;
  double flow_v_limit_mps;

  double flow_outer_setup_bias;
  double flow_apex_bias;
  double flow_speed_blend;
  double flow_exit_boost;
  double flow_tangent_gain;
  double flow_known_grip_boost;

  // Tunable Emergency Shield V2 Parameters (mode: 0=OFF, 1=LEGACY, 2=V2)
  int shield_mode;
  double shield_check_horizon_s;
  double shield_speed_horizon_gain;
  double shield_evade_horizon_s;
  double shield_skip_s_m;
  double shield_mid_steer_frac;
  double shield_brake_scale;
  double shield_min_escape_frac;
  double shield_bumper_offset_m;
  double shield_max_check_dist_m;
  double shield_rev_dist_m;
  int shield_severity; // 0=clear, 1=gentle/mid, 2=urgent/k1, 3=reverse

  int nx;
  int nu;
  int max_iterations;

  // Preallocated buffers for OSQP data update
  double q_vec[MPC_N_VARS];
  double l_arr[MPC_N_CONSTR];
  double u_arr[MPC_N_CONSTR];
  double P_data[MPC_NNZ_P];
  double A_data[MPC_NNZ_A];

  // Trajectory output buffers
  int best_line_count;
  double best_line_x[MAX_TRAJ_POINTS];
  double best_line_y[MAX_TRAJ_POINTS];
  double best_line_psi[MAX_TRAJ_POINTS];

  int guide_line_count;
  double guide_line_x[MAX_TRAJ_POINTS];
  double guide_line_y[MAX_TRAJ_POINTS];

  int corridor_count;
  double corridor_left_x[MAX_TRAJ_POINTS];
  double corridor_left_y[MAX_TRAJ_POINTS];
  double corridor_right_x[MAX_TRAJ_POINTS];
  double corridor_right_y[MAX_TRAJ_POINTS];

  // Emergency Shield trajectory recording (2 branches from Step 2, 2 branches
  // from Step 3)
  bool shield_active;
  int shield_chosen_id; // -1 = None, 0 = k2_left, 1 = k2_right, 2 = k1_left, 3
                        // = k1_right

  int shield_k1_l_cnt;
  double shield_k1_l_x[MAX_TRAJ_POINTS];
  double shield_k1_l_y[MAX_TRAJ_POINTS];
  bool shield_k1_l_safe;

  int shield_k1_r_cnt;
  double shield_k1_r_x[MAX_TRAJ_POINTS];
  double shield_k1_r_y[MAX_TRAJ_POINTS];
  bool shield_k1_r_safe;

  int shield_k2_l_cnt;
  double shield_k2_l_x[MAX_TRAJ_POINTS];
  double shield_k2_l_y[MAX_TRAJ_POINTS];
  bool shield_k2_l_safe;

  int shield_k2_r_cnt;
  double shield_k2_r_x[MAX_TRAJ_POINTS];
  double shield_k2_r_y[MAX_TRAJ_POINTS];
  bool shield_k2_r_safe;

  // Straight-ahead max-decel probe (reference line for cascade gating)
  int shield_straight_cnt;
  double shield_straight_x[MAX_TRAJ_POINTS];
  double shield_straight_y[MAX_TRAJ_POINTS];
  bool shield_straight_safe;

  // Pure zero-steering straight rollout probe
  int shield_straight_zero_cnt;
  double shield_straight_zero_x[MAX_TRAJ_POINTS];
  double shield_straight_zero_y[MAX_TRAJ_POINTS];
  bool shield_straight_zero_safe;

  // Independent primal & dual warm-start cache per solver instance (prevents
  // cross-contamination in dual-solve)
  bool has_solution;
  double saved_x[MPC_N_VARS];
  double saved_y[MPC_N_CONSTR];

  bool has_cached_dyn;
  double cached_v_bar;
  double cached_dt_val;
  double cached_Ad[7][7];
  double cached_Bd[7][2];

  CurvilinearSLMPCNative(void *cm_handle, CostmapProbeFn probe_fn,
                         int horizon_N = 30, double dt_val = 0.020,
                         double q_prog = 8.0, double q_lat = 18.0,
                         double q_head = 8.0, double r_st = 5.0,
                         double r_acc = 2.0, double r_str_rate = 10.0,
                         double mu = TIRE_MU_CONST, double v_corner = 0.82,
                         double v_max = V_MAX_CRUISE_CONST,
                         double v_min = V_MIN_CRUISE_CONST)
      : costmap_handle(cm_handle), costmap_probe_func(probe_fn), N(horizon_N),
        dt(dt_val), q_progress(q_prog), q_cte(q_lat), q_heading(q_head),
        r_steer(r_st), r_accel(r_acc), r_steer_rate(r_str_rate),
        mu_friction(mu), base_mu_friction(std::max(0.20, mu)),
        v_corner_factor(v_corner), v_cruise_max(v_max),
        v_cruise_min(v_min), base_v_cruise_min(v_min),
        dt_actuator(DT_PLANNER_CONST), center_bias(0.0),
        track_width_cap_m(0.0), corner_outer_bias(0.0),
        inner_corner_margin_m(0.0), blind_turn_kappa(0.0),
        brake_decel_scale(1.0), narrow_corridor_v_gain(0.0),
        use_corridor_flow(false), pitch_rad(0.0), has_opposite_gap(false),
        fix_yaw_sign(true), v_nom_min(1.20),
        flow_confidence(0.0), flow_kappa_near(0.0), flow_kappa_mid(0.0),
        flow_approach_setup(0.0), flow_exit_straightness(0.0),
        flow_v_limit_mps(10.0), flow_outer_setup_bias(0.0),
        flow_apex_bias(0.0), flow_speed_blend(0.0), flow_exit_boost(0.0),
        flow_tangent_gain(0.0), flow_known_grip_boost(0.0),
        shield_mode(2), shield_check_horizon_s(0.14),
        shield_speed_horizon_gain(0.018), shield_evade_horizon_s(0.15),
        shield_skip_s_m(0.070), shield_mid_steer_frac(0.55),
        shield_brake_scale(0.82), shield_min_escape_frac(0.58),
        shield_bumper_offset_m(0.052), shield_max_check_dist_m(0.41),
        shield_rev_dist_m(0.22), shield_severity(0),
        nx(7),
        nu(2), max_iterations(35), best_line_count(0), guide_line_count(0),
        corridor_count(0), shield_active(false), shield_chosen_id(-1),
        shield_k1_l_cnt(0), shield_k1_l_safe(false), shield_k1_r_cnt(0),
        shield_k1_r_safe(false), shield_k2_l_cnt(0), shield_k2_l_safe(false),
        shield_k2_r_cnt(0), shield_k2_r_safe(false), shield_straight_cnt(0),
        shield_straight_safe(false), shield_straight_zero_cnt(0),
        shield_straight_zero_safe(false), has_solution(false),
        has_cached_dyn(false), cached_v_bar(0.0), cached_dt_val(0.0) {
    // Copy constant structure of A_data
    std::memset(A_data, 0, sizeof(A_data));
    for (int k = 0; k < NUM_CONST_ENTRIES; ++k) {
      A_data[A_CONST_ENTRIES[k].p] = A_CONST_ENTRIES[k].val;
    }
    // Base P_data
    for (int k = 0; k < MPC_NNZ_P; ++k) {
      P_data[k] = P_base_data[k];
    }

    // P is diagonal. Layout (N = 30): per stage k = 0..N the state weights
    // [d, e_psi, vx, delta] at 4k..4k+3 (vx is overwritten every plan()),
    // then per stage k = 0..N-1 the input weights [Fx, v_delta] at
    // 4(N+1) + 2k..2k+1, then slacks. P_base_data was baked for the reference
    // weights below, so scale relative to them: reference weights reproduce
    // the original behaviour exactly.
    static_assert(MPC_NNZ_P >= 4 * 31 + 2 * 30, "unexpected P layout");
    constexpr double REF_Q_CTE = 18.0;
    constexpr double REF_Q_HEADING = 8.0;
    constexpr double REF_R_STEER = 5.0;
    constexpr double REF_R_STEER_RATE = 10.0;
    const double s_cte = std::max(q_cte, 0.0) / REF_Q_CTE;
    const double s_head = std::max(q_heading, 0.0) / REF_Q_HEADING;
    const double s_steer = std::max(r_steer, 0.0) / REF_R_STEER;
    const double s_rate = std::max(r_steer_rate, 0.0) / REF_R_STEER_RATE;
    for (int k = 0; k <= 30; ++k) {
      P_data[4 * k + 0] *= s_cte;
      P_data[4 * k + 1] *= s_head;
      P_data[4 * k + 3] *= s_steer;
    }
    for (int k = 0; k < 30; ++k) {
      P_data[4 * 31 + 2 * k + 1] *= s_rate;
    }

    // Balanced high-precision tolerances: matched to actuator resolution
    // (polishing strictly disabled per user request)
    if (solver.settings) {
      solver.settings->eps_abs = 0.003;
      solver.settings->eps_rel = 0.003;
      solver.settings->max_iter = 35;
      solver.settings->check_termination = 5;
      solver.settings->polishing = 0;
      solver.settings->adaptive_rho = 0; // rho would carry over to the next solve
    }
  }

  // --------------------------------------------------------------------------
  // Probes Costmap laterally along normal vectors [d_min, d_max]
  // --------------------------------------------------------------------------
  void find_corridor_bounds(double gx, double gy, double nx_left,
                            double ny_left, double pref_side, double &out_d_min,
                            double &out_d_max, bool *out_hit_right = nullptr,
                            bool *out_hit_left = nullptr,
                            bool *out_any_free = nullptr) {
    // High-density lateral probing: d_vals from -0.65 to 0.655 step 0.015 (88
    // samples, 15 mm resolution)
    constexpr int N_PROBE = 88;
    float pxs[N_PROBE];
    float pys[N_PROBE];
    float d_vals[N_PROBE];

    for (int i = 0; i < N_PROBE; ++i) {
      float d = -0.65f + i * 0.015f;
      d_vals[i] = d;
      pxs[i] = static_cast<float>(gx + d * nx_left);
      pys[i] = static_cast<float>(gy + d * ny_left);
    }

    bool free_mask[N_PROBE];
    bool any_free = false;

    if (costmap_probe_func && costmap_handle) {
      for (int i = 0; i < N_PROBE; ++i) {
        free_mask[i] =
            (costmap_probe_func(costmap_handle, &pxs[i], &pys[i], 1) == 1);
        if (free_mask[i])
          any_free = true;
      }
    } else {
      // Default free when no costmap is attached
      for (int i = 0; i < N_PROBE; ++i)
        free_mask[i] = true;
      any_free = true;
    }

    if (out_any_free)
      *out_any_free = any_free;

    if (!any_free) {
      out_d_min = -0.05;
      out_d_max = 0.05;
      if (out_hit_right)
        *out_hit_right = true;
      if (out_hit_left)
        *out_hit_left = true;
      return;
    }

    // Identify contiguous free segments
    struct Segment {
      int s;
      int e;
    };
    Segment segments[N_PROBE];
    int n_segs = 0;

    bool in_seg = false;
    int start_idx = 0;
    for (int i = 0; i < N_PROBE; ++i) {
      if (free_mask[i] && !in_seg) {
        in_seg = true;
        start_idx = i;
      } else if (!free_mask[i] && in_seg) {
        in_seg = false;
        segments[n_segs++] = {start_idx, i - 1};
      }
    }
    if (in_seg) {
      segments[n_segs++] = {start_idx, N_PROBE - 1};
    }

    if (n_segs == 0) {
      out_d_min = -0.05;
      out_d_max = 0.05;
      if (out_hit_right)
        *out_hit_right = true;
      if (out_hit_left)
        *out_hit_left = true;
      if (out_any_free)
        *out_any_free = false;
      return;
    }

    struct ValidSeg {
      double d_min;
      double d_max;
      int s_idx;
      int e_idx;
    };
    ValidSeg valid_segs[N_PROBE];
    int n_valid = 0;

    for (int i = 0; i < n_segs; ++i) {
      double w = d_vals[segments[i].e] - d_vals[segments[i].s];
      if (w >= 0.12) {
        valid_segs[n_valid++] = {d_vals[segments[i].s], d_vals[segments[i].e],
                                 segments[i].s, segments[i].e};
      }
    }

    if (n_valid == 0) {
      // Pick widest
      int best_idx = 0;
      int max_span = segments[0].e - segments[0].s;
      for (int i = 1; i < n_segs; ++i) {
        int span = segments[i].e - segments[i].s;
        if (span > max_span) {
          max_span = span;
          best_idx = i;
        }
      }
      out_d_min = d_vals[segments[best_idx].s];
      out_d_max = d_vals[segments[best_idx].e];
      if (out_hit_right)
        *out_hit_right = (segments[best_idx].s > 0);
      if (out_hit_left)
        *out_hit_left = (segments[best_idx].e < N_PROBE - 1);
      return;
    }

    // Check if d=0 is contained in any valid segment
    for (int i = 0; i < n_valid; ++i) {
      if (valid_segs[i].d_min <= 0.0 && 0.0 <= valid_segs[i].d_max) {
        out_d_min = valid_segs[i].d_min;
        out_d_max = valid_segs[i].d_max;
        if (out_hit_right)
          *out_hit_right = (valid_segs[i].s_idx > 0);
        if (out_hit_left)
          *out_hit_left = (valid_segs[i].e_idx < N_PROBE - 1);
        return;
      }
    }

    // Choose segment closest to preferred bypass side
    double target_center = pref_side * 0.30;
    int best_idx = 0;
    double min_dist = std::abs(
        0.5 * (valid_segs[0].d_min + valid_segs[0].d_max) - target_center);
    for (int i = 1; i < n_valid; ++i) {
      double d = std::abs(0.5 * (valid_segs[i].d_min + valid_segs[i].d_max) -
                          target_center);
      if (d < min_dist) {
        min_dist = d;
        best_idx = i;
      }
    }
    out_d_min = valid_segs[best_idx].d_min;
    out_d_max = valid_segs[best_idx].d_max;
    if (out_hit_right)
      *out_hit_right = (valid_segs[best_idx].s_idx > 0);
    if (out_hit_left)
      *out_hit_left = (valid_segs[best_idx].e_idx < N_PROBE - 1);
  }

  // --------------------------------------------------------------------------
  // Solves 7x7 Linear System (I - 0.5*dt*Ac) * [Ad, Bd] = [I + 0.5*dt*Ac,
  // dt*Bc]
  // --------------------------------------------------------------------------
  void discretize_dynamics(double v_bar, double dt_val, double Ad[7][7],
                           double Bd[7][2]) {
    if (has_cached_dyn && v_bar == cached_v_bar && dt_val == cached_dt_val) {
      std::memcpy(Ad, cached_Ad, sizeof(cached_Ad));
      std::memcpy(Bd, cached_Bd, sizeof(cached_Bd));
      return;
    }
    double Ac[7][7] = {0};
    Ac[0][3] = 1.0;
    Ac[1][2] = v_bar;
    Ac[1][4] = 1.0;
    Ac[2][5] = 1.0;

    double denom_v = std::max(v_bar, 0.20);
    Ac[4][4] = -(C_AF_CONST + C_AR_CONST) / (VEHICLE_MASS_CONST * denom_v);
    Ac[4][5] = -(LF_CONST * C_AF_CONST - LR_CONST * C_AR_CONST) /
                   (VEHICLE_MASS_CONST * denom_v) -
               v_bar;
    Ac[4][6] = C_AF_CONST / VEHICLE_MASS_CONST;

    Ac[5][4] =
        -(LF_CONST * C_AF_CONST - LR_CONST * C_AR_CONST) / (IZ_CONST * denom_v);
    Ac[5][5] =
        -(LF_CONST * LF_CONST * C_AF_CONST + LR_CONST * LR_CONST * C_AR_CONST) /
        (IZ_CONST * denom_v);
    Ac[5][6] = (LF_CONST * C_AF_CONST) / IZ_CONST;

    double Bc[7][2] = {0};
    Bc[3][0] = 1.0 / VEHICLE_MASS_CONST;
    Bc[6][1] = 1.0;

    // Form M_left = I - 0.5 * dt * Ac
    // Form M_right_Ad = I + 0.5 * dt * Ac
    // Form M_right_Bd = dt * Bc
    // Augment: [M_left | M_right_Ad | M_right_Bd] of size 7 x (7 + 7 + 2) = 7 x
    // 16
    double M[7][16] = {0};
    for (int i = 0; i < 7; ++i) {
      for (int j = 0; j < 7; ++j) {
        double delta = (i == j) ? 1.0 : 0.0;
        M[i][j] = delta - 0.5 * dt_val * Ac[i][j];
        M[i][7 + j] = delta + 0.5 * dt_val * Ac[i][j];
      }
      M[i][14] = dt_val * Bc[i][0];
      M[i][15] = dt_val * Bc[i][1];
    }

    // Gauss-Jordan elimination with partial pivoting
    for (int i = 0; i < 7; ++i) {
      int pivot = i;
      double max_val = std::abs(M[i][i]);
      for (int r = i + 1; r < 7; ++r) {
        double val = std::abs(M[r][i]);
        if (val > max_val) {
          max_val = val;
          pivot = r;
        }
      }
      if (pivot != i) {
        for (int c = 0; c < 16; ++c) {
          std::swap(M[i][c], M[pivot][c]);
        }
      }

      double diag = M[i][i];
      double inv_diag = 1.0 / diag;
      for (int c = 0; c < 16; ++c) {
        M[i][c] *= inv_diag;
      }

      for (int r = 0; r < 7; ++r) {
        if (r != i) {
          double factor = M[r][i];
          for (int c = 0; c < 16; ++c) {
            M[r][c] -= factor * M[i][c];
          }
        }
      }
    }

    for (int i = 0; i < 7; ++i) {
      for (int j = 0; j < 7; ++j) {
        Ad[i][j] = M[i][7 + j];
      }
      Bd[i][0] = M[i][14];
      Bd[i][1] = M[i][15];
    }
    std::memcpy(cached_Ad, Ad, sizeof(cached_Ad));
    std::memcpy(cached_Bd, Bd, sizeof(cached_Bd));
    cached_v_bar = v_bar;
    cached_dt_val = dt_val;
    has_cached_dyn = true;
  }

  // --------------------------------------------------------------------------
  // Evaluates Hermite Spline Reference Curve: position and left unit normal
  // --------------------------------------------------------------------------
  static inline HermiteState eval_hermite(double u, double x0, double y0,
                                          double T0_x, double T0_y, double xg,
                                          double yg, double T1_x, double T1_y) {
    u = std::max(0.0, std::min(1.0, u));
    double u2 = u * u;
    double u3 = u2 * u;

    double h00 = 2.0 * u3 - 3.0 * u2 + 1.0;
    double h10 = u3 - 2.0 * u2 + u;
    double h01 = -2.0 * u3 + 3.0 * u2;
    double h11 = u3 - u2;

    double gx = h00 * x0 + h10 * T0_x + h01 * xg + h11 * T1_x;
    double gy = h00 * y0 + h10 * T0_y + h01 * yg + h11 * T1_y;

    double dh00 = 6.0 * u2 - 6.0 * u;
    double dh10 = 3.0 * u2 - 4.0 * u + 1.0;
    double dh01 = -6.0 * u2 + 6.0 * u;
    double dh11 = 3.0 * u2 - 2.0 * u;

    double dx = dh00 * x0 + dh10 * T0_x + dh01 * xg + dh11 * T1_x;
    double dy = dh00 * y0 + dh10 * T0_y + dh01 * yg + dh11 * T1_y;

    double t_norm = std::hypot(dx, dy);
    double nx, ny;
    if (t_norm < 1e-4) {
      nx = -1.0;
      ny = 0.0;
    } else {
      nx = -dy / t_norm;
      ny = dx / t_norm;
    }
    return {gx, gy, nx, ny};
  }

  // --------------------------------------------------------------------------
  // Evaluates analytical curvature kappa(u) of Hermite Spline Reference Curve
  // --------------------------------------------------------------------------
  static inline double eval_hermite_curvature(double u, double x0, double y0,
                                              double T0_x, double T0_y,
                                              double xg, double yg, double T1_x,
                                              double T1_y) {
    u = std::max(0.0, std::min(1.0, u));
    double u2 = u * u;

    double dh00 = 6.0 * u2 - 6.0 * u;
    double dh10 = 3.0 * u2 - 4.0 * u + 1.0;
    double dh01 = -6.0 * u2 + 6.0 * u;
    double dh11 = 3.0 * u2 - 2.0 * u;

    double dx = dh00 * x0 + dh10 * T0_x + dh01 * xg + dh11 * T1_x;
    double dy = dh00 * y0 + dh10 * T0_y + dh01 * yg + dh11 * T1_y;

    double d2h00 = 12.0 * u - 6.0;
    double d2h10 = 6.0 * u - 4.0;
    double d2h01 = -12.0 * u + 6.0;
    double d2h11 = 6.0 * u - 2.0;

    double ddx = d2h00 * x0 + d2h10 * T0_x + d2h01 * xg + d2h11 * T1_x;
    double ddy = d2h00 * y0 + d2h10 * T0_y + d2h01 * yg + d2h11 * T1_y;

    double speed_sq = dx * dx + dy * dy;
    double denom = std::pow(speed_sq, 1.5);
    if (denom < 1e-6)
      return 0.0;
    return std::abs(dx * ddy - dy * ddx) / denom;
  }

  // --------------------------------------------------------------------------
  // Emergency Shield: Capsule probe helper & kinematic rollout evaluator
  // --------------------------------------------------------------------------
  inline bool probe_vehicle_capsule(double x, double y, double psi,
                                    double bumper_off) const {
    if (!costmap_probe_func || !costmap_handle)
      return true;
    float px = static_cast<float>(x);
    float py = static_cast<float>(y);
    float px_f = static_cast<float>(x - bumper_off * std::sin(psi));
    float py_f = static_cast<float>(y + bumper_off * std::cos(psi));
    return (costmap_probe_func(costmap_handle, &px, &py, 1) != 0) &&
           (costmap_probe_func(costmap_handle, &px_f, &py_f, 1) != 0);
  }

  bool simulate_and_probe_branch(double x0, double y0, double v0, double psi0,
                                 double delta0, double target_steer,
                                 double v_cmd, double lookahead_time,
                                 int lookahead_steps, double *out_xs = nullptr,
                                 double *out_ys = nullptr,
                                 int *out_count = nullptr,
                                 double *out_safe_s = nullptr,
                                 int *out_safe_steps = nullptr,
                                 double s_init = 0.0, int i_start = 0,
                                 double skip_s_m = 0.08,
                                 double bumper_off = 0.06,
                                 double max_probe_s_m = 9.99) {
    double dt_sim = lookahead_time / static_cast<double>(lookahead_steps);
    double x = x0;
    double y = y0;
    double psi = psi0;
    double v = std::max(0.0, v0);
    double delta = delta0;

    if (out_count)
      *out_count = 0;
    if (out_xs && out_ys && out_count) {
      out_xs[0] = x;
      out_ys[0] = y;
      *out_count = 1;
    }

    bool is_safe = true;
    double s_traveled = 0.0;
    double safe_s = s_init;
    int safe_steps = 0;
    for (int i = 0; i < lookahead_steps; ++i) {
      double max_delta_change = MAX_SERVO_RATE_RAD_S_CONST * dt_sim;
      if (target_steer > delta + max_delta_change)
        delta += max_delta_change;
      else if (target_steer < delta - max_delta_change)
        delta -= max_delta_change;
      else
        delta = target_steer;

      double lat_accel = (v * v) * std::abs(std::tan(delta)) / WHEELBASE_CONST;
      double lat_accel_max = mu_friction * GRAVITY_G_CONST;
      double avail_long_accel_sq =
          lat_accel_max * lat_accel_max - lat_accel * lat_accel;
      double max_ax = (avail_long_accel_sq > 0.0)
                          ? std::sqrt(avail_long_accel_sq)
                          : (0.45 * lat_accel_max);

      if (v_cmd < v) {
        v = std::max(v_cmd, v - max_ax * dt_sim);
      } else {
        v = std::min(v_cmd, v + max_ax * dt_sim);
      }

      // In robot frame: +Y forward, +X right, delta > 0 turns left (towards -X)
      double max_yaw_rate = (mu_friction * GRAVITY_G_CONST) / std::max(0.35, v);
      double d_psi = (v / WHEELBASE_CONST) * std::tan(delta);
      d_psi = std::max(-max_yaw_rate, std::min(max_yaw_rate, d_psi));
      double psi_mid = psi + 0.5 * d_psi * dt_sim;
      psi += d_psi * dt_sim;
      x -= v * std::sin(psi_mid) *
           dt_sim; // Leftward lateral displacement for psi > 0
      y += v * std::cos(psi_mid) * dt_sim; // Forward longitudinal displacement
      s_traveled += v * dt_sim;

      if (out_xs && out_ys && out_count && *out_count < MAX_TRAJ_POINTS) {
        out_xs[*out_count] = x;
        out_ys[*out_count] = y;
        (*out_count)++;
      }

      // Skip initial steps while close to origin (prevents side-wall inflation
      // overlap from triggering false reverses) without tunneling at high speed
      double s_total = s_init + s_traveled;
      if ((i + i_start) < 4 && s_total < skip_s_m) {
        if (is_safe) {
          safe_s = s_total;
          safe_steps = i + 1;
        }
        continue;
      }

      // Stop probing beyond max_probe_s_m so high-speed rollouts don't overshoot
      // past the far exit wall of a 1.0m-wide 90-deg corner
      if (s_total > max_probe_s_m && i >= 3) {
        if (is_safe) {
          safe_s = s_total;
          safe_steps = lookahead_steps;
        }
        break;
      }

      if (is_safe && !probe_vehicle_capsule(x, y, psi, bumper_off)) {
        is_safe = false; // Collision
      } else if (is_safe) {
        safe_s = s_total;
        safe_steps = i + 1;
      }
    }
    if (out_safe_s)
      *out_safe_s = safe_s;
    if (out_safe_steps)
      *out_safe_steps = safe_steps;
    return is_safe; // Safe
  }

  // --------------------------------------------------------------------------
  // Physical Trajectory & Emergency Shield Cascade (mode 0=OFF, 1=LEGACY, 2=V2)
  // --------------------------------------------------------------------------
  void run_shield_rollout_and_cascade(
      double &cmd_steer, double &cmd_speed, double xg, double v_bar,
      double delta_0, bool use_mpc_step2 = false, double mpc_x_2 = 0.0,
      double mpc_y_2 = 0.0, double mpc_psi_2 = 0.0, double mpc_v_2 = 0.0,
      double mpc_delta_2 = 0.0, double x0 = 0.0, double y0 = 0.0,
      double psi0 = 0.0, bool is_guided = false) {
    shield_active = false;
    shield_chosen_id = -1;
    shield_severity = 0;
    shield_k1_l_cnt = 0;
    shield_k1_r_cnt = 0;
    shield_k1_l_safe = false;
    shield_k1_r_safe = false;

    shield_k2_l_cnt = 0;
    shield_k2_r_cnt = 0;
    shield_k2_l_safe = false;
    shield_k2_r_safe = false;
    shield_straight_cnt = 0;
    shield_straight_safe = false;
    shield_straight_zero_cnt = 0;
    shield_straight_zero_safe = false;

    if (shield_mode == 0) {
      shield_straight_safe = true;
      shield_straight_zero_safe = true;
      shield_k1_l_safe = true;
      shield_k1_r_safe = true;
      shield_k2_l_safe = true;
      shield_k2_r_safe = true;
      return;
    }

    double dt_sim_step = dt_actuator > 0.005 ? dt_actuator : (1.0 / 60.0);
    double max_delta_rate_step = MAX_SERVO_RATE_RAD_S_CONST * dt_sim_step;
    double max_a_acc = 0.85 * mu_friction * GRAVITY_G_CONST;
    double max_a_dec = 1.00 * mu_friction * GRAVITY_G_CONST;

    // Actual State at t = 0 (vehicle frame origin or projected anchor)
    double act_x = x0;
    double act_y = y0;
    double act_psi = psi0;
    double act_v = std::max(0.0, v_bar);
    double act_delta = delta_0;

    // State at Step 2 (t = 2 * dt)
    double act_x_2 = mpc_x_2;
    double act_y_2 = mpc_y_2;
    double act_psi_2 = mpc_psi_2;
    double act_v_2 = mpc_v_2;
    double act_delta_2 = mpc_delta_2;

    if (!use_mpc_step2) {
      double d_delta_0 =
          std::max(-max_delta_rate_step,
                   std::min(max_delta_rate_step, cmd_steer - act_delta));
      double act_delta_1 = act_delta + d_delta_0;
      double delta_mid_0 = act_delta + 0.5 * d_delta_0;

      double act_v_1 = act_v;
      if (cmd_speed < act_v)
        act_v_1 = std::max(cmd_speed, act_v - max_a_dec * dt_sim_step);
      else
        act_v_1 = std::min(cmd_speed, act_v + max_a_acc * dt_sim_step);
      double v_mid_0 = 0.5 * (act_v + act_v_1);

      double max_yaw_rate_0 =
          (mu_friction * GRAVITY_G_CONST) / std::max(0.35, v_mid_0);
      double d_psi_0 =
          (v_mid_0 / WHEELBASE_CONST) * std::tan(delta_mid_0) * dt_sim_step;
      d_psi_0 = std::max(-max_yaw_rate_0 * dt_sim_step,
                         std::min(max_yaw_rate_0 * dt_sim_step, d_psi_0));
      double psi_mid_0 = act_psi + 0.5 * d_psi_0;
      double act_psi_1 = act_psi + d_psi_0;

      double act_x_1 = act_x - v_mid_0 * std::sin(psi_mid_0) * dt_sim_step;
      double act_y_1 = act_y + v_mid_0 * std::cos(psi_mid_0) * dt_sim_step;

      double d_delta_1 =
          std::max(-max_delta_rate_step,
                   std::min(max_delta_rate_step, cmd_steer - act_delta_1));
      act_delta_2 = act_delta_1 + d_delta_1;
      double delta_mid_1 = act_delta_1 + 0.5 * d_delta_1;

      act_v_2 = act_v_1;
      if (cmd_speed < act_v_1)
        act_v_2 = std::max(cmd_speed, act_v_1 - max_a_dec * dt_sim_step);
      else
        act_v_2 = std::min(cmd_speed, act_v_1 + max_a_acc * dt_sim_step);
      double v_mid_1 = 0.5 * (act_v_1 + act_v_2);

      double max_yaw_rate_1 =
          (mu_friction * GRAVITY_G_CONST) / std::max(0.35, v_mid_1);
      double d_psi_1 =
          (v_mid_1 / WHEELBASE_CONST) * std::tan(delta_mid_1) * dt_sim_step;
      d_psi_1 = std::max(-max_yaw_rate_1 * dt_sim_step,
                         std::min(max_yaw_rate_1 * dt_sim_step, d_psi_1));
      double psi_mid_1 = act_psi_1 + 0.5 * d_psi_1;
      act_psi_2 = act_psi_1 + d_psi_1;

      act_x_2 = act_x_1 - v_mid_1 * std::sin(psi_mid_1) * dt_sim_step;
      act_y_2 = act_y_1 + v_mid_1 * std::cos(psi_mid_1) * dt_sim_step;
    }

    // ------------------------------------------------------------------------
    // LEGACY SHIELD (mode == 1): exact original behavior for A/B benchmarking
    // ------------------------------------------------------------------------
    if (shield_mode == 1) {
      double lookahead_time = 10.0 / 60.0;
      int lookahead_steps = 10;
      double straight_lookahead_time = 12.0 / 60.0;
      double escape_speed = v_cruise_min;

      shield_straight_zero_safe = simulate_and_probe_branch(
          x0, y0, act_v, psi0, delta_0, 0.0,
          std::max(v_cruise_min,
                   act_v - 0.70 * max_a_dec * straight_lookahead_time),
          straight_lookahead_time, 12, shield_straight_zero_x,
          shield_straight_zero_y, &shield_straight_zero_cnt);

      shield_straight_safe = simulate_and_probe_branch(
          act_x_2, act_y_2, act_v_2, act_psi_2, act_delta_2, cmd_steer,
          std::max(v_cruise_min,
                   act_v_2 - 0.70 * max_a_dec * straight_lookahead_time),
          straight_lookahead_time, 12, shield_straight_x, shield_straight_y,
          &shield_straight_cnt);

      if (use_mpc_step2 && shield_straight_safe && best_line_count > 2) {
        int probe_steps = std::min(6, best_line_count - 1 - 2);
        for (int i = 0; i <= probe_steps; ++i) {
          float px = static_cast<float>(best_line_x[2 + i]);
          float py = static_cast<float>(best_line_y[2 + i]);
          if (costmap_probe_func && costmap_handle) {
            if (costmap_probe_func(costmap_handle, &px, &py, 1) == 0) {
              shield_straight_safe = false;
              break;
            }
          }
        }
      }

      shield_k1_l_safe = simulate_and_probe_branch(
          act_x, act_y, act_v, act_psi, act_delta, +MAX_STEERING_RAD_CONST,
          escape_speed, lookahead_time, lookahead_steps, shield_k1_l_x,
          shield_k1_l_y, &shield_k1_l_cnt);
      shield_k1_r_safe = simulate_and_probe_branch(
          act_x, act_y, act_v, act_psi, act_delta, -MAX_STEERING_RAD_CONST,
          escape_speed, lookahead_time, lookahead_steps, shield_k1_r_x,
          shield_k1_r_y, &shield_k1_r_cnt);

      shield_k2_l_safe = simulate_and_probe_branch(
          act_x_2, act_y_2, act_v_2, act_psi_2, act_delta_2,
          +MAX_STEERING_RAD_CONST, escape_speed, lookahead_time,
          lookahead_steps, shield_k2_l_x, shield_k2_l_y, &shield_k2_l_cnt);
      shield_k2_r_safe = simulate_and_probe_branch(
          act_x_2, act_y_2, act_v_2, act_psi_2, act_delta_2,
          -MAX_STEERING_RAD_CONST, escape_speed, lookahead_time,
          lookahead_steps, shield_k2_r_x, shield_k2_r_y, &shield_k2_r_cnt);

      double gentle_speed = std::max(v_cruise_min, act_v * 0.85);
      double emergency_speed = std::max(v_cruise_min, act_v * 0.70);

      if (!shield_straight_safe) {
        if (shield_k2_l_safe && !shield_k2_r_safe) {
          shield_active = true;
          cmd_steer = +MAX_STEERING_RAD_CONST;
          shield_chosen_id = 0;
          cmd_speed = gentle_speed;
          shield_severity = 1;
        } else if (!shield_k2_l_safe && shield_k2_r_safe) {
          shield_active = true;
          cmd_steer = -MAX_STEERING_RAD_CONST;
          shield_chosen_id = 1;
          cmd_speed = gentle_speed;
          shield_severity = 1;
        } else if (!shield_k2_l_safe && !shield_k2_r_safe) {
          if (shield_k1_l_safe && !shield_k1_r_safe) {
            shield_active = true;
            cmd_steer = +MAX_STEERING_RAD_CONST;
            shield_chosen_id = 2;
            cmd_speed = emergency_speed;
            shield_severity = 2;
          } else if (!shield_k1_l_safe && shield_k1_r_safe) {
            shield_active = true;
            cmd_steer = -MAX_STEERING_RAD_CONST;
            shield_chosen_id = 3;
            cmd_speed = emergency_speed;
            shield_severity = 2;
          } else if (shield_k1_l_safe && shield_k1_r_safe) {
            shield_active = true;
            cmd_steer = ((xg - x0) < 0.0) ? +MAX_STEERING_RAD_CONST
                                          : -MAX_STEERING_RAD_CONST;
            shield_chosen_id = ((xg - x0) < 0.0) ? 2 : 3;
            cmd_speed = emergency_speed;
            shield_severity = 2;
          } else {
            shield_active = true;
            shield_chosen_id = 4;
            cmd_speed = 0.0;
            shield_severity = 3;
          }
        }
      }
      return;
    }

    // ------------------------------------------------------------------------
    // SHIELD V2 (mode == 2):
    //   1. Probes actual MPC best_line with vehicle capsule (eliminates
    //      constant-steer false triggers in clean corners).
    //   2. Speed-adaptive lookahead & consistent cumulative skip distance.
    //   3. Multi-angle evasion fan (moderate +/-mid_steer + full +/-max_steer
    //      + straight-zero brake) with traction-consistent speed commands.
    //   4. Inner-corner guard (never slams Step-0 full lock into an inner wall
    //      when only Step-2 is clear).
    //   5. Clearance-ranked partial escape before falling back to reverse.
    // ------------------------------------------------------------------------
    const double min_check_dist = 0.15;
    const double v_excess = std::max(0.0, act_v - 1.50);
    const double check_horizon_s = std::max(
        0.10, std::min(0.40, shield_check_horizon_s +
                                 shield_speed_horizon_gain * v_excess));
    const double v_probe_min = (act_v < 0.75) ? 0.85 : act_v;
    const double evade_horizon_s = std::max(
        std::max(0.15, check_horizon_s),
        std::min(0.38, std::max(shield_evade_horizon_s +
                                    0.65 * shield_speed_horizon_gain * v_excess,
                                (min_check_dist + 0.04) / v_probe_min)));
    const int lookahead_steps = 10;
    const double skip_s = shield_skip_s_m;
    const double bump_off = shield_bumper_offset_m;
    const double full_steer = MAX_STEERING_RAD_CONST;
    const double mid_steer = shield_mid_steer_frac * MAX_STEERING_RAD_CONST;

    const double v_grip_full = std::sqrt(
        mu_friction * GRAVITY_G_CONST * WHEELBASE_CONST /
        std::max(0.08, std::tan(full_steer)));
    const double v_grip_mid = std::sqrt(
        mu_friction * GRAVITY_G_CONST * WHEELBASE_CONST /
        std::max(0.08, std::tan(mid_steer)));

    // Rollout target speed: ensure at least 0.85 m/s probe speed when crawling
    // so evasion rollouts actually reach walls at 0.16-0.22m ahead!
    const double v_roll_full =
        (act_v < 0.75)
            ? 0.85
            : std::min(act_v,
                       std::max(v_cruise_min * 0.78,
                                std::min(act_v * shield_brake_scale,
                                         v_grip_full)));
    const double v_roll_mid =
        (act_v < 0.75)
            ? 0.85
            : std::min(act_v,
                       std::max(v_cruise_min,
                                std::min(act_v * shield_brake_scale,
                                         v_grip_mid * 1.15)));
    const double v_roll_zero =
        (act_v < 0.75)
            ? 0.85
            : std::max(v_cruise_min * 0.60,
                       act_v - 0.85 * max_a_dec * check_horizon_s);

    // 0A. Zero-Steering Straight Braking Probe
    // When guided by a known racing line, align Shield's live-costmap lookahead
    // with the guided MPC's own costmap reach (GP_REACH_M) so far-out known walls
    // that the guided corridor intentionally ignores do not trigger false kicks.
    const double max_check_dist =
        is_guided ? std::min(shield_max_check_dist_m,
                             std::max(0.28, guide_prm[GP_REACH_M]))
                  : shield_max_check_dist_m;
    const double max_evade_dist = std::max(0.42, max_check_dist + 0.06);
    double z0_safe_s = 0.0;
    int z0_safe_steps = 0;
    shield_straight_zero_safe = simulate_and_probe_branch(
        x0, y0, act_v, psi0, delta_0, 0.0, v_roll_zero, check_horizon_s, 12,
        shield_straight_zero_x, shield_straight_zero_y,
        &shield_straight_zero_cnt, &z0_safe_s, &z0_safe_steps, 0.0, 0, skip_s,
        bump_off, max_check_dist);

    // 0B. Actual MPC Planned Trajectory Safety Check (capsule along best_line,
    // bounded by both check_horizon_s AND max_check_dist so tight 90-deg
    // corners on 1.0m tracks don't false-trigger on far exit walls, while
    // ensuring at least min_check_dist (0.18m) is probed even at low speed!)
    double mpc_safe_s = 0.0;
    int mpc_hit_step = -1;
    if (use_mpc_step2 && best_line_count > 2) {
      int k_time = std::min(
          best_line_count - 1,
          std::max(6, static_cast<int>(std::round(check_horizon_s / dt))));
      shield_straight_safe = true;
      shield_straight_cnt = 0;
      double s_cum = 0.0;
      int consec_hits = 0;
      double first_hit_s = 0.0;
      int first_hit_k = -1;
      double blocked_arc_s = 0.0;
      double tail_clear_s = 0.0;
      int tail_clear_steps = 0;
      for (int k = 0; k < best_line_count; ++k) {
        double bx = best_line_x[k];
        double by = best_line_y[k];
        double bpsi = best_line_psi[k];
        double ds_k = 0.0;
        if (k > 0) {
          ds_k = std::hypot(bx - best_line_x[k - 1], by - best_line_y[k - 1]);
          s_cum += ds_k;
        }
        if (k > k_time && s_cum > min_check_dist) {
          if (!(is_guided && !shield_straight_safe && blocked_arc_s <= 0.14 &&
                k <= k_time + 4 && (tail_clear_s < 0.12 || tail_clear_steps < 3))) {
            break;
          }
        }
        if (shield_straight_cnt < MAX_TRAJ_POINTS) {
          shield_straight_x[shield_straight_cnt] = bx;
          shield_straight_y[shield_straight_cnt] = by;
          shield_straight_cnt++;
        }
        if (k < 4 && std::hypot(bx, by) < skip_s) {
          if (shield_straight_safe)
            mpc_safe_s = s_cum;
          continue;
        }
        if (s_cum > max_check_dist && k >= 4) {
          // If guided path grazed a wall near the end of max_check_dist, peek up to
          // +0.20 m further along best_line to distinguish a shallow wall graze from
          // a genuine obstacle/wall collision.
          if (!(is_guided && !shield_straight_safe && blocked_arc_s <= 0.14 &&
                s_cum <= max_check_dist + 0.20 &&
                (tail_clear_s < 0.12 || tail_clear_steps < 3))) {
            break;
          }
        }
        if (shield_straight_safe || is_guided) {
          const bool cap_free = probe_vehicle_capsule(bx, by, bpsi, bump_off);
          if (!cap_free) {
            blocked_arc_s += ds_k;
            tail_clear_s = 0.0;
            tail_clear_steps = 0;
            if (shield_straight_safe) {
              if (consec_hits == 0) {
                first_hit_s = mpc_safe_s;
                first_hit_k = k;
              }
              consec_hits++;
              // Close range (k <= 5 or s_cum <= 0.18m): single hit triggers immediately.
              // Mid range: require 2 consecutive blocked steps to reject
              // single-cell 1.5 cm inflation apex grazes on clean solo corners.
              if (k <= 5 || s_cum <= min_check_dist || consec_hits >= 2) {
                shield_straight_safe = false;
                mpc_hit_step = first_hit_k;
                mpc_safe_s = first_hit_s;
              }
            }
          } else {
            consec_hits = 0;
            tail_clear_s += ds_k;
            tail_clear_steps++;
            if (shield_straight_safe)
              mpc_safe_s = s_cum;
          }
        }
      }
      // Guided inside-apex graze guard: when following the known racing line,
      // a brief side-wall inflation skim (<= 14 cm blocked arc) beyond immediate
      // bumper range that emerges cleanly into >= 12 cm (>= 3 steps) of clear
      // track ahead is an apex graze, not a head-on wall/opponent collision.
      if (is_guided && !shield_straight_safe &&
          mpc_hit_step > 5 && mpc_safe_s >= min_check_dist &&
          blocked_arc_s <= 0.14 && tail_clear_steps >= 3 && tail_clear_s >= 0.12) {
        shield_straight_safe = true;
      }
    } else {
      // OSQP fallback: simulate cmd_steer from (x0, y0)
      int mpc_safe_steps = 0;
      shield_straight_safe = simulate_and_probe_branch(
          act_x, act_y, act_v, act_psi, act_delta, cmd_steer,
          std::min(act_v, cmd_speed), check_horizon_s, 12, shield_straight_x,
          shield_straight_y, &shield_straight_cnt, &mpc_safe_s, &mpc_safe_steps,
          0.0, 0, skip_s, bump_off, max_check_dist);
      if (!shield_straight_safe)
        mpc_hit_step = mpc_safe_steps;
    }

    // 1. Step 0 (k=0) Full-Lock Evasion Micro-Rollouts (immediate)
    double k1_l_s = 0.0, k1_r_s = 0.0;
    int k1_l_st = 0, k1_r_st = 0;
    shield_k1_l_safe = simulate_and_probe_branch(
        act_x, act_y, act_v, act_psi, act_delta, +full_steer, v_roll_full,
        evade_horizon_s, lookahead_steps, shield_k1_l_x, shield_k1_l_y,
        &shield_k1_l_cnt, &k1_l_s, &k1_l_st, 0.0, 0, skip_s, bump_off,
        max_evade_dist);
    shield_k1_r_safe = simulate_and_probe_branch(
        act_x, act_y, act_v, act_psi, act_delta, -full_steer, v_roll_full,
        evade_horizon_s, lookahead_steps, shield_k1_r_x, shield_k1_r_y,
        &shield_k1_r_cnt, &k1_r_s, &k1_r_st, 0.0, 0, skip_s, bump_off,
        max_evade_dist);

    // 2. Step 2 (k=2) Full-Lock Evasion Micro-Rollouts (consistent s_init!)
    const double s_step2 = std::hypot(act_x_2 - act_x, act_y_2 - act_y);
    double k2_l_s = 0.0, k2_r_s = 0.0;
    int k2_l_st = 0, k2_r_st = 0;
    shield_k2_l_safe = simulate_and_probe_branch(
        act_x_2, act_y_2, act_v_2, act_psi_2, act_delta_2, +full_steer,
        v_roll_full, evade_horizon_s, lookahead_steps, shield_k2_l_x,
        shield_k2_l_y, &shield_k2_l_cnt, &k2_l_s, &k2_l_st, s_step2, 2, skip_s,
        bump_off, max_evade_dist);
    shield_k2_r_safe = simulate_and_probe_branch(
        act_x_2, act_y_2, act_v_2, act_psi_2, act_delta_2, -full_steer,
        v_roll_full, evade_horizon_s, lookahead_steps, shield_k2_r_x,
        shield_k2_r_y, &shield_k2_r_cnt, &k2_r_s, &k2_r_st, s_step2, 2, skip_s,
        bump_off, max_evade_dist);

    // Fast path: MPC's actual planned trajectory is collision-free -> no override!
    if (shield_straight_safe) {
      return;
    }

    // 3. Moderate-Steer Evasion Fan (only evaluated when MPC path is blocked!)
    double k1_ml_s = 0.0, k1_mr_s = 0.0, k2_ml_s = 0.0, k2_mr_s = 0.0;
    int k1_ml_st = 0, k1_mr_st = 0, k2_ml_st = 0, k2_mr_st = 0;
    bool k1_ml_safe = simulate_and_probe_branch(
        act_x, act_y, act_v, act_psi, act_delta, +mid_steer, v_roll_mid,
        evade_horizon_s, lookahead_steps, nullptr, nullptr, nullptr, &k1_ml_s,
        &k1_ml_st, 0.0, 0, skip_s, bump_off, max_evade_dist);
    bool k1_mr_safe = simulate_and_probe_branch(
        act_x, act_y, act_v, act_psi, act_delta, -mid_steer, v_roll_mid,
        evade_horizon_s, lookahead_steps, nullptr, nullptr, nullptr, &k1_mr_s,
        &k1_mr_st, 0.0, 0, skip_s, bump_off, max_evade_dist);
    bool k2_ml_safe = simulate_and_probe_branch(
        act_x_2, act_y_2, act_v_2, act_psi_2, act_delta_2, +mid_steer,
        v_roll_mid, evade_horizon_s, lookahead_steps, nullptr, nullptr, nullptr,
        &k2_ml_s, &k2_ml_st, s_step2, 2, skip_s, bump_off, max_evade_dist);
    bool k2_mr_safe = simulate_and_probe_branch(
        act_x_2, act_y_2, act_v_2, act_psi_2, act_delta_2, -mid_steer,
        v_roll_mid, evade_horizon_s, lookahead_steps, nullptr, nullptr, nullptr,
        &k2_mr_s, &k2_mr_st, s_step2, 2, skip_s, bump_off, max_evade_dist);

    // Grip-consistent speed ceilings (never accelerate above MPC's cmd_speed!)
    const double v_gentle_mid = std::max(
        v_cruise_min,
        std::min(act_v * shield_brake_scale, v_grip_mid * 1.15));
    const double v_gentle_full = std::max(
        v_cruise_min,
        std::min(act_v * shield_brake_scale, v_grip_full * 1.15));
    const double v_urgent_full = std::max(
        v_cruise_min * 0.78,
        std::min(act_v * shield_brake_scale * 0.75, v_grip_full));
    const bool is_imminent =
        (mpc_safe_s < 0.28) || (mpc_hit_step >= 0 && mpc_hit_step <= 5);

    auto pick_left_tiebreak = [&]() -> bool {
      // 1. Prefer the side where more forward/delayed branches are completely safe
      int safe_cnt_l = (shield_k1_l_safe ? 1 : 0) + (shield_k2_l_safe ? 2 : 0) +
                       (k1_ml_safe ? 1 : 0) + (k2_ml_safe ? 2 : 0);
      int safe_cnt_r = (shield_k1_r_safe ? 1 : 0) + (shield_k2_r_safe ? 2 : 0) +
                       (k1_mr_safe ? 1 : 0) + (k2_mr_safe ? 2 : 0);
      if (safe_cnt_l != safe_cnt_r)
        return safe_cnt_l > safe_cnt_r;
      // 2. Compare total collision-free travel distance across branches
      double score_l = k1_l_s + k2_l_s + k1_ml_s + k2_ml_s;
      double score_r = k1_r_s + k2_r_s + k1_mr_s + k2_mr_s;
      if (std::abs(score_l - score_r) > 0.02)
        return score_l > score_r;
      // 3. Target gap bias, then current steering direction to avoid chatter
      if (std::abs(xg - x0) > 0.05)
        return (xg - x0) < 0.0;
      return delta_0 >= 0.0;
    };

    const bool ml_clean = k1_ml_safe && (k2_ml_safe || shield_k2_l_safe || (!k2_mr_safe && !shield_k2_r_safe));
    const bool mr_clean = k1_mr_safe && (k2_mr_safe || shield_k2_r_safe || (!k2_ml_safe && !shield_k2_l_safe));

    // Tier 0: In a corner, stay on the gap side when it is nearly as open as the other side.
    // The car has to turn toward the gap anyway, so swerving away from it for a few
    // centimeters of extra room only costs the corner. A gap side that really is
    // blocked fails the distance check and leaves the choice to the tiers below.
    const double gap_dx = xg - x0;
    if (std::abs(gap_dx) > SHIELD_GAP_MIN_OFFSET_M) {
      const bool gap_left = gap_dx < 0.0;
      const double gap_full_s = gap_left ? k1_l_s : k1_r_s;
      const double gap_mid_s = gap_left ? k1_ml_s : k1_mr_s;
      const double gap_s = std::max(gap_full_s, gap_mid_s);
      const double away_s =
          gap_left ? std::max(k1_r_s, k1_mr_s) : std::max(k1_l_s, k1_ml_s);
      const bool gap_mid_clean = gap_left ? ml_clean : mr_clean;
      if (!gap_mid_clean && gap_s >= SHIELD_GAP_MIN_ROOM_M &&
          gap_s >= SHIELD_GAP_MIN_ROOM_FRAC * away_s) {
        // MPC's own steering counts as the moderate branch when it is already tighter
        const double side = gap_left ? 1.0 : -1.0;
        shield_active = true;
        cmd_steer = side * ((gap_full_s >= gap_mid_s)
                                ? full_steer
                                : std::min(full_steer, std::max(mid_steer, side * cmd_steer)));
        cmd_speed = std::min(cmd_speed, is_imminent ? v_urgent_full : v_gentle_full);
        shield_chosen_id = gap_left ? 2 : 3;
        shield_severity = is_imminent ? 2 : 1;
        return;
      }
    }

    // Tier 1: Smooth Immediate Moderate Swerve (+/-mid_steer)
    // Prefer smooth moderate steer whenever completely collision-free so the
    // car clears opponents while staying parallel to the 1.0m track walls.
    // Guard: NEVER un-steer (reduce steering magnitude) when evading in the
    // same direction MPC is already turning tightly (e.g. 28-deg hairpin)!
    if (ml_clean || mr_clean) {
      bool go_left = ml_clean && (!mr_clean || pick_left_tiebreak());
      shield_active = true;
      if (shield_straight_zero_safe &&
          (is_guided || std::abs(cmd_steer) < 0.30) &&
          ((go_left && cmd_steer < -0.05) || (!go_left && cmd_steer > 0.05))) {
        // Straightening to 0.0 is already verified collision-free: avoid slamming
        // opposite lock across zero when a guided or moderate turn clipped an edge.
        cmd_steer = 0.0;
      } else if (go_left) {
        cmd_steer = (cmd_steer > +mid_steer && shield_k1_l_safe)
                        ? std::min(+full_steer, cmd_steer)
                        : +mid_steer;
      } else {
        cmd_steer = (cmd_steer < -mid_steer && shield_k1_r_safe)
                        ? std::max(-full_steer, cmd_steer)
                        : -mid_steer;
      }
      cmd_speed = std::min(cmd_speed, is_imminent ? v_gentle_full : v_gentle_mid);
      shield_chosen_id = go_left ? 0 : 1; // k2_left / k2_right (smooth evade)
      shield_severity = 1;
      return;
    }

    // Tier 2: Immediate Step-0 Full-Lock Evasion (+/-MAX_STEERING_RAD)
    if (shield_k1_l_safe || shield_k1_r_safe) {
      bool go_left =
          shield_k1_l_safe && (!shield_k1_r_safe || pick_left_tiebreak());
      shield_active = true;
      cmd_steer = go_left ? +full_steer : -full_steer;
      cmd_speed = std::min(cmd_speed, is_imminent ? v_urgent_full : v_gentle_full);
      shield_chosen_id = go_left ? (is_imminent ? 2 : 0) : (is_imminent ? 3 : 1);
      shield_severity = is_imminent ? 2 : 1;
      return;
    }

    // Tier 3: Inner-Corner-Guarded Step-2 Safe Evasion
    if (shield_k2_l_safe || shield_k2_r_safe || k2_ml_safe || k2_mr_safe) {
      bool left_ok = (shield_k2_l_safe || k2_ml_safe);
      bool right_ok = (shield_k2_r_safe || k2_mr_safe);
      bool go_left = left_ok && (!right_ok || pick_left_tiebreak());
      shield_active = true;
      cmd_speed = std::min(cmd_speed, v_gentle_full);
      shield_chosen_id = go_left ? 0 : 1;
      shield_severity = 1;
      return;
    }

    // Tier 4: Best-Effort Partial Escape with Hard Braking vs All-Blocked Reverse
    struct PartialCand {
      double steer;
      double safe_s;
      int safe_steps;
      int max_steps;
      double side_bonus;
    };
    const double gap_side_sign = (std::abs(xg - x0) > 0.05) ? (((xg - x0) < 0.0) ? 1.0 : -1.0) : 0.0;
    const PartialCand cands[5] = {
        {+full_steer, k1_l_s, k1_l_st, lookahead_steps, gap_side_sign > 0 ? 0.02 : 0.0},
        {-full_steer, k1_r_s, k1_r_st, lookahead_steps, gap_side_sign < 0 ? 0.02 : 0.0},
        {+mid_steer, k1_ml_s, k1_ml_st, lookahead_steps, gap_side_sign > 0 ? 0.015 : 0.0},
        {-mid_steer, k1_mr_s, k1_mr_st, lookahead_steps, gap_side_sign < 0 ? 0.015 : 0.0},
        {0.0, z0_safe_s, z0_safe_steps, 12, 0.0},
    };
    int best_idx = 0;
    double best_score = cands[0].safe_s + cands[0].side_bonus;
    for (int i = 1; i < 5; ++i) {
      double sc = cands[i].safe_s + cands[i].side_bonus;
      if (sc > best_score + 1e-4) {
        best_score = sc;
        best_idx = i;
      }
    }
    const double best_s = cands[best_idx].safe_s;
    const double best_frac =
        static_cast<double>(cands[best_idx].safe_steps) /
        static_cast<double>(std::max(1, cands[best_idx].max_steps));

    const bool has_braking_room = (best_s >= shield_rev_dist_m);
    const bool has_partial_escape =
        (best_frac >= shield_min_escape_frac && best_s >= 0.16 &&
         best_s >= (mpc_safe_s - 0.01));

    if (has_braking_room || has_partial_escape) {
      shield_active = true;
      cmd_steer = cands[best_idx].steer;
      cmd_speed = std::min(cmd_speed, std::max(0.35, v_cruise_min * 0.55));
      shield_chosen_id = (cmd_steer >= 0.0) ? 2 : 3;
      shield_severity = 2;
      return;
    }

    // All forward evasion paths exhausted -> recommend reverse recovery
    // Also steer toward longest-clearance branch so Brake-First frames evade while stopping!
    shield_active = true;
    shield_chosen_id = 4; // ALL_BLOCKED_REVERSE
    cmd_steer = cands[best_idx].steer;
    cmd_speed = 0.0;
    shield_severity = 3;
  }

  // --------------------------------------------------------------------------
  // KNOWN TRACK: the racing line as plan()'s reference (brain/known_track.py).
  // plan() then keeps to the line instead of heading for the gap. The free
  // corridor is still measured live around it, so what stands on the line is
  // driven round, and the shield has the last word as always.
  // --------------------------------------------------------------------------
  static constexpr int GUIDE_MAX = 128;
  static constexpr int GUIDE_FIRST_K = 3; // nearer points of the horizon lie at the edge of the obstacle map
  enum GuideParam {
    GP_SPEED_LEAD_S,  // the line's speed is taken this much further ahead
    GP_SPEED_TAU_S,   // speed error that the motor control turns into 1 m/s2
    GP_LAT_ACCEL,     // cornering the line is driven with
    GP_WHEELBASE_M,   // tan(steer) = curvature * (wheelbase + understeer * v^2)
    GP_UNDERSTEER,
    GP_REACH_M,       // so far ahead a taken line slows the car
    GP_CTE_GAIN,      // on q_cte while there is a line
    GP_HEADING_GAIN,  // on q_heading
    GP_MARGIN_M,      // the target stays this far inside the free corridor
    GP_BLOCKED_SPEED,      // share of the line's speed where the line is taken
    GP_GRIP,               // cornering the optimiser may plan with: the line's speeds keep the real limit
    GP_REJOIN_MODE,        // 0 = direct fixed-line pull (legacy), 1 = 3-lookahead Frenet Hermite rejoin
    GP_STEER_RATE_GAIN,    // multiplier on QP steering-rate penalty P_vdelta
    GP_HORIZON_EXP,        // horizon ramp exponent on P_d[k] (0 = flat)
    GP_STRAIGHT_CTE_FLOOR, // fraction of CTE weight kept on straights in [0, 1] (1.0 = constant)
    GP_CURV_SCAN_M,        // lookahead distance (m) to detect upcoming corner curvature
    GP_KAPPA_LEAD_S,       // curvature feedforward phase lead (s)
    GP_LOOKAHEAD_1_M,      // near Frenet Hermite rejoin distance (m)
    GP_LOOKAHEAD_2_M,      // mid Frenet Hermite rejoin distance (m)
    GP_LOOKAHEAD_3_M,      // far Frenet Hermite rejoin distance (m)
    GP_LOOKAHEAD_W1,       // weight on lookahead 1
    GP_LOOKAHEAD_W2,       // weight on lookahead 2
    GP_LOOKAHEAD_W3,       // weight on lookahead 3
    GP_COUNT
  };
  int guide_n = 0; // 0 = no line
  double guide_x[GUIDE_MAX], guide_y[GUIDE_MAX], guide_k[GUIDE_MAX],
      guide_v[GUIDE_MAX], guide_s[GUIDE_MAX];
  double guide_prm[GP_COUNT] = {};

  struct LinePoint {
    double x, y, tx, ty, kappa, v;
  };

  void set_guide(int n, const double *x, const double *y, const double *k,
                 const double *v, const double *prm) {
    guide_n = n >= 4 ? std::min(n, GUIDE_MAX) : 0;
    for (int i = 0; i < guide_n; ++i) {
      guide_x[i] = x[i];
      guide_y[i] = y[i];
      guide_k[i] = k[i];
      guide_v[i] = v[i];
      guide_s[i] = i ? guide_s[i - 1] + std::hypot(x[i] - x[i - 1], y[i] - y[i - 1]) : 0.0;
    }
    if (guide_n)
      std::copy(prm, prm + GP_COUNT, guide_prm);
  }

  LinePoint line_point(double s) const {
    int j = 0;
    while (j < guide_n - 2 && guide_s[j + 1] < s)
      ++j;
    const double len = std::max(1e-6, guide_s[j + 1] - guide_s[j]);
    const double f = std::max(0.0, std::min(1.0, (s - guide_s[j]) / len));
    const double ex = guide_x[j + 1] - guide_x[j], ey = guide_y[j + 1] - guide_y[j];
    return {guide_x[j] + f * ex, guide_y[j] + f * ey, ex / len, ey / len,
            guide_k[j] + f * (guide_k[j + 1] - guide_k[j]),
            guide_v[j] + f * (guide_v[j + 1] - guide_v[j])};
  }

  // --------------------------------------------------------------------------
  // MAIN OPTION 2 SL-MPC PLAN FUNCTION
  // --------------------------------------------------------------------------
  int plan(double xg, double yg, double theta_g, double /*aperture_width*/,
           double v_current, double steer_current, double yaw_rate_current,
           double *out_cmd_steer_rad, double *out_cmd_speed_mps,
           double *out_best_cost, int *out_osqp_iters, int *out_status_code,
           double x0 = 0.0, double y0 = 0.0, double psi0 = 0.0) {
    double v_bar = std::max(0.0, v_current);
    double delta_0 = steer_current;
    double r_0 = yaw_rate_current;

    // 1. Establish Curvilinear Reference Spline towards gap centroid
    double L_guide = std::hypot(xg - x0, std::max(0.35, yg - y0));
    double v_nom_floor = std::min(v_nom_min, std::max(0.75, v_cruise_min));
    double v_nom = std::max(v_bar, v_nom_floor);
    double dt_val = this->dt;

    // Own place beside the known line: way along it, metres left of it, heading against it
    const bool guided = guide_n >= 4;
    double s0 = 0.0, e_y0 = 0.0, e_psi0 = 0.0;
    if (guided) {
      double best = 1e18;
      for (int j = 0; j < std::min(guide_n - 1, 24); ++j) {
        const double ex = guide_x[j + 1] - guide_x[j], ey = guide_y[j + 1] - guide_y[j];
        const double len = std::max(1e-6, std::hypot(ex, ey));
        const double f = std::max(
            0.0, std::min(1.0, ((x0 - guide_x[j]) * ex + (y0 - guide_y[j]) * ey) / (len * len)));
        const double d = std::hypot(x0 - guide_x[j] - f * ex, y0 - guide_y[j] - f * ey);
        if (d < best) {
          best = d;
          s0 = guide_s[j] + f * len;
          e_y0 = (ex * (y0 - guide_y[j]) - ey * (x0 - guide_x[j])) / len;
          e_psi0 = std::remainder(psi0 - std::atan2(-ex, ey), 2.0 * PI_CONST);
        }
      }
    }

    // Tangent vector at start:
    // Aligned with the vehicle's projected heading (psi0):
    double T0_x = -L_guide * std::sin(psi0);
    double T0_y = L_guide * std::cos(psi0);

    // Tangent vector at target gap opening:
    double T1_x = xg - x0;
    double T1_y = std::max(0.35, yg - y0);

    // Method 4: Predictive Guide-Spline Turn-In Shaping from IMU Track Flow
    // When confident and approaching an imminent turn, rotate T1 gently into the known
    // corner direction (+rot_ang = CCW / Left toward -X) so spline anticipates blind turns.
    // Attenuated when has_opposite_gap (passing an obstacle/opponent splitting the corridor).
    if (flow_confidence > 0.15 && flow_tangent_gain > 1e-4 &&
        std::abs(flow_kappa_near) > 0.20) {
      double opp_scale = has_opposite_gap ? 0.25 : 1.0;
      double rot_ang = std::max(
          -0.55,
          std::min(0.55, flow_tangent_gain * opp_scale * flow_confidence * flow_kappa_near * 0.45));
      double cr = std::cos(rot_ang);
      double sr = std::sin(rot_ang);
      double rx = T1_x * cr - T1_y * sr;
      double ry = T1_x * sr + T1_y * cr;
      if (ry > 0.20) {
        T1_x = rx;
        T1_y = ry;
      }
    }

    // Frame-invariant turn angle (> 0 = LEFT turn, < 0 = RIGHT turn)
    double turn_angle_left =
        std::atan2(T0_x * T1_y - T0_y * T1_x, T0_x * T1_x + T0_y * T1_y);
    double abs_turn_angle = std::abs(turn_angle_left);
    double turn_sev =
        std::max(0.0, std::min(1.0, (abs_turn_angle - 0.14) / 0.45));
    if (guided) { // the line knows its corners, the gap's direction says nothing about them
      turn_angle_left = 0.0;
      turn_sev = 0.0;
    }

    // Corner braking ceiling from target gap curvature and local spline
    // curvature
    double dist_gap_sq = (xg - x0) * (xg - x0) + (yg - y0) * (yg - y0);
    double kappa_turn = 2.0 * std::abs(xg - x0) / std::max(dist_gap_sq, 0.04);

    // Optional blind 90-deg corner curvature floor (gated against straight obstacles)
    if (blind_turn_kappa > 0.0 && abs_turn_angle > 0.22) {
      double d_fwd_wall = 1.45;
      if (costmap_probe_func && costmap_handle) {
        double fwd_ux = -std::sin(psi0);
        double fwd_uy = std::cos(psi0);
        for (double s = 0.25; s <= 1.45; s += 0.06) {
          float px = static_cast<float>(x0 + s * fwd_ux);
          float py = static_cast<float>(y0 + s * fwd_uy);
          if (costmap_probe_func(costmap_handle, &px, &py, 1) == 0) {
            d_fwd_wall = s;
            break;
          }
        }
      }
      double wall_conf =
          std::max(0.0, std::min(1.0, (1.40 - d_fwd_wall) / 0.65));
      double ang_conf =
          std::max(0.0, std::min(1.0, (abs_turn_angle - 0.22) / 0.45));
      double corner_conf =
          wall_conf * ang_conf * (has_opposite_gap ? 0.15 : 1.0);
      if (corner_conf > 1e-4) {
        // Method 3B: If IMU Track Flow confirms a straight exit ahead, relax conservative blind-turn floor
        double exit_relax = 1.0 - std::min(0.85, flow_exit_boost * 1.5 * flow_exit_straightness * flow_confidence);
        kappa_turn = std::max(kappa_turn, blind_turn_kappa * corner_conf * exit_relax);
      }
    }

    double eff_pitch = (std::abs(pitch_rad) >= 0.087) ? pitch_rad : 0.0;
    // Account for GA-tuned brake_decel_scale (>1.0 at base_mu=0.80) so braking
    // stays physically achievable when mu starts higher than 0.80 or drops on dust
    // while preserving bit-for-bit parity at mu == base_mu_friction.
    double eff_brake_mu = brake_decel_scale * mu_friction;
    if (brake_decel_scale > 0.95) {
      if (mu_friction > base_mu_friction) {
        double base_brake_mu = brake_decel_scale * base_mu_friction;
        eff_brake_mu = std::max(base_brake_mu, 0.95 * mu_friction);
      } else if (mu_friction < base_mu_friction) {
        double denom = std::max(0.05, base_mu_friction - 0.55);
        double t_low = std::max(0.0, std::min(1.0, (mu_friction - 0.55) / denom));
        double eff_scale = 0.95 + (brake_decel_scale - 0.95) * t_low;
        eff_brake_mu = eff_scale * mu_friction;
      }
    }
    double a_decel = std::max(
        0.35 * mu_friction * GRAVITY_G_CONST,
        eff_brake_mu * GRAVITY_G_CONST * std::cos(eff_pitch) +
            GRAVITY_G_CONST * std::sin(eff_pitch));
    a_decel = std::min(a_decel, PLANNED_MAX_BRAKE_MPS2);

    // Preferred bypass side
    double pref_side =
        guided ? 0.0 : (((xg - x0) < 0.0) ? 1.0 : (((xg - x0) > 0.0) ? -1.0 : 0.0));

    // Sample corridor bounds for each MPC horizon step k with continuous
    // sub-stepping
    double d_min_bounds[N + 1];
    double d_max_bounds[N + 1];
    double raw_corridor_width[N + 1];
    bool corridor_any_free[N + 1];
    HermiteState step_states[N + 1];

    // Front-bumper clearance margin based on gap angle
    double angle_to_gap = std::atan2(xg - x0, std::max(0.35, yg - y0));
    double rel_gap_err = guided ? e_psi0
                         : fix_yaw_sign ? (angle_to_gap + psi0) : (angle_to_gap - psi0);
    double yaw_clearance_margin = LF_CONST * std::abs(std::sin(rel_gap_err));

    double min_near_corridor_w = 1.30;
    // The reference: the known line, or a curve to the gap
    auto ref_at = [&](double s) {
      if (guided) {
        const LinePoint p = line_point(s0 + s);
        return HermiteState{p.x, p.y, -p.ty, p.tx};
      }
      return eval_hermite(s / std::max(L_guide, 0.01), x0, y0, T0_x, T0_y, xg, yg, T1_x, T1_y);
    };
    const double ref_end = guided ? 1e9 : L_guide;
    for (int k = 0; k <= N; ++k) {
      double sk = std::min(ref_end, k * v_nom * dt_val);
      step_states[k] = ref_at(sk);

      double d_min_k, d_max_k;
      bool hit_r = false, hit_l = false, any_f = true;
      find_corridor_bounds(step_states[k].gx, step_states[k].gy,
                           step_states[k].nx, step_states[k].ny, pref_side,
                           d_min_k, d_max_k, &hit_r, &hit_l, &any_f);

      // Sub-step continuous collision envelope: focused on immediate near-field
      // horizon (k <= 6)
      if (k >= 1 && k <= 6) {
        double sk_prev = std::min(ref_end, (k - 1) * v_nom * dt_val);
        HermiteState s_mid = ref_at(0.5 * (sk_prev + sk));
        double d_min_mid, d_max_mid;
        bool hit_r_mid = false, hit_l_mid = false, any_f_mid = true;
        find_corridor_bounds(s_mid.gx, s_mid.gy, s_mid.nx, s_mid.ny, pref_side,
                             d_min_mid, d_max_mid, &hit_r_mid, &hit_l_mid,
                             &any_f_mid);
        d_min_k = std::max(d_min_k, d_min_mid);
        d_max_k = std::min(d_max_k, d_max_mid);
        hit_r = hit_r || hit_r_mid;
        hit_l = hit_l || hit_l_mid;
        any_f = any_f && any_f_mid;
      }

      raw_corridor_width[k] = std::max(0.0, d_max_k - d_min_k);
      corridor_any_free[k] = any_f;
      if (k >= 2 && k <= 12 && raw_corridor_width[k] < min_near_corridor_w) {
        min_near_corridor_w = raw_corridor_width[k];
      }

      // Optional one-sided 1.0m track-width clamp (with oblique angle compensation)
      if (track_width_cap_m > 0.0) {
        double w_cap =
            track_width_cap_m / std::max(0.78, std::cos(turn_angle_left));
        if (hit_r && !hit_l) {
          d_max_k = std::min(d_max_k, d_min_k + w_cap);
        } else if (hit_l && !hit_r) {
          d_min_k = std::max(d_min_k, d_max_k - w_cap);
        }
      }

      // Optional inner-corner kinematic radius margin (preserves >= 0.28m width)
      if (inner_corner_margin_m > 0.0 && turn_sev > 1e-4) {
        double extra_in = inner_corner_margin_m * turn_sev;
        double curr_w = d_max_k - d_min_k;
        if (curr_w > 0.28) {
          double apply_in = std::min(extra_in, curr_w - 0.28);
          if (turn_angle_left > 0.0) {
            d_max_k -= apply_in;
          } else {
            d_min_k += apply_in;
          }
        }
      }

      // Apply vehicle yaw overhang margin
      d_min_k += yaw_clearance_margin;
      d_max_k -= yaw_clearance_margin;

      if (guided) {
        // The corridor may lie wholly beside the line: that is how something on it is driven round
        d_min_bounds[k] = std::max(-0.60, std::min(0.60, d_min_k));
        d_max_bounds[k] = std::max(-0.60, std::min(0.60, d_max_k));
        if (d_max_bounds[k] - d_min_bounds[k] < 0.02) {
          const double mid = 0.5 * (d_min_bounds[k] + d_max_bounds[k]);
          d_min_bounds[k] = mid - 0.01;
          d_max_bounds[k] = mid + 0.01;
        }
      } else {
        d_min_bounds[k] = std::max(-0.60, std::min(-0.04, d_min_k));
        d_max_bounds[k] = std::max(0.04, std::min(0.60, d_max_k));
        if (d_min_bounds[k] > d_max_bounds[k]) {
          d_min_bounds[k] = -0.10;
          d_max_bounds[k] = 0.10;
        }
      }
    }

    // Traffic-aware open-corridor speed gate: full IMU speed/exit boosts on open track
    // (>= 0.64 m free corridor), smoothly fades to 0 when pinched by an opponent (< 0.44 m)!
    double speed_open_gate =
        std::max(0.0, std::min(1.0, (min_near_corridor_w - 0.44) / 0.20));
    double eff_exit_mult =
        1.0 + flow_exit_boost * flow_exit_straightness * flow_confidence * speed_open_gate;
    double eff_known_mult =
        (flow_confidence > 0.45 && !has_opposite_gap)
            ? (1.0 + flow_known_grip_boost * flow_confidence * speed_open_gate)
            : 1.0;
    double lat_limit_eff = mu_friction * GRAVITY_G_CONST * v_corner_factor *
                           std::min(1.55, eff_exit_mult * eff_known_mult);
    if (mu_friction > base_mu_friction) {
      // Prevent combined flow boosts from exceeding physical grip ceiling above base_mu
      double high_mu_cap =
          std::max(1.15 * base_mu_friction, 0.98 * mu_friction) * GRAVITY_G_CONST;
      lat_limit_eff = std::min(lat_limit_eff, high_mu_cap);
    }

    // Compute local speed ceiling at each stage k:
    double v_ref_k[N + 1];
    bool blocked_ahead = false;
    double v_limit_k[N + 1]; // known line: what the corridor allows, the line's speeds are its own
    for (int k = 0; k <= N; ++k) {
      double sk = std::min(L_guide, k * v_nom * dt_val);
      double uk = sk / std::max(L_guide, 0.01);

      if (guided) {
        if (!blocked_ahead && k >= GUIDE_FIRST_K &&
            (!corridor_any_free[k] || raw_corridor_width[k] < 0.14))
          blocked_ahead = true;
      } else if (use_corridor_flow) {
        // Corridor-aware blockage: only latch blocked if the actual free
        // corridor disappears (< 14cm), NOT when raw Hermite centerline grazes
        // a corner/robot while a wide passable gap sits right beside it!
        if (!blocked_ahead &&
            (!corridor_any_free[k] || raw_corridor_width[k] < 0.14)) {
          blocked_ahead = true;
        }
      } else {
        // Baseline behavior: probe whether raw Hermite step dot k is occupied
        if (!blocked_ahead && costmap_probe_func && costmap_handle) {
          float px = static_cast<float>(step_states[k].gx);
          float py = static_cast<float>(step_states[k].gy);
          if (costmap_probe_func(costmap_handle, &px, &py, 1) == 0) {
            blocked_ahead = true;
          }
        }
      }

      double v_corner_k;
      if (guided) {
        const double s = k * v_nom * dt_val;
        v_corner_k = line_point(s0 + s).v;
        const double margin = guide_prm[GP_MARGIN_M];
        const bool taken = k >= GUIDE_FIRST_K && s < guide_prm[GP_REACH_M] &&
                           (d_min_bounds[k] > -margin || d_max_bounds[k] < margin);
        v_limit_k[k] = blocked_ahead ? v_cruise_min
                       : taken       ? v_corner_k * guide_prm[GP_BLOCKED_SPEED]
                                     : 1e3;
      } else {
        double kappa_k =
            std::max(kappa_turn, eval_hermite_curvature(uk, x0, y0, T0_x, T0_y,
                                                        xg, yg, T1_x, T1_y));
        v_corner_k = std::sqrt(lat_limit_eff / std::max(kappa_k, 0.08));
      }

      // Smooth speed moderation in genuinely narrow overtaking corridors (< 0.48m)
      if (use_corridor_flow && narrow_corridor_v_gain > 0.0 &&
          raw_corridor_width[k] < 0.48) {
        double tight_frac =
            std::max(0.0, std::min(1.0, (0.48 - raw_corridor_width[k]) / 0.34));
        double scale = 1.0 - narrow_corridor_v_gain * 0.55 * tight_frac;
        v_corner_k *= std::max(0.35, scale);
      }

      if (blocked_ahead && !guided) {
        v_ref_k[k] = v_cruise_min;
      } else {
        v_ref_k[k] = std::min(v_cruise_max, std::max(v_cruise_min, v_corner_k));
      }
    }

    // Backward dynamic braking pass (kinematic reachability)
    if (guided) { // brake for what the corridor asks only: the line's speeds already brake for its corners
      for (int k = N - 1; k >= 0; --k)
        v_limit_k[k] = std::min(v_limit_k[k],
                                std::sqrt(v_limit_k[k + 1] * v_limit_k[k + 1] + 2.0 * a_decel * v_nom * dt_val));
      for (int k = 0; k <= N; ++k)
        v_ref_k[k] = std::max(v_cruise_min, std::min(v_ref_k[k], v_limit_k[k]));
    }
    for (int k = N - 1; k >= 0 && !guided; --k) {
      double ds_step = v_nom * dt_val;
      double v_brake_limit =
          std::sqrt(v_ref_k[k + 1] * v_ref_k[k + 1] + 2.0 * a_decel * ds_step);
      v_ref_k[k] = std::min(v_ref_k[k], v_brake_limit);
      v_ref_k[k] = std::max(
          v_ref_k[k], v_cruise_min); // Never go below minimum cruise speed
    }

    // Method 3A: Predictive Curvature Braking Ceiling from IMU Track Flow
    if (!guided && flow_confidence > 0.15 && flow_speed_blend > 1e-4 && flow_v_limit_mps < v_cruise_max) {
      double w_spd = std::max(0.0, std::min(1.0, flow_speed_blend * flow_confidence));
      double v_flow_cap = std::max(v_cruise_min, flow_v_limit_mps);
      for (int k = 0; k <= N; ++k) {
        if (v_flow_cap < v_ref_k[k]) {
          v_ref_k[k] = (1.0 - w_spd) * v_ref_k[k] + w_spd * v_flow_cap;
          v_ref_k[k] = std::max(v_cruise_min, v_ref_k[k]);
        }
      }
    }
    double v_ref = v_ref_k[0];

    // Zero-cost corridor & guide line populated directly from MPC horizon
    // samples
    corridor_count = N + 1;
    guide_line_count = N + 1;
    for (int k = 0; k <= N; ++k) {
      guide_line_x[k] = step_states[k].gx;
      guide_line_y[k] = step_states[k].gy;
      corridor_left_x[k] =
          step_states[k].gx + d_max_bounds[k] * step_states[k].nx;
      corridor_left_y[k] =
          step_states[k].gy + d_max_bounds[k] * step_states[k].ny;
      corridor_right_x[k] =
          step_states[k].gx + d_min_bounds[k] * step_states[k].nx;
      corridor_right_y[k] =
          step_states[k].gy + d_min_bounds[k] * step_states[k].ny;
    }

    // 3. Discretize dynamics
    double Ad[7][7];
    double Bd[7][2];
    discretize_dynamics(v_bar, dt_val, Ad, Bd);

    // Update A_data with Ad and Bd entries
    for (int idx = 0; idx < NUM_AD_ENTRIES; ++idx) {
      const auto &e = A_AD_ENTRIES[idx];
      A_data[e.p] = -Ad[e.i][e.j];
    }
    for (int idx = 0; idx < NUM_BD_ENTRIES; ++idx) {
      const auto &e = A_BD_ENTRIES[idx];
      A_data[e.p] = -Bd[e.i][e.j];
    }

    // Friction envelope limits
    double lat_accel_max = 0.95 * mu_friction * GRAVITY_G_CONST;
    if (guided)
      lat_accel_max = std::max(lat_accel_max, guide_prm[GP_GRIP]);
    double max_Fx = mu_friction * VEHICLE_MASS_CONST * GRAVITY_G_CONST;
    double c1 = MPC_FRICTION_OCTAGON_C1_CONST;
    double s_fx = 1.0 / std::max(max_Fx, 1e-3);

    // The speed the car can have at each step: the grip limits on the steering must be for that,
    // not for the line's speed while the car is still far below it
    double v_can_k[N + 1];
    for (int k = 0; k <= N; ++k)
      v_can_k[k] = std::min(std::max(v_ref_k[k], v_bar - k * a_decel * dt_val), v_bar + 6.0 * k * dt_val);

    // Update Diamond entries in A_data
    for (int idx = 0; idx < NUM_DIAMOND_FX_ENTRIES; ++idx) {
      const auto &e = A_DIAMOND_FX_ENTRIES[idx];
      A_data[e.p] = e.sx * s_fx;
    }
    for (int idx = 0; idx < NUM_DIAMOND_DELTA_ENTRIES; ++idx) {
      const auto &e = A_DIAMOND_DELTA_ENTRIES[idx];
      double vk_nom = guided ? v_can_k[e.k] : std::max(v_ref_k[e.k], v_bar - e.k * a_decel * dt_val);
      double s_fy_k = c1 * (vk_nom * vk_nom) /
                      std::max(0.10, lat_accel_max * WHEELBASE_CONST);
      A_data[e.p] = e.sy * s_fy_k;
    }

    // Setup linear cost q_vec
    std::memset(q_vec, 0, sizeof(q_vec));
    double r_acc = r_accel;
    constexpr int VX_P_INDICES[31] = {
        2,  6,  10, 14, 18, 22, 26, 30, 34, 38,  42,  46,  50,  54,  58, 62,
        66, 70, 74, 78, 82, 86, 90, 94, 98, 102, 106, 110, 114, 118, 122};

    bool has_flow_lat =
        (flow_confidence > 0.15) &&
        ((flow_outer_setup_bias > 1e-4 && std::abs(flow_approach_setup) > 0.05) ||
         (flow_apex_bias > 1e-4 && std::abs(flow_kappa_near) > 0.25));

    double p_saved[2 * 31];
    double p_vdelta_saved[30];
    const bool use_frenet_rejoin = guided && (guide_prm[GP_REJOIN_MODE] >= 0.5);

    // Curvature-scheduled CTE scaling: relax lateral pull on straights, tighten approaching/in corners
    double curv_cte_scale = 1.0;
    if (guided && guide_prm[GP_STRAIGHT_CTE_FLOOR] < 0.999) {
      const double L_scan = std::max(0.30, guide_prm[GP_CURV_SCAN_M]);
      double k_max_ahead = 0.0;
      for (double sc = 0.0; sc <= L_scan + 1e-4; sc += 0.10) {
        k_max_ahead = std::max(k_max_ahead, std::abs(line_point(s0 + sc).kappa));
      }
      const double w_floor = std::max(0.0, std::min(1.0, guide_prm[GP_STRAIGHT_CTE_FLOOR]));
      const double c_blend = std::min(1.0, 0.90 * k_max_ahead);
      curv_cte_scale = w_floor + (1.0 - w_floor) * c_blend;
    }

    // Multi-lookahead Frenet Hermite rejoin distances and normalized weights
    double fh_L[3] = {0.45, 1.00, 1.80};
    double fh_w[3] = {0.25, 0.45, 0.30};
    if (use_frenet_rejoin) {
      const double k_ahead = std::max(std::abs(line_point(s0).kappa),
                                      std::abs(line_point(s0 + 0.50).kappa));
      const double k_shrink = 1.0 / (1.0 + 0.45 * k_ahead);
      fh_L[0] = std::max(0.25, std::min(2.50, guide_prm[GP_LOOKAHEAD_1_M] * k_shrink));
      fh_L[1] = std::max(0.25, std::min(2.50, guide_prm[GP_LOOKAHEAD_2_M] * k_shrink));
      fh_L[2] = std::max(0.25, std::min(2.50, guide_prm[GP_LOOKAHEAD_3_M] * k_shrink));
      fh_w[0] = std::max(0.0, guide_prm[GP_LOOKAHEAD_W1]);
      fh_w[1] = std::max(0.0, guide_prm[GP_LOOKAHEAD_W2]);
      fh_w[2] = std::max(0.0, guide_prm[GP_LOOKAHEAD_W3]);
      double ws = fh_w[0] + fh_w[1] + fh_w[2];
      if (ws < 1e-6) {
        fh_w[0] = 0.25;
        fh_w[1] = 0.45;
        fh_w[2] = 0.30;
        ws = 1.0;
      }
      for (int m = 0; m < 3; ++m)
        fh_w[m] /= ws;
    }

    if (guided) {
      const double h_exp = std::max(0.0, guide_prm[GP_HORIZON_EXP]);
      const double sr_gain = std::max(0.05, guide_prm[GP_STEER_RATE_GAIN]);
      for (int k = 0; k <= N; ++k) {
        p_saved[2 * k + 0] = P_data[4 * k + 0];
        p_saved[2 * k + 1] = P_data[4 * k + 1];
        double w_h = 1.0;
        if (h_exp > 1e-4) {
          const double frac = static_cast<double>(k) / static_cast<double>(N);
          w_h = (h_exp + 1.0) * std::pow(frac, h_exp);
        }
        const double w_psi = (h_exp > 1e-4) ? (0.4 + 0.6 * w_h) : 1.0;
        P_data[4 * k + 0] *= guide_prm[GP_CTE_GAIN] * w_h * curv_cte_scale;
        P_data[4 * k + 1] *= guide_prm[GP_HEADING_GAIN] * w_psi;
      }
      for (int k = 0; k < N; ++k) {
        p_vdelta_saved[k] = P_data[4 * 31 + 2 * k + 1];
        P_data[4 * 31 + 2 * k + 1] *= sr_gain;
      }
    }

    double center_const_offset = 0.0;
    for (int k = 0; k <= N; ++k) {
      int ix = k * nx;
      double vk_target = v_ref_k[k];
      double w_v_k = (vk_target < 2.2) ? (r_acc * 3.0) : r_acc;
      q_vec[ix + 3] += -w_v_k * vk_target;
      P_data[VX_P_INDICES[k]] = w_v_k;
      if (guided) {
        // Stay on the line (or 3-lookahead Frenet Hermite rejoin curve), clamped inside the free corridor
        const double lo = d_min_bounds[k] + guide_prm[GP_MARGIN_M];
        const double hi = d_max_bounds[k] - guide_prm[GP_MARGIN_M];
        double d_pref = 0.0;
        double e_psi_pref = 0.0;
        if (use_frenet_rejoin) {
          const double sk = k * v_nom * dt_val;
          const double slope0 = std::max(-0.50, std::min(0.50, e_psi0));
          for (int m = 0; m < 3; ++m) {
            if (fh_w[m] <= 1e-6)
              continue;
            const double Lm = fh_L[m];
            const double u = std::min(1.0, sk / Lm);
            const double u2 = u * u, u3 = u2 * u;
            const double h00 = 2.0 * u3 - 3.0 * u2 + 1.0;
            const double h10 = u3 - 2.0 * u2 + u;
            d_pref += fh_w[m] * (h00 * e_y0 + h10 * (Lm * slope0));
            if (sk < Lm) {
              const double dh00 = 6.0 * u2 - 6.0 * u;
              const double dh10 = 3.0 * u2 - 4.0 * u + 1.0;
              e_psi_pref += fh_w[m] * ((dh00 * e_y0) / Lm + dh10 * slope0);
            }
          }
        }
        const double d_target_k = lo <= hi ? std::max(lo, std::min(hi, d_pref)) : 0.5 * (lo + hi);
        const double p_d_k = P_data[4 * k + 0];
        q_vec[ix + 1] += -p_d_k * d_target_k;
        center_const_offset += 0.5 * p_d_k * d_target_k * d_target_k;
        if (std::abs(e_psi_pref) > 1e-6) {
          const double p_psi_k = P_data[4 * k + 1];
          q_vec[ix + 2] += -p_psi_k * e_psi_pref;
          center_const_offset += 0.5 * p_psi_k * e_psi_pref * e_psi_pref;
        }
      } else if (k >= 1 && (center_bias > 0.0 || has_flow_lat ||
                            (corner_outer_bias > 0.0 && turn_sev > 1e-4 && k <= 12))) {
        double d_center_k = 0.5 * (d_min_bounds[k] + d_max_bounds[k]);
        double d_target_k = center_bias * d_center_k;
        if (corner_outer_bias > 0.0 && turn_sev > 1e-4 && k <= 12) {
          double entry_frac = 1.0 - (static_cast<double>(k - 1) / 12.0);
          double w_outer =
              std::min(0.85, corner_outer_bias * turn_sev * entry_frac);
          double d_out_k = (turn_angle_left > 0.0) ? (d_min_bounds[k] + 0.04)
                                                   : (d_max_bounds[k] - 0.04);
          d_out_k =
              std::max(d_min_bounds[k], std::min(d_max_bounds[k], d_out_k));
          d_target_k = (1.0 - w_outer) * d_target_k + w_outer * d_out_k;
        }
        // Method 1A & 1B: Traffic-Aware IMU Track Flow Outside-In-Outside Corridor Shaping
        // Smoothly fades to 0 when free corridor is pinched (<0.44m, e.g., passing an opponent/pillar)
        // so reactive obstacle avoidance always has 100% priority in traffic!
        if (has_flow_lat) {
          double open_gate = std::max(0.0, std::min(1.0, (raw_corridor_width[k] - 0.44) / 0.22));
          double safe_lo = d_min_bounds[k] + 0.07;
          double safe_hi = d_max_bounds[k] - 0.07;
          if (open_gate > 0.01 && safe_hi > safe_lo + 0.04) {
            // 1A. Corner Approach Outside Setup:
            // flow_approach_setup > 0 => upcoming LEFT turn => shift RIGHT (safe_lo)
            // flow_approach_setup < 0 => upcoming RIGHT turn => shift LEFT (safe_hi)
            if (flow_outer_setup_bias > 1e-4 && std::abs(flow_approach_setup) > 0.05 && k <= 18) {
              double w_setup = std::min(
                  0.85, open_gate * flow_outer_setup_bias * flow_confidence * std::abs(flow_approach_setup));
              double d_outside = (flow_approach_setup > 0.0) ? safe_lo : safe_hi;
              d_target_k = (1.0 - w_setup) * d_target_k + w_setup * d_outside;
            }
            // 1B. Turn-In & Apex Clipping:
            // flow_kappa_near > 0 => imminent LEFT turn => clip INSIDE LEFT (safe_hi)
            // flow_kappa_near < 0 => imminent RIGHT turn => clip INSIDE RIGHT (safe_lo)
            if (flow_apex_bias > 1e-4 && std::abs(flow_kappa_near) > 0.25 && k >= 3) {
              double k_mag = std::min(1.0, (std::abs(flow_kappa_near) - 0.25) / 0.95);
              double w_apex = std::min(0.85, open_gate * flow_apex_bias * flow_confidence * k_mag);
              double d_inside = (flow_kappa_near > 0.0) ? safe_hi : safe_lo;
              d_target_k = (1.0 - w_apex) * d_target_k + w_apex * d_inside;
            }
          }
        }
        double p_d_k = P_data[4 * k + 0];
        q_vec[ix + 1] += -p_d_k * d_target_k;
        center_const_offset += 0.5 * p_d_k * d_target_k * d_target_k;
      }
      int ie_c = (N + 1) * nx + N * nu + k;
      q_vec[ie_c] += MPC_WEIGHT_SLACK_EPS_CONST;
    }

    double w_progress = (v_ref < 2.0) ? (q_progress * 0.35) : q_progress;
    q_vec[N * nx] += -w_progress;

    double w_slip_slack = 150.0;
    for (int k = 1; k <= N; ++k) {
      int ie_s = (N + 1) * nx + N * nu + (N + 1) + (k - 1);
      q_vec[ie_s] += w_slip_slack;
    }

    // 4. Construct Bounds vectors l_arr and u_arr
    std::memset(l_arr, 0, sizeof(l_arr));
    std::memset(u_arr, 0, sizeof(u_arr));

    // Initial state: heading error towards gap target drives the QP to steer
    // into the turn
    double e_psi_0 = rel_gap_err;
    while (e_psi_0 > PI_CONST)
      e_psi_0 -= 2.0 * PI_CONST;
    while (e_psi_0 < -PI_CONST)
      e_psi_0 += 2.0 * PI_CONST;
    double x_init[7] = {0.0, e_y0, e_psi_0, v_bar, 0.0, r_0, delta_0};
    for (int i = 0; i < 7; ++i) {
      l_arr[i] = x_init[i];
      u_arr[i] = x_init[i];
    }

    // Dynamics: l=0, u=0 (already 0). Along the known line the reference turns under the car.
    if (guided) {
      const double k_lead = std::max(0.0, v_bar * std::max(0.0, guide_prm[GP_KAPPA_LEAD_S]));
      for (int k = 0; k < N; ++k) {
        const double turn = -line_point(s0 + k_lead + (k + 0.5) * v_nom * dt_val).kappa *
                            std::max(v_bar, 0.5) * dt_val;
        const int row = 7 + k * nx;
        l_arr[row + 2] = u_arr[row + 2] = turn;
        l_arr[row + 1] = u_arr[row + 1] = 0.5 * dt_val * v_bar * turn;
      }
    }

    // Slack Corridor
    int row_corr = 7 + N * nx;
    for (int k = 0; k <= N; ++k) {
      l_arr[row_corr + 2 * k] = -10.0;
      u_arr[row_corr + 2 * k] = d_max_bounds[k];
      l_arr[row_corr + 2 * k + 1] = d_min_bounds[k];
      u_arr[row_corr + 2 * k + 1] = 10.0;
    }

    // Slew limits
    int row_slew = row_corr + 2 * (N + 1);
    for (int k = 0; k < N; ++k) {
      l_arr[row_slew + k] = -MAX_SERVO_RATE_RAD_S_CONST;
      u_arr[row_slew + k] = MAX_SERVO_RATE_RAD_S_CONST;
    }

    // Steer limits
    int row_steer = row_slew + N;
    for (int k = 0; k < N; ++k) {
      l_arr[row_steer + k] = -MAX_STEERING_RAD_CONST;
      u_arr[row_steer + k] = MAX_STEERING_RAD_CONST;
    }

    // Physical Tire Traction limit
    int row_trac = row_steer + N;
    for (int k = 1; k <= N; ++k) {
      int idx = k - 1;
      double vk_nom = guided ? v_can_k[k] : std::max(v_ref, v_bar - k * a_decel * dt_val);
      double delta_k_max =
          std::max(8.0 * PI_CONST / 180.0,
                   std::min(MAX_STEERING_RAD_CONST,
                            std::atan((lat_accel_max * WHEELBASE_CONST) /
                                      std::max(0.20, vk_nom * vk_nom))));
      l_arr[row_trac + 2 * idx] = -10.0;
      u_arr[row_trac + 2 * idx] = delta_k_max;
      l_arr[row_trac + 2 * idx + 1] = -delta_k_max;
      u_arr[row_trac + 2 * idx + 1] = 10.0;
    }

    // Slack non-negativity
    int row_slack_corr = row_trac + 2 * N;
    for (int k = 0; k <= N; ++k) {
      l_arr[row_slack_corr + k] = 0.0;
      u_arr[row_slack_corr + k] = 1.0;
    }
    int row_slack_slip = row_slack_corr + (N + 1);
    for (int k = 0; k < N; ++k) {
      l_arr[row_slack_slip + k] = 0.0;
      u_arr[row_slack_slip + k] = 1.0;
    }

    // Motor Force bounds
    int row_motor = row_slack_slip + N;
    for (int k = 0; k < N; ++k) {
      l_arr[row_motor + k] =
          -std::min(max_Fx, ESP32_MAX_BRAKE_MPS2 * VEHICLE_MASS_CONST);
      u_arr[row_motor + k] = max_Fx;
    }

    // Friction diamond bounds
    int row_diamond = row_motor + N;
    for (int k = 0; k < 4 * (N - 1); ++k) {
      l_arr[row_diamond + k] = -10.0;
      u_arr[row_diamond + k] = 1.25;
    }

    // 5. Update OSQP problem data and solve
    load_shared_solver(P_data, q_vec, A_data, l_arr, u_arr);
    if (guided) {
      for (int k = 0; k <= N; ++k) {
        P_data[4 * k + 0] = p_saved[2 * k + 0];
        P_data[4 * k + 1] = p_saved[2 * k + 1];
      }
      for (int k = 0; k < N; ++k) {
        P_data[4 * 31 + 2 * k + 1] = p_vdelta_saved[k];
      }
    }

    // Load instance-specific warm start to prevent dual-solve
    // cross-contamination
    if (has_solution) {
      osqp_warm_start(&solver, saved_x, saved_y);
    } else {
      osqp_cold_start(&solver);
    }

    if (solver.settings) {
      solver.settings->max_iter = max_iterations;
    }

    osqp_solve(&solver);

    int status_val = solver.info->status_val;

    *out_osqp_iters = solver.info->iter;
    *out_best_cost = solver.info->obj_val + center_const_offset;

    if (status_val == 1 || status_val == 2 || status_val == 7) {
      *out_status_code = 0; // OPTIMAL_OSQP_MPC

      // Cache solution for this instance's next warm start
      for (int i = 0; i < MPC_N_VARS; ++i) {
        saved_x[i] = solver.solution->x[i];
      }
      if (solver.solution->y) {
        for (int i = 0; i < MPC_N_CONSTR; ++i) {
          saved_y[i] = solver.solution->y[i];
        }
      }
      has_solution = true;

      // Extract best predicted line via forward kinematic bicycle rollout of
      // optimal solution
      best_line_count = N + 1;
      best_line_x[0] = x0;
      best_line_y[0] = y0;
      best_line_psi[0] = psi0;
      double cur_x = x0;
      double cur_y = y0;
      double cur_psi = psi0;
      double mpc_psi_2 = psi0;

      for (int k = 0; k < N; ++k) {
        double vk = std::max(0.10, solver.solution->x[k * nx + 3]);
        double deltak = solver.solution->x[k * nx + 6];
        double d_psi = (vk / WHEELBASE_CONST) * std::tan(deltak);
        double max_yaw_rate =
            (mu_friction * GRAVITY_G_CONST) / std::max(0.35, vk);
        d_psi = std::max(-max_yaw_rate, std::min(max_yaw_rate, d_psi));

        double psi_mid = cur_psi + 0.5 * d_psi * dt_val;
        cur_psi += d_psi * dt_val;
        cur_x -= vk * std::sin(psi_mid) * dt_val;
        cur_y += vk * std::cos(psi_mid) * dt_val;

        best_line_x[k + 1] = cur_x;
        best_line_y[k + 1] = cur_y;
        best_line_psi[k + 1] = cur_psi;

        if (k == 1) {
          // Exactly at Step 2 (end of step 1 rollout):
          // Record true heading of the vehicle along best_line
          mpc_psi_2 = cur_psi;
        }
      }

      // Optimal steering output
      double v_delta_0 = solver.solution->x[(N + 1) * nx + 1];
      double delta_opt = delta_0 + v_delta_0 * dt_actuator;
      double cmd_steer = std::max(-MAX_STEERING_RAD_CONST,
                                  std::min(MAX_STEERING_RAD_CONST, delta_opt));
      *out_cmd_steer_rad = cmd_steer;

      // Optimal forward speed command
      double fx_0 = solver.solution->x[(N + 1) * nx + 0];
      double cmd_speed;
      const bool is_braking = fx_0 < -0.15 && (v_ref <= v_bar + 0.10 || fx_0 < -0.50);
      if (is_braking) {
        cmd_speed = std::max(
            v_cruise_min,
            std::min(v_cruise_max,
                     v_bar + (fx_0 / VEHICLE_MASS_CONST) * dt_actuator));
      } else {
        // Loose 60 Hz acceleration clamp; 400 Hz ESP32 electronic_diff enforces realistic traction ramp
        double max_accel_loose = 1.60 * mu_friction * GRAVITY_G_CONST;
        cmd_speed = std::max(
            v_cruise_min,
            std::min(v_cruise_max,
                     std::min(v_ref, v_bar + max_accel_loose * dt_actuator * 4.0)));
      }

      double mpc_x_2 = best_line_x[2];
      double mpc_y_2 = best_line_y[2];
      double mpc_v_2 = solver.solution->x[2 * nx + 3];
      double mpc_delta_2 = solver.solution->x[2 * nx + 6];

      double side_x = xg; // the shield leans to this side when it evades
      if (guided) {
        // The line's speed, ahead of time like the motors need it, unless the corridor asks for less
        const double lead = v_bar * guide_prm[GP_SPEED_LEAD_S];
        const double v_now = line_point(s0 + lead).v;
        const double v_next = line_point(s0 + lead + std::max(v_bar, 0.5) * 0.05).v;
        const double acc = std::max(-7.0, std::min(7.0, (v_next - v_now) / 0.05));
        double v_cmd = std::min(v_now + guide_prm[GP_SPEED_TAU_S] * acc, v_limit_k[0]);
        const double lever = guide_prm[GP_WHEELBASE_M] + guide_prm[GP_UNDERSTEER] * v_bar * v_bar;
        const double kappa = std::abs(std::tan(cmd_steer)) / lever;
        v_cmd = std::min(v_cmd, std::sqrt(guide_prm[GP_LAT_ACCEL] / std::max(0.05, kappa)));
        cmd_speed = std::max(v_cruise_min, std::min(v_cruise_max, v_cmd));
        side_x = line_point(s0 + 1.0).x;
      }

      run_shield_rollout_and_cascade(cmd_steer, cmd_speed, side_x, v_bar, delta_0,
                                     true, mpc_x_2, mpc_y_2, mpc_psi_2, mpc_v_2,
                                     mpc_delta_2, x0, y0, psi0, guided);

      // The ESP32 turns speed error into braking force as a_x = v_err / tau, so a
      // one-step target (v - a*dt) only asks for ~14% of the planned deceleration.
      // Shield evasions keep their own absolute speed targets.
      if (is_braking && !shield_active && !guided) {
        cmd_speed = std::max(
            v_cruise_min,
            std::min(cmd_speed, v_bar + (fx_0 / VEHICLE_MASS_CONST) * ESP32_SPEED_FF_TAU_S));
      }

      *out_cmd_steer_rad = cmd_steer;
      *out_cmd_speed_mps = cmd_speed;
      return 1;
    }

    // Fallback on solver error
    *out_status_code = -1; // FALLBACK_SL_MPC
    double fb_steer = std::max(
        -MAX_STEERING_RAD_CONST,
        std::min(MAX_STEERING_RAD_CONST,
                 -std::atan2(xg - x0, std::max(0.40, yg - y0)) + psi0));
    double fb_speed = v_cruise_min;
    run_shield_rollout_and_cascade(fb_steer, fb_speed, xg, v_bar, delta_0,
                                   false, 0, 0, 0, 0, 0, x0, y0, psi0);

    *out_cmd_steer_rad = fb_steer;
    *out_cmd_speed_mps = fb_speed;

    best_line_count = 16;
    for (int i = 0; i < 16; ++i) {
      double u = static_cast<double>(i) / 15.0;
      HermiteState s = eval_hermite(u, x0, y0, T0_x, T0_y, xg, yg, T1_x, T1_y);
      best_line_x[i] = s.gx;
      best_line_y[i] = s.gy;
    }
    return 0;
  }

  // --------------------------------------------------------------------------
  // KNOWN TRACK: steer along a given line (brain/known_track.py)
  // Predicts the drive along the line until the car could have stopped. Returns 1
  // when that path is free, -1 when the live costmap blocks it, -2 when the shield
  // would step in, 0 without a line; plan() then decides as if there were none.
  //   lx, ly, lk, lv: points ahead (sensor frame), curvature (+ = left), speed
  //   ox, oy: things the map does not know; the costmap is only asked close by,
  //   further out it draws the known walls too wide
  //   (they may drive on meanwhile: unknown_vx, unknown_vy)
  //   prm: LineParam below
  // --------------------------------------------------------------------------
  enum LineParam {
    LP_CONVERGE_M,   // way in which half of an offset is steered away...
    LP_CONVERGE_S,   // ...and what is added to it per m/s
    LP_STEER_LEAD_S, // the curvature is taken this much further ahead
    LP_SPEED_LEAD_S, // same for the speed
    LP_SPEED_TAU_S,  // speed error that the motor control turns into 1 m/s2
    LP_LAT_ACCEL,    // speed limit in a turn tighter than the line's
    LP_WHEELBASE_M,  // tan(steer) = curvature * (wheelbase + understeer * v^2)
    LP_UNDERSTEER,
    LP_COSTMAP_M,    // the costmap is asked this far ahead
    LP_CLEAR_M,      // room needed around unknown things, from the car's middle line
    LP_COUNT
  };

  double unknown_vx = 0.0, unknown_vy = 0.0; // how the unknown things move, set before every follow_line

  int follow_line(int n, const double *lx, const double *ly, const double *lk,
                  const double *lv, double v0, double delta_0, double x0,
                  double y0, double psi0, int n_obs, const double *ox,
                  const double *oy, const double *prm, double *out_steer,
                  double *out_speed) {
    if (n < 4)
      return 0;
    const double step = 1.0 / 60.0;
    double x = x0, y = y0, psi = psi0, v = std::max(0.0, v0), delta = delta_0;
    const double need_s = 0.25 + 0.10 * v + v * v / (2.0 * 5.5);
    double gone = 0.0, cmd_steer = 0.0, cmd_speed = 0.0;
    int i = 0, hits = 0;
    best_line_x[0] = x;
    best_line_y[0] = y;
    best_line_psi[0] = psi;
    best_line_count = 1;

    auto at = [&](const double *a, double pos) {
      double q = std::max(0.0, std::min(static_cast<double>(n - 1), pos));
      int j = std::min(n - 2, static_cast<int>(q));
      return a[j] + (q - j) * (a[j + 1] - a[j]);
    };
    const double gap = std::hypot(lx[1] - lx[0], ly[1] - ly[0]);

    for (int k = 0; k < 48; ++k) {
      // Nearest place on the line, only ever forward
      double f = 0.0;
      while (true) {
        double ex = lx[i + 1] - lx[i], ey = ly[i + 1] - ly[i];
        f = ((x - lx[i]) * ex + (y - ly[i]) * ey) / std::max(1e-9, ex * ex + ey * ey);
        if (f > 1.0 && i < n - 3)
          ++i;
        else
          break;
      }
      double ex = lx[i + 1] - lx[i], ey = ly[i + 1] - ly[i];
      double len = std::max(1e-6, std::hypot(ex, ey));
      double off = (-(x - lx[i]) * ey + (y - ly[i]) * ex) / len; // + = left of it
      double pos = i + f;
      double psi_line = std::atan2(-ex, ey);
      double reach = prm[LP_CONVERGE_M] + prm[LP_CONVERGE_S] * v;
      double psi_want = psi_line - std::max(-0.6, std::min(0.6, off / (2.0 * reach)));
      double err = std::remainder(psi_want - psi, 2.0 * PI_CONST);
      double kappa = at(lk, pos + v * prm[LP_STEER_LEAD_S] / gap) + 2.0 / reach * err;
      double lever = prm[LP_WHEELBASE_M] + prm[LP_UNDERSTEER] * v * v;
      double want = std::max(-MAX_STEERING_RAD_CONST,
                             std::min(MAX_STEERING_RAD_CONST, std::atan(kappa * lever)));
      double v_turn = std::sqrt(prm[LP_LAT_ACCEL] / std::max(0.05, std::abs(kappa)));
      double v_line = std::min(at(lv, pos + v * prm[LP_SPEED_LEAD_S] / gap), v_turn);
      if (k == 0) {
        cmd_steer = want;
        double v_next = at(lv, pos + v * (prm[LP_SPEED_LEAD_S] + 0.05) / gap);
        double acc = (v_next - at(lv, pos + v * prm[LP_SPEED_LEAD_S] / gap)) / 0.05;
        cmd_speed = v_line + prm[LP_SPEED_TAU_S] * std::max(-7.0, std::min(7.0, acc));
        cmd_speed = std::max(v_cruise_min, std::min(v_cruise_max, cmd_speed));
      }
      double slew = MAX_SERVO_RATE_RAD_S_CONST * step;
      delta += std::max(-slew, std::min(slew, want - delta));
      v += std::max(-7.0 * step, std::min(7.0 * step, v_line - v));
      double turn = v * std::tan(delta) / lever;
      double turn_max = 1.1 * mu_friction * GRAVITY_G_CONST / std::max(0.35, v);
      turn = std::max(-turn_max, std::min(turn_max, turn));
      double mid = psi + 0.5 * turn * step;
      x -= v * std::sin(mid) * step;
      y += v * std::cos(mid) * step;
      psi += turn * step;
      gone += v * step;
      if (best_line_count < std::min(N + 1, MAX_TRAJ_POINTS)) {
        best_line_x[best_line_count] = x;
        best_line_y[best_line_count] = y;
        best_line_psi[best_line_count] = psi;
        ++best_line_count;
      }
      if (gone > shield_skip_s_m) {
        bool free = gone > prm[LP_COSTMAP_M] ||
                    probe_vehicle_capsule(x, y, psi, shield_bumper_offset_m);
        const double fx = -std::sin(psi), fy = std::cos(psi);
        for (int o = 0; o < n_obs && free; ++o) {
          const double later = (k + 1) * step; // a robot has driven on by then
          double rx = ox[o] + unknown_vx * later - x, ry = oy[o] + unknown_vy * later - y;
          double along = std::max(-0.09, std::min(0.09, rx * fx + ry * fy));
          free = std::hypot(rx - along * fx, ry - along * fy) > prm[LP_CLEAR_M];
        }
        hits = free ? 0 : hits + 1;
        if (hits >= 2)
          return -1;
      }
      if ((gone > need_s && best_line_count > N) || i >= n - 3)
        break;
    }
    if (best_line_count < 8)
      return 0;
    double safe_steer = cmd_steer, safe_speed = cmd_speed;
    run_shield_rollout_and_cascade(safe_steer, safe_speed, at(lx, 20.0), std::max(0.0, v0),
                                   delta_0, true, best_line_x[2], best_line_y[2],
                                   best_line_psi[2], std::max(0.0, v0), cmd_steer, x0,
                                   y0, psi0);
    if (shield_active)
      return -2;
    has_solution = false; // the next plan() starts fresh
    *out_steer = cmd_steer;
    *out_speed = cmd_speed;
    return 1;
  }
};

// ==============================================================================
// C-ABI EXPORTS FOR PYTHON CTYPES
// ==============================================================================
extern "C" {

SL_MPC_API void *sl_mpc_create(void *costmap_handle, CostmapProbeFn probe_fn,
                               int horizon_N, double dt, double q_progress,
                               double q_cte, double q_heading, double r_steer,
                               double r_accel, double r_steer_rate,
                               double mu_friction, double v_corner_factor,
                               double v_cruise_max, double v_cruise_min) {
  return new CurvilinearSLMPCNative(
      costmap_handle, probe_fn, horizon_N, dt, q_progress, q_cte, q_heading,
      r_steer, r_accel, r_steer_rate, mu_friction, v_corner_factor,
      v_cruise_max, v_cruise_min);
}

SL_MPC_API void sl_mpc_destroy(void *handle) {
  if (handle) {
    delete static_cast<CurvilinearSLMPCNative *>(handle);
  }
}

SL_MPC_API void sl_mpc_set_costmap(void *handle, void *cm_handle,
                                   CostmapProbeFn probe_fn) {
  if (handle) {
    auto *planner = static_cast<CurvilinearSLMPCNative *>(handle);
    planner->costmap_handle = cm_handle;
    planner->costmap_probe_func = probe_fn;
  }
}

SL_MPC_API void sl_mpc_set_mu(void *handle, double mu) {
  if (handle) {
    auto *planner = static_cast<CurvilinearSLMPCNative *>(handle);
    double clamped_mu = std::max(0.20, std::min(1.50, mu));
    planner->mu_friction = clamped_mu;
    double mu_ratio =
        std::max(0.20, clamped_mu / std::max(0.20, planner->base_mu_friction));
    planner->v_cruise_min = std::max(
        0.45,
        std::min(planner->v_cruise_max,
                 planner->base_v_cruise_min * std::sqrt(mu_ratio)));
  }
}

SL_MPC_API double sl_mpc_get_mu(void *handle) {
  if (!handle)
    return 0.0;
  return static_cast<CurvilinearSLMPCNative *>(handle)->mu_friction;
}

SL_MPC_API double sl_mpc_get_v_cruise_min(void *handle) {
  if (!handle)
    return 0.0;
  return static_cast<CurvilinearSLMPCNative *>(handle)->v_cruise_min;
}

SL_MPC_API void sl_mpc_set_center_bias(void *handle, double center_bias) {
  if (handle) {
    auto *planner = static_cast<CurvilinearSLMPCNative *>(handle);
    planner->center_bias = std::max(0.0, std::min(1.0, center_bias));
  }
}

SL_MPC_API void sl_mpc_set_racing_params(
    void *handle, double track_width_cap_m, double corner_outer_bias,
    double inner_corner_margin_m, double blind_turn_kappa,
    double brake_decel_scale, double narrow_corridor_v_gain,
    int use_corridor_flow) {
  if (handle) {
    auto *planner = static_cast<CurvilinearSLMPCNative *>(handle);
    planner->track_width_cap_m = std::max(0.0, track_width_cap_m);
    planner->corner_outer_bias =
        std::max(0.0, std::min(1.0, corner_outer_bias));
    planner->inner_corner_margin_m =
        std::max(0.0, std::min(0.25, inner_corner_margin_m));
    planner->blind_turn_kappa =
        std::max(0.0, std::min(3.0, blind_turn_kappa));
    planner->brake_decel_scale =
        std::max(0.4, std::min(1.5, brake_decel_scale));
    planner->narrow_corridor_v_gain =
        std::max(0.0, std::min(1.0, narrow_corridor_v_gain));
    planner->use_corridor_flow = (use_corridor_flow != 0);
  }
}

SL_MPC_API void sl_mpc_set_context(void *handle, double pitch_rad,
                                   int has_opposite_gap) {
  if (handle) {
    auto *planner = static_cast<CurvilinearSLMPCNative *>(handle);
    planner->pitch_rad = std::max(-0.6, std::min(0.6, pitch_rad));
    planner->has_opposite_gap = (has_opposite_gap != 0);
  }
}

SL_MPC_API void sl_mpc_reset(void *handle) {
  if (handle) {
    auto *planner = static_cast<CurvilinearSLMPCNative *>(handle);
    planner->has_solution = false;
    planner->shield_active = false;
    planner->shield_chosen_id = -1;
    planner->shield_severity = 0;
    planner->best_line_count = 0;
  }
}

SL_MPC_API void sl_mpc_set_max_iter(void *handle, int max_iter) {
  if (handle) {
    auto *planner = static_cast<CurvilinearSLMPCNative *>(handle);
    planner->max_iterations = max_iter;
  }
}

SL_MPC_API int sl_mpc_plan(void *handle, double xg, double yg, double theta_g,
                           double aperture_width, double v_current,
                           double steer_current, double yaw_rate_current,
                           double *out_cmd_steer_rad, double *out_cmd_speed_mps,
                           double *out_best_cost, int *out_osqp_iters,
                           int *out_status_code) {
  if (!handle)
    return 0;
  auto *planner = static_cast<CurvilinearSLMPCNative *>(handle);
  return planner->plan(xg, yg, theta_g, aperture_width, v_current,
                       steer_current, yaw_rate_current, out_cmd_steer_rad,
                       out_cmd_speed_mps, out_best_cost, out_osqp_iters,
                       out_status_code, 0.0, 0.0, 0.0);
}

SL_MPC_API int
sl_mpc_plan_projected(void *handle, double xg, double yg, double theta_g,
                      double aperture_width, double v_current,
                      double steer_current, double yaw_rate_current, double x0,
                      double y0, double psi0, double *out_cmd_steer_rad,
                      double *out_cmd_speed_mps, double *out_best_cost,
                      int *out_osqp_iters, int *out_status_code) {
  if (!handle)
    return 0;
  auto *planner = static_cast<CurvilinearSLMPCNative *>(handle);
  return planner->plan(xg, yg, theta_g, aperture_width, v_current,
                       steer_current, yaw_rate_current, out_cmd_steer_rad,
                       out_cmd_speed_mps, out_best_cost, out_osqp_iters,
                       out_status_code, x0, y0, psi0);
}

SL_MPC_API void sl_mpc_set_guide(void *handle, int n, const double *x,
                                 const double *y, const double *kappa,
                                 const double *v, const double *params) {
  if (handle)
    static_cast<CurvilinearSLMPCNative *>(handle)->set_guide(n, x, y, kappa, v, params);
}

SL_MPC_API void sl_mpc_set_unknown_velocity(void *handle, double vx, double vy) {
  if (handle) {
    auto *planner = static_cast<CurvilinearSLMPCNative *>(handle);
    planner->unknown_vx = vx;
    planner->unknown_vy = vy;
  }
}

SL_MPC_API int sl_mpc_follow_line(void *handle, int n, const double *lx,
                                  const double *ly, const double *lk,
                                  const double *lv, double v_current,
                                  double steer_current, double x0, double y0,
                                  double psi0, int n_obs, const double *ox,
                                  const double *oy, const double *params,
                                  double *out_steer, double *out_speed) {
  if (!handle)
    return 0;
  return static_cast<CurvilinearSLMPCNative *>(handle)->follow_line(
      n, lx, ly, lk, lv, v_current, steer_current, x0, y0, psi0, n_obs, ox, oy, params,
      out_steer, out_speed);
}

SL_MPC_API int sl_mpc_get_best_line(void *handle, double *out_xs,
                                    double *out_ys, int max_points) {
  if (!handle)
    return 0;
  auto *planner = static_cast<CurvilinearSLMPCNative *>(handle);
  int count = std::min(max_points, planner->best_line_count);
  for (int i = 0; i < count; ++i) {
    out_xs[i] = planner->best_line_x[i];
    out_ys[i] = planner->best_line_y[i];
  }
  return count;
}

SL_MPC_API int sl_mpc_get_guide_line(void *handle, double *out_xs,
                                     double *out_ys, int max_points) {
  if (!handle)
    return 0;
  auto *planner = static_cast<CurvilinearSLMPCNative *>(handle);
  int count = std::min(max_points, planner->guide_line_count);
  for (int i = 0; i < count; ++i) {
    out_xs[i] = planner->guide_line_x[i];
    out_ys[i] = planner->guide_line_y[i];
  }
  return count;
}

SL_MPC_API int sl_mpc_get_corridor(void *handle, double *out_left_xs,
                                   double *out_left_ys, double *out_right_xs,
                                   double *out_right_ys, int max_points) {
  if (!handle)
    return 0;
  auto *planner = static_cast<CurvilinearSLMPCNative *>(handle);
  int count = std::min(max_points, planner->corridor_count);
  for (int i = 0; i < count; ++i) {
    out_left_xs[i] = planner->corridor_left_x[i];
    out_left_ys[i] = planner->corridor_left_y[i];
    out_right_xs[i] = planner->corridor_right_x[i];
    out_right_ys[i] = planner->corridor_right_y[i];
  }
  return count;
}

SL_MPC_API int sl_mpc_get_shield_branches(
    void *handle, double *out_k1_l_xs, double *out_k1_l_ys, int *out_k1_l_cnt,
    int *out_k1_l_safe, double *out_k1_r_xs, double *out_k1_r_ys,
    int *out_k1_r_cnt, int *out_k1_r_safe, double *out_k2_l_xs,
    double *out_k2_l_ys, int *out_k2_l_cnt, int *out_k2_l_safe,
    double *out_k2_r_xs, double *out_k2_r_ys, int *out_k2_r_cnt,
    int *out_k2_r_safe, double *out_str_xs, double *out_str_ys,
    int *out_str_cnt, int *out_str_safe, double *out_str_zero_xs,
    double *out_str_zero_ys, int *out_str_zero_cnt, int *out_str_zero_safe,
    int *out_active, int *out_chosen_id) {
  if (!handle)
    return 0;
  auto *planner = static_cast<CurvilinearSLMPCNative *>(handle);

  // K1 Left
  if (out_k1_l_xs && out_k1_l_ys && out_k1_l_cnt) {
    *out_k1_l_cnt = std::min(MAX_TRAJ_POINTS, planner->shield_k1_l_cnt);
    for (int i = 0; i < *out_k1_l_cnt; ++i) {
      out_k1_l_xs[i] = planner->shield_k1_l_x[i];
      out_k1_l_ys[i] = planner->shield_k1_l_y[i];
    }
  }
  if (out_k1_l_safe)
    *out_k1_l_safe = planner->shield_k1_l_safe ? 1 : 0;

  // K1 Right
  if (out_k1_r_xs && out_k1_r_ys && out_k1_r_cnt) {
    *out_k1_r_cnt = std::min(MAX_TRAJ_POINTS, planner->shield_k1_r_cnt);
    for (int i = 0; i < *out_k1_r_cnt; ++i) {
      out_k1_r_xs[i] = planner->shield_k1_r_x[i];
      out_k1_r_ys[i] = planner->shield_k1_r_y[i];
    }
  }
  if (out_k1_r_safe)
    *out_k1_r_safe = planner->shield_k1_r_safe ? 1 : 0;

  // K2 Left
  if (out_k2_l_xs && out_k2_l_ys && out_k2_l_cnt) {
    *out_k2_l_cnt = std::min(MAX_TRAJ_POINTS, planner->shield_k2_l_cnt);
    for (int i = 0; i < *out_k2_l_cnt; ++i) {
      out_k2_l_xs[i] = planner->shield_k2_l_x[i];
      out_k2_l_ys[i] = planner->shield_k2_l_y[i];
    }
  }
  if (out_k2_l_safe)
    *out_k2_l_safe = planner->shield_k2_l_safe ? 1 : 0;

  // K2 Right
  if (out_k2_r_xs && out_k2_r_ys && out_k2_r_cnt) {
    *out_k2_r_cnt = std::min(MAX_TRAJ_POINTS, planner->shield_k2_r_cnt);
    for (int i = 0; i < *out_k2_r_cnt; ++i) {
      out_k2_r_xs[i] = planner->shield_k2_r_x[i];
      out_k2_r_ys[i] = planner->shield_k2_r_y[i];
    }
  }
  if (out_k2_r_safe)
    *out_k2_r_safe = planner->shield_k2_r_safe ? 1 : 0;

  // Straight (MPC course probe)
  if (out_str_xs && out_str_ys && out_str_cnt) {
    *out_str_cnt = std::min(MAX_TRAJ_POINTS, planner->shield_straight_cnt);
    for (int i = 0; i < *out_str_cnt; ++i) {
      out_str_xs[i] = planner->shield_straight_x[i];
      out_str_ys[i] = planner->shield_straight_y[i];
    }
  }
  if (out_str_safe)
    *out_str_safe = planner->shield_straight_safe ? 1 : 0;

  // Straight Zero (0-steering straight rollout)
  if (out_str_zero_xs && out_str_zero_ys && out_str_zero_cnt) {
    *out_str_zero_cnt =
        std::min(MAX_TRAJ_POINTS, planner->shield_straight_zero_cnt);
    for (int i = 0; i < *out_str_zero_cnt; ++i) {
      out_str_zero_xs[i] = planner->shield_straight_zero_x[i];
      out_str_zero_ys[i] = planner->shield_straight_zero_y[i];
    }
  }
  if (out_str_zero_safe)
    *out_str_zero_safe = planner->shield_straight_zero_safe ? 1 : 0;

  if (out_active)
    *out_active = planner->shield_active ? 1 : 0;
  if (out_chosen_id)
    *out_chosen_id = planner->shield_chosen_id;

  return planner->shield_active ? 1 : 0;
}

SL_MPC_API void sl_mpc_set_advanced_params(void *handle, int fix_yaw_sign,
                                           double v_nom_min) {
  if (!handle)
    return;
  auto *planner = static_cast<CurvilinearSLMPCNative *>(handle);
  planner->fix_yaw_sign = (fix_yaw_sign != 0);
  planner->v_nom_min = std::max(0.80, std::min(3.50, v_nom_min));
}

SL_MPC_API void sl_mpc_set_track_flow(void *handle, double confidence,
                                      double kappa_near, double kappa_mid,
                                      double approach_setup,
                                      double exit_straightness,
                                      double v_limit_mps) {
  if (!handle)
    return;
  auto *planner = static_cast<CurvilinearSLMPCNative *>(handle);
  planner->flow_confidence = std::max(0.0, std::min(1.0, confidence));
  planner->flow_kappa_near = std::max(-4.0, std::min(4.0, kappa_near));
  planner->flow_kappa_mid = std::max(-4.0, std::min(4.0, kappa_mid));
  planner->flow_approach_setup = std::max(-1.0, std::min(1.0, approach_setup));
  planner->flow_exit_straightness =
      std::max(0.0, std::min(1.0, exit_straightness));
  planner->flow_v_limit_mps = std::max(0.5, std::min(10.0, v_limit_mps));
}

SL_MPC_API void sl_mpc_set_track_flow_params(void *handle,
                                             double outer_setup_bias,
                                             double apex_bias,
                                             double speed_blend,
                                             double exit_boost,
                                             double tangent_gain,
                                             double known_grip_boost) {
  if (!handle)
    return;
  auto *planner = static_cast<CurvilinearSLMPCNative *>(handle);
  planner->flow_outer_setup_bias =
      std::max(0.0, std::min(1.0, outer_setup_bias));
  planner->flow_apex_bias = std::max(0.0, std::min(1.0, apex_bias));
  planner->flow_speed_blend = std::max(0.0, std::min(1.0, speed_blend));
  planner->flow_exit_boost = std::max(0.0, std::min(0.60, exit_boost));
  planner->flow_tangent_gain = std::max(0.0, std::min(0.80, tangent_gain));
  planner->flow_known_grip_boost =
      std::max(0.0, std::min(0.50, known_grip_boost));
}

SL_MPC_API int sl_mpc_get_shield_active(void *handle) {
  if (!handle)
    return 0;
  auto *planner = static_cast<CurvilinearSLMPCNative *>(handle);
  return planner->shield_active ? 1 : 0;
}

SL_MPC_API int sl_mpc_get_shield_severity(void *handle) {
  if (!handle)
    return 0;
  auto *planner = static_cast<CurvilinearSLMPCNative *>(handle);
  return planner->shield_severity;
}

SL_MPC_API void sl_mpc_set_shield_params(
    void *handle, int shield_mode, double check_horizon_s,
    double speed_horizon_gain, double evade_horizon_s, double skip_s_m,
    double mid_steer_frac, double brake_scale, double min_escape_frac,
    double bumper_offset_m, double max_check_dist_m, double rev_dist_m) {
  if (!handle)
    return;
  auto *planner = static_cast<CurvilinearSLMPCNative *>(handle);
  planner->shield_mode = std::max(0, std::min(2, shield_mode));
  planner->shield_check_horizon_s =
      std::max(0.08, std::min(0.45, check_horizon_s));
  planner->shield_speed_horizon_gain =
      std::max(0.0, std::min(0.12, speed_horizon_gain));
  planner->shield_evade_horizon_s =
      std::max(0.08, std::min(0.35, evade_horizon_s));
  planner->shield_skip_s_m = std::max(0.0, std::min(0.15, skip_s_m));
  planner->shield_mid_steer_frac =
      std::max(0.20, std::min(0.85, mid_steer_frac));
  planner->shield_brake_scale = std::max(0.35, std::min(1.00, brake_scale));
  planner->shield_min_escape_frac =
      std::max(0.25, std::min(1.01, min_escape_frac));
  planner->shield_bumper_offset_m =
      std::max(0.02, std::min(0.10, bumper_offset_m));
  planner->shield_max_check_dist_m =
      std::max(0.25, std::min(1.20, max_check_dist_m));
  planner->shield_rev_dist_m = std::max(0.12, std::min(0.45, rev_dist_m));
}

} // extern "C"

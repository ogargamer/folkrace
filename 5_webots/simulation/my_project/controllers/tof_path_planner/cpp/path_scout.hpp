#pragma once
// ==============================================================================
// PATH SCOUT: ONE CONTINUOUS DRIVING TARGET
// Scores curves the car can drive from its present speed and steering, and returns
// the end point of the best one. There is no primary/challenger pair to switch
// between: every term is continuous, and staying close to the last planned path is a
// weight (W_PATH), not a rule.
//
//  1. Free depth and a score for every 2 deg of world heading.
//  2. Steering curves (one curvature now, one later), scored on that field plus
//     length, grip and distance from the last planned path.
//  3. The target heading is the centre of the winning peak.
//
// Body frame: +x right, +y forward, bearing > 0 = right. World yaw > 0 = left.
// ==============================================================================
#include <algorithm>
#include <cmath>
#include <cstdint>

// Same order as PATH_SCOUT_PARAMS in brain/planner_config.py
enum PathScoutParam {
  PS_W_DEPTH,
  PS_DEPTH_EXP,
  PS_DEPTH_THRESH_M,
  PS_W_OPEN,
  PS_OPEN_AT_M,
  PS_W_SIDE,
  PS_W_CENTER,
  PS_W_STRAIGHT,
  PS_W_STEER,
  PS_MEMORY_S,
  PS_W_HOLD,
  PS_PEAK_WIDTH,
  PS_W_LENGTH,
  PS_W_GRIP,
  PS_W_PATH,
  PS_BLOCK_WIDTH_M,
  PS_BLOCK_PENALTY,
  PS_BLOCK_EXP,
  PS_COUNT
};

struct PathScoutGrid {
  const uint8_t *hazard;
  const uint8_t *blind; // null when every sensor is alive
  int width, height;
  float x_min, y_min, res;
};

struct PathScoutInput {
  float anchor_x, anchor_y, anchor_yaw; // where the new command takes effect (body frame)
  float pose_x, pose_y, pose_yaw;       // odometry
  float speed, steer, mu, dt;
  float side_balance; // > 0: more room on the left
  float flow_bias;    // > 0: track flow expects a left turn
  float wheelbase, max_steer;
};

struct PathScoutTarget {
  float x, y, aperture;
  bool clear;
};

class PathScout {
public:
  float params[PS_COUNT] = {0.0f};

  void reset() {
    std::fill(seen, seen + BINS, false);
    has_target = false;
    has_path = false;
    depth_ref = MAX_RANGE_M;
  }

  // The planner drove another target than the one returned last
  void set_target(float x, float y, float px, float py, float pyaw) {
    to_world(x, y, px, py, pyaw, target_wx, target_wy);
    has_target = true;
    has_path = false;
  }

  // Writes the target, and the best one at least 24 deg away as an emergency
  // alternative. Returns how many were found.
  int plan(const PathScoutGrid &g, const PathScoutInput &in,
           PathScoutTarget out[2]) {
    if (!std::isfinite(in.anchor_x + in.anchor_y + in.anchor_yaw + in.pose_x +
                       in.pose_y + in.pose_yaw + in.speed + in.steer + in.mu))
      return 0;
    measure_depth(g, in);
    int best = score_headings(g, in);
    if (best < 0)
      return 0;
    float bearing_peak = score_paths(in, best);

    // Centre of the peak: one noisy ray cannot move the target far
    float peak_w = params[PS_PEAK_WIDTH];
    if (peak_w > 1e-4f) {
      float sum_w = 0.0f, sum_o = 0.0f;
      for (int o = -7; o <= 7; ++o) {
        int k = wrap_bin(best + o);
        if (total[k] < -1e8f || depth[k] < 0.8f * depth[best])
          continue;
        float w = std::exp(std::min(0.0f, (total[k] - total[best]) / peak_w));
        sum_w += w;
        sum_o += w * static_cast<float>(o);
      }
      if (sum_w > 0.0f)
        bearing_peak = wrap(bearing[best] - (sum_o / sum_w) * BIN_RAD);
    }
    bool hit = false, blind = false;
    float len = cast(g, in, bearing_peak, hit, blind);
    if (len < 0.7f * depth[best]) {
      bearing_peak = bearing[best];
      len = cast(g, in, bearing_peak, hit, blind);
    }
    out[0] = make_target(in, bearing_peak, len, !hit && !blind);
    to_world(out[0].x, out[0].y, in.pose_x, in.pose_y, in.pose_yaw, target_wx,
             target_wy);
    has_target = true;

    int alt = -1;
    for (int k = 0; k < BINS; ++k) {
      if (total[k] > -1e8f &&
          std::fabs(wrap(bearing[k] - bearing_peak)) >= MIN_ALT_SEP_RAD &&
          (alt < 0 || total[k] > total[alt]))
        alt = k;
    }
    if (alt < 0)
      return 1;
    len = cast(g, in, bearing[alt], hit, blind);
    out[1] = make_target(in, bearing[alt], len, !hit && !blind);
    return 2;
  }

private:
  static constexpr float PI_F = 3.14159265f;
  static constexpr int BINS = 180;
  static constexpr float BIN_RAD = 2.0f * PI_F / BINS;
  static constexpr float HALF_FOV_RAD = 84.0f * PI_F / 180.0f;
  static constexpr float MIN_ALT_SEP_RAD = 24.0f * PI_F / 180.0f;
  static constexpr float HOLD_SIGMA_RAD = 15.0f * PI_F / 180.0f;
  static constexpr float MAX_RANGE_M = 2.30f;
  static constexpr float OPEN_SOFTNESS_M = 0.10f;
  static constexpr float WALL_BACKOFF_M = 0.06f;
  static constexpr float BLIND_PROBE_M = 0.25f; // how far a ray may enter unseen space
  static constexpr float SELF_RADIUS_M = 0.13f; // inflated walls beside the car do not block
  static constexpr float MIN_DEPTH_M = 0.20f;
  static constexpr float W_STEER_NEAR = 0.20f; // steering term while something is close ahead
  static constexpr float GRAVITY = 9.81f;
  static constexpr int PATH_STEPS = 40;
  static constexpr float PATH_DS_M = 0.045f;
  static constexpr float PATH_SWITCH_M = 0.55f; // the second curvature starts here
  static constexpr int PATH_PTS = PATH_STEPS / 5;

  float field[BINS] = {0.0f};
  bool seen[BINS] = {false};
  float depth[BINS], rel[BINS], bearing[BINS], total[BINS];
  bool visible[BINS];
  bool has_target = false, has_path = false;
  float target_wx = 0.0f, target_wy = 0.0f;
  float path_wx[PATH_PTS], path_wy[PATH_PTS];
  float depth_ref = MAX_RANGE_M; // recent maximum depth, normalizes the depth term

  static float wrap(float a) {
    while (a > PI_F)
      a -= 2.0f * PI_F;
    while (a < -PI_F)
      a += 2.0f * PI_F;
    return a;
  }
  static int wrap_bin(int k) { return ((k % BINS) + BINS) % BINS; }
  static int bin_of(const PathScoutInput &in, float b) {
    return wrap_bin(static_cast<int>(std::lround(wrap(in.pose_yaw - b) / BIN_RAD)));
  }
  static void to_world(float x, float y, float px, float py, float pyaw,
                       float &wx, float &wy) {
    wx = px + x * std::cos(pyaw) - y * std::sin(pyaw);
    wy = py + x * std::sin(pyaw) + y * std::cos(pyaw);
  }
  static PathScoutTarget make_target(const PathScoutInput &in, float b,
                                     float len, bool clear) {
    return {in.anchor_x + len * std::sin(b),
            std::max(0.08f, in.anchor_y + len * std::cos(b)),
            std::min(1.20f, len * 0.30f), clear};
  }

  // Free distance from the anchor along a bearing
  static float cast(const PathScoutGrid &g, const PathScoutInput &in, float b,
                    bool &hit, bool &blind) {
    hit = false;
    blind = false;
    const float ds = std::max(g.res * 0.8f, 0.012f), inv = 1.0f / g.res;
    const float ux = std::sin(b), uy = std::cos(b);
    const int n = static_cast<int>(MAX_RANGE_M / ds);
    float blind_end = 1e9f;
    for (int i = 3; i <= n; ++i) {
      float r = i * ds;
      float cf = (in.anchor_x + r * ux - g.x_min) * inv;
      float rf = (in.anchor_y + r * uy - g.y_min) * inv;
      if (cf < -0.5f || rf < -0.5f)
        return r - ds;
      int col = static_cast<int>(cf + 0.5f), row = static_cast<int>(rf + 0.5f);
      if (col >= g.width || row >= g.height)
        return r - ds;
      int cell = row * g.width + col;
      if (r > SELF_RADIUS_M && g.hazard[cell]) {
        hit = true;
        return std::max(0.05f, r - ds - WALL_BACKOFF_M);
      }
      if (g.blind && g.blind[cell]) {
        if (!blind) {
          blind = true;
          blind_end = r + BLIND_PROBE_M;
        }
        if (r >= blind_end)
          return r;
      }
    }
    return MAX_RANGE_M;
  }

  void measure_depth(const PathScoutGrid &g, const PathScoutInput &in) {
    float max_depth = 0.10f;
    for (int k = 0; k < BINS; ++k) {
      float psi = k * BIN_RAD;
      rel[k] = wrap(in.pose_yaw + in.anchor_yaw - psi);
      bearing[k] = wrap(in.pose_yaw - psi);
      visible[k] = std::fabs(rel[k]) < HALF_FOV_RAD;
      depth[k] = 0.0f;
      if (visible[k]) {
        bool hit, blind;
        depth[k] = cast(g, in, bearing[k], hit, blind);
        max_depth = std::max(max_depth, depth[k]);
      }
    }
    float a = max_depth > depth_ref ? 1.0f : 1.0f - std::exp(-in.dt / 0.05f);
    depth_ref += a * (max_depth - depth_ref);
  }

  int score_headings(const PathScoutGrid &g, const PathScoutInput &in) {
    const float *p = params;
    const float norm = std::max(0.30f, depth_ref);
    bool hit, blind;
    float ahead = cast(g, in, -in.anchor_yaw, hit, blind);
    float block_pen = 0.0f, block_half = 0.0f;
    if (ahead < MAX_RANGE_M) {
      block_half = std::atan2(p[PS_BLOCK_WIDTH_M] * 0.5f, std::max(ahead, 0.05f));
      block_pen = p[PS_BLOCK_PENALTY] * (MAX_RANGE_M - ahead) / MAX_RANGE_M;
    }
    const float w_steer = (std::fabs(in.steer) > 0.08f && ahead >= 1.0f)
                              ? p[PS_W_STEER] : W_STEER_NEAR;

    // Bearing of the target driven so far, moved along with the car
    bool hold = has_target && p[PS_W_HOLD] > 0.0f;
    float hold_b = 0.0f;
    if (hold) {
      float dx = target_wx - in.pose_x, dy = target_wy - in.pose_y;
      float c = std::cos(in.pose_yaw), s = std::sin(in.pose_yaw);
      float bx = dx * c + dy * s - in.anchor_x;
      float by = -dx * s + dy * c - in.anchor_y;
      hold = std::hypot(bx, by) >= 0.25f;
      hold_b = std::atan2(bx, by);
    }

    const float alpha = p[PS_MEMORY_S] <= 1e-4f
                            ? 1.0f : 1.0f - std::exp(-in.dt / p[PS_MEMORY_S]);
    int best = -1;
    for (int k = 0; k < BINS; ++k) {
      total[k] = -1e9f;
      if (!visible[k]) {
        seen[k] = false;
        continue;
      }
      float d = depth[k];
      float depth_term = d / norm;
      if (d > p[PS_DEPTH_THRESH_M])
        depth_term *= std::exp(p[PS_DEPTH_EXP] * (d - p[PS_DEPTH_THRESH_M]));

      // Free angle on both sides -> distance from the nearer edge of the opening
      float d_edge = std::max(0.20f, d * 0.85f);
      int nl = 1, nr = 1;
      while (nl <= 15 && visible[wrap_bin(k + nl)] && depth[wrap_bin(k + nl)] >= d_edge)
        ++nl;
      while (nr <= 15 && visible[wrap_bin(k - nr)] && depth[wrap_bin(k - nr)] >= d_edge)
        ++nr;
      float margin = std::min(0.50f, d * static_cast<float>(std::min(nl, nr) - 1) * BIN_RAD);

      float sc = p[PS_W_DEPTH] * depth_term +
                 p[PS_W_OPEN] / (1.0f + std::exp(-(d - p[PS_OPEN_AT_M]) / OPEN_SOFTNESS_M)) +
                 (p[PS_W_SIDE] * in.side_balance + in.flow_bias) * -std::sin(rel[k]) +
                 p[PS_W_CENTER] * margin / 0.50f -
                 p[PS_W_STRAIGHT] * std::fabs(rel[k]) -
                 w_steer * std::fabs(rel[k] + in.steer);
      if (block_pen > 0.0f && std::fabs(rel[k]) < block_half)
        sc -= block_pen * std::exp(p[PS_BLOCK_EXP] * (1.0f - std::fabs(rel[k]) / block_half));

      if (!seen[k] || alpha >= 1.0f) {
        field[k] = sc;
        seen[k] = true;
      } else { // a heading that closes counts twice as fast as one that opens
        field[k] += (sc < field[k] ? std::min(1.0f, 2.0f * alpha) : alpha) * (sc - field[k]);
      }
      if (d < MIN_DEPTH_M)
        continue;
      total[k] = field[k];
      if (hold) {
        float e = wrap(bearing[k] - hold_b) / HOLD_SIGMA_RAD;
        total[k] += p[PS_W_HOLD] * std::exp(-0.5f * e * e);
      }
      if (best < 0 || total[k] > total[best])
        best = k;
    }
    return best;
  }

  // One curve while it is being followed. Positions are relative to the anchor.
  struct Curve {
    float x = 0.0f, y = 0.0f, sin_h = 0.0f, cos_h = 1.0f, turned = 0.0f, kap = 0.0f;
    float end_x = 0.0f, end_y = 0.0f, length = 0.0f, overload = 0.0f, off_path = 0.0f;
    float pts[PATH_PTS][2];
    int n_pts = 0;
    bool blocked = false;
  };

  // Good to about 1e-6 rad, far below the width of a bin
  static float fast_atan2(float y, float x) {
    float ax = std::fabs(x), ay = std::fabs(y);
    float t = std::min(ax, ay) / std::max(std::max(ax, ay), 1e-12f), q = t * t;
    float a = t * (0.99999612f + q * (-0.33317333f + q * (0.19807817f + q * (-0.13233341f +
              q * (0.07962316f + q * (-0.03360500f + q * 0.00681247f))))));
    if (ay > ax)
      a = 0.5f * PI_F - a;
    if (x < 0.0f)
      a = PI_F - a;
    return y < 0.0f ? -a : a;
  }

  // Returns the bearing of the winning curve's end point and moves `best` to its bin
  float score_paths(const PathScoutInput &in, int &best) {
    const float *p = params;
    const float k_max = std::tan(in.max_steer) / in.wheelbase;
    const float k_grip = std::min(k_max, 1.15f * in.mu * GRAVITY / std::max(0.60f, in.speed * in.speed));
    const float k_first = std::max(k_grip, k_max * 0.45f), k_second = k_max * 0.45f;
    const float k_step = 2.10f; // curvature the servo can change per path step
    const float yaw = wrap(in.pose_yaw), v2_mu_g = in.speed * in.speed / (in.mu * GRAVITY);
    const bool use_grip = p[PS_W_GRIP] > 0.0f;
    const int first_steps = static_cast<int>(PATH_SWITCH_M / PATH_DS_M);

    float last_path[PATH_PTS][2]; // seen from the anchor
    if (has_path) {
      const float cy = std::cos(in.pose_yaw), sy = std::sin(in.pose_yaw);
      for (int a = 0; a < PATH_PTS; ++a) {
        float dx = path_wx[a] - in.pose_x, dy = path_wy[a] - in.pose_y;
        last_path[a][0] = dx * cy + dy * sy - in.anchor_x;
        last_path[a][1] = -dx * sy + dy * cy - in.anchor_y;
      }
    }

    // Follows a curve over steps from..to, until a wall or too sharp a turn ends it
    auto follow = [&](Curve &c, float want, int from, int to) {
      for (int q = from; q <= to && !c.blocked; ++q) {
        c.kap += std::max(-k_step, std::min(k_step, want - c.kap));
        const float d = c.kap * PATH_DS_M, d2 = d * d;
        c.turned += d;
        if (std::fabs(c.turned) > 1.75f) {
          c.blocked = true;
          break;
        }
        // Turn the heading by the small angle d (series, no trigonometry)
        const float sd = d * (1.0f - d2 / 6.0f * (1.0f - d2 / 20.0f));
        const float cd = 1.0f - d2 * 0.5f * (1.0f - d2 / 12.0f);
        const float sh = c.sin_h * cd - c.cos_h * sd;
        c.cos_h = c.cos_h * cd + c.sin_h * sd;
        c.sin_h = sh;
        c.x += c.sin_h * PATH_DS_M;
        c.y += c.cos_h * PATH_DS_M;

        int k = static_cast<int>(std::floor((yaw - fast_atan2(c.x, c.y)) / BIN_RAD + 0.5f));
        k += k < 0 ? BINS : (k >= BINS ? -BINS : 0);
        if (c.x * c.x + c.y * c.y > depth[k] * depth[k]) { // depth is 0 outside the view
          c.blocked = true;
          break;
        }
        c.end_x = c.x;
        c.end_y = c.y;
        c.length = q * PATH_DS_M;
        if (use_grip)
          c.overload += std::max(0.0f, v2_mu_g * std::fabs(c.kap) - 1.0f) * std::exp(-c.length / 0.50f);
        if (q % 5 == 0) {
          c.pts[c.n_pts][0] = c.x;
          c.pts[c.n_pts][1] = c.y;
          ++c.n_pts;
          if (has_path) {
            float near2 = 1e9f;
            for (int a = 0; a < PATH_PTS; ++a) {
              float dx = c.x - last_path[a][0], dy = c.y - last_path[a][1];
              near2 = std::min(near2, dx * dx + dy * dy);
            }
            c.off_path += std::min(1.0f, std::sqrt(near2) / 0.40f);
          }
        }
      }
    };

    float best_score = -1e9f, best_bearing = bearing[best];
    Curve winner;
    bool found = false;
    for (int i = -6; i <= 6; ++i) {
      float u = i / 6.0f;
      Curve first; // shared by every curve that starts this way
      first.kap = std::tan(in.steer) / in.wheelbase;
      first.sin_h = -std::sin(in.anchor_yaw);
      first.cos_h = std::cos(in.anchor_yaw);
      follow(first, std::copysign(u * u, u) * k_first, 1, first_steps);
      // Blocked already: all second halves are the same curve
      for (int j = first.blocked ? 5 : -5; j <= 5; ++j) {
        float z = j / 5.0f;
        Curve c = first;
        follow(c, std::copysign(z * z, z) * k_second, first_steps + 1, PATH_STEPS);
        if (c.length < 0.20f)
          continue;
        float end_b = std::atan2(c.end_x, c.end_y);
        int k = bin_of(in, end_b);
        if (total[k] < -1e8f)
          continue;
        float sc = total[k] + p[PS_W_LENGTH] * c.length / (PATH_STEPS * PATH_DS_M) -
                   p[PS_W_GRIP] * c.overload / 8.0f -
                   (has_path && c.n_pts > 0 ? p[PS_W_PATH] * c.off_path / c.n_pts : 0.0f);
        if (sc > best_score) {
          best_score = sc;
          best_bearing = end_b;
          best = k;
          found = true;
          winner = c;
        }
      }
    }
    has_path = found;
    for (int a = 0; found && a < PATH_PTS; ++a) {
      int m = std::min(a, winner.n_pts - 1);
      float x = m >= 0 ? winner.pts[m][0] : winner.end_x, y = m >= 0 ? winner.pts[m][1] : winner.end_y;
      to_world(x + in.anchor_x, y + in.anchor_y, in.pose_x, in.pose_y, in.pose_yaw, path_wx[a], path_wy[a]);
    }
    return best_bearing;
  }
};

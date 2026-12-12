#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>

namespace esphome::rv_heading {

inline float wrap_360(float deg) {
  if (!std::isfinite(deg)) return 0.0f;
  float r = std::fmod(deg, 360.0f);
  if (r < 0.0f) r += 360.0f;
  if (r >= 360.0f) r -= 360.0f;
  if (r == 0.0f) r = 0.0f;  // normalize -0.0f
  return r;
}

inline float wrap_180(float deg) {
  if (!std::isfinite(deg)) return 0.0f;
  float r = wrap_360(deg);
  if (r > 180.0f) r -= 360.0f;
  return r;
}

class HeadingEstimator {
 public:
  explicit HeadingEstimator(bool invert_yaw = false)
      : yaw_sign_(invert_yaw ? -1.0f : 1.0f) {}

  void set_invert_yaw(bool invert_yaw) {
    yaw_sign_ = invert_yaw ? -1.0f : 1.0f;
  }

  void on_udp_datagram(const uint8_t *data, size_t len, int64_t now_us) {
    if (data == nullptr || len == 0) return;

    size_t pos = 0;
    while (pos < len) {
      size_t line_end = pos;
      while (line_end < len && data[line_end] != '\n') {
        line_end++;
      }
      size_t next_pos = (line_end < len) ? (line_end + 1) : len;

      while (line_end > pos && data[line_end - 1] == '\r') {
        line_end--;
      }

      if (line_end > pos) {
        process_nmea_line_(reinterpret_cast<const char *>(data + pos), line_end - pos, now_us);
      }

      pos = next_pos;
    }
  }

  void on_imu_sample(float ax, float ay, float az, float gx, float gy, float gz, int64_t now_us) {
    if (!std::isfinite(ax) || !std::isfinite(ay) || !std::isfinite(az) ||
        !std::isfinite(gx) || !std::isfinite(gy) || !std::isfinite(gz)) {
      has_prev_imu_ = false;
      still_since_us_ = 0;
      still_quiet_only_ = true;
      bias_sum_ = 0.0;
      bias_count_ = 0;
      bias_quiet_only_ = true;
      return;
    }

    const float amag = std::sqrt(ax * ax + ay * ay + az * az);
    const float gmag = std::sqrt(gx * gx + gy * gy + gz * gz);
    const float dt = has_prev_imu_ ? static_cast<float>(now_us - last_imu_us_) * 1e-6f : 0.0f;

    if (!g_lp_init_) {
      if (std::fabs(amag - 1.0f) < 0.25f) {
        g_lp_ = {ax, ay, az};
      } else {
        g_lp_ = {0.0f, 0.0f, 1.0f};
      }
      g_lp_init_ = true;
    } else if (has_prev_imu_ && dt > 0.0f && dt <= 0.5f &&
               std::fabs(amag - 1.0f) < 0.08f && gmag < 12.0f) {
      const float alpha_g = 1.0f - std::exp(-dt / 2.5f);
      g_lp_[0] += alpha_g * (ax - g_lp_[0]);
      g_lp_[1] += alpha_g * (ay - g_lp_[1]);
      g_lp_[2] += alpha_g * (az - g_lp_[2]);
    }

    const float g_norm = std::sqrt(g_lp_[0] * g_lp_[0] + g_lp_[1] * g_lp_[1] + g_lp_[2] * g_lp_[2]);
    std::array<float, 3> u{0.0f, 0.0f, 1.0f};
    if (g_norm >= 0.1f) {
      const float inv = 1.0f / g_norm;
      u = {g_lp_[0] * inv, g_lp_[1] * inv, g_lp_[2] * inv};
    }

    const float omega_raw = -yaw_sign_ * (gx * u[0] + gy * u[1] + gz * u[2]);

    if (!has_prev_imu_ || dt <= 0.0f || dt > 0.5f) {
      a_lp_ = {ax, ay, az};
      g_rate_lp_ = {gx, gy, gz};
      accel_jitter_ema_ = 0.0f;
      gyro_jitter_ema_ = 0.0f;
      omega_lp_ = omega_raw;
      omega_prev_raw_ = omega_raw;
      omega_raw_latest_ = omega_raw;
      last_imu_us_ = now_us;
      has_prev_imu_ = true;
      still_since_us_ = 0;
      still_quiet_only_ = true;
      bias_sum_ = 0.0;
      bias_count_ = 0;
      bias_quiet_only_ = true;
      return;
    }

    const float alpha_05 = 1.0f - std::exp(-dt / 0.5f);
    const float alpha_04 = 1.0f - std::exp(-dt / 0.4f);
    const float alpha_08 = 1.0f - std::exp(-dt / 0.8f);

    a_lp_[0] += alpha_05 * (ax - a_lp_[0]);
    a_lp_[1] += alpha_05 * (ay - a_lp_[1]);
    a_lp_[2] += alpha_05 * (az - a_lp_[2]);
    const float a_diff = std::sqrt(
        (ax - a_lp_[0]) * (ax - a_lp_[0]) +
        (ay - a_lp_[1]) * (ay - a_lp_[1]) +
        (az - a_lp_[2]) * (az - a_lp_[2]));
    accel_jitter_ema_ += alpha_04 * (a_diff - accel_jitter_ema_);

    g_rate_lp_[0] += alpha_05 * (gx - g_rate_lp_[0]);
    g_rate_lp_[1] += alpha_05 * (gy - g_rate_lp_[1]);
    g_rate_lp_[2] += alpha_05 * (gz - g_rate_lp_[2]);
    const float g_diff = std::sqrt(
        (gx - g_rate_lp_[0]) * (gx - g_rate_lp_[0]) +
        (gy - g_rate_lp_[1]) * (gy - g_rate_lp_[1]) +
        (gz - g_rate_lp_[2]) * (gz - g_rate_lp_[2]));
    gyro_jitter_ema_ += alpha_04 * (g_diff - gyro_jitter_ema_);

    omega_lp_ += alpha_08 * (omega_raw - omega_lp_);
    omega_raw_latest_ = omega_raw;

    const bool gps_speed_fresh = has_gps_speed_ && (now_us - last_speed_epoch_us_ < 3000000);
    const bool gps_moving = gps_speed_fresh && (last_gps_speed_mps_ >= 0.4f);
    const bool quiet_still = !gps_moving &&
                             (gyro_jitter_ema_ < 0.35f) &&
                             (accel_jitter_ema_ < 0.020f) &&
                             (std::fabs(omega_lp_) < 3.0f);
    const bool gps_still = gps_speed_fresh &&
                           (last_gps_speed_mps_ < 0.25f) &&
                           (gyro_jitter_ema_ < 2.5f) &&
                           (accel_jitter_ema_ < 0.045f) &&
                           (std::fabs(omega_raw - omega_lp_) < 2.0f) &&
                           (std::fabs(omega_lp_) < 3.0f);
    const bool is_still = quiet_still || gps_still;

    if (is_still) {
      if (still_since_us_ == 0) {
        still_since_us_ = now_us;
        still_quiet_only_ = quiet_still;
      } else if (!quiet_still) {
        still_quiet_only_ = false;
      }
    } else {
      still_since_us_ = 0;
      still_quiet_only_ = true;
    }

    if (!bias_initialized_) {
      if (is_still) {
        bias_sum_ += static_cast<double>(omega_raw);
        bias_count_++;
        if (!quiet_still) {
          bias_quiet_only_ = false;
        }
        if (still_since_us_ > 0 &&
            ((bias_quiet_only_ && (now_us - still_since_us_ >= 2000000) && bias_count_ >= 20) ||
             ((now_us - still_since_us_ >= 3500000) && bias_count_ >= 35))) {
          b_yaw_ = static_cast<float>(bias_sum_ / static_cast<double>(bias_count_));
          bias_initialized_ = true;
          turn_2s_ = 0.0f;
          abs_turn_2s_ = 0.0f;
          pre_wake_yaw_ = 0.0f;
        }
      } else {
        bias_sum_ = 0.0;
        bias_count_ = 0;
        bias_quiet_only_ = true;
      }
    } else if (parked_ && is_still) {
      if (quiet_still) {
        b_yaw_ += (1.0f - std::exp(-dt / 10.0f)) * (omega_raw - b_yaw_);
      } else {
        b_yaw_ += (1.0f - std::exp(-dt / 25.0f)) * (omega_lp_ - b_yaw_);
      }
    }

    const float omega_corr = bias_initialized_ ? (omega_raw - b_yaw_) : 0.0f;
    const float omega_prev_corr = bias_initialized_ ? (omega_prev_raw_ - b_yaw_) : 0.0f;
    const float dpsi = 0.5f * (omega_prev_corr + omega_corr) * dt;
    const float decay_2s = std::exp(-dt / 2.0f);
    turn_2s_ = turn_2s_ * decay_2s + dpsi;
    abs_turn_2s_ = abs_turn_2s_ * decay_2s + std::fabs(dpsi);

    if (parked_) {
      pre_wake_yaw_ = pre_wake_yaw_ * decay_2s + dpsi;
      fast_yaw_streak_ = (bias_initialized_ && std::fabs(omega_corr) >= 2.0f) ? (fast_yaw_streak_ + 1) : 0;
      lurch_streak_ = (accel_jitter_ema_ >= 0.055f) ? (lurch_streak_ + 1) : 0;

      if ((bias_initialized_ && (std::fabs(pre_wake_yaw_) >= 1.2f || fast_yaw_streak_ >= 3)) ||
          lurch_streak_ >= 5) {
        if (heading_valid_ && bias_initialized_) {
          psi_ = wrap_360(psi_ + pre_wake_yaw_);
        }
        pre_wake_yaw_ = 0.0f;
        parked_ = false;
        still_since_us_ = 0;
        still_quiet_only_ = true;
        last_wake_us_ = now_us;
        fast_yaw_streak_ = 0;
        lurch_streak_ = 0;
      }
    } else {
      if (heading_valid_) {
        dr_elapsed_s_ += dt;
        if (bias_initialized_) {
          psi_ = wrap_360(psi_ + dpsi);
        }
      }
      if (still_since_us_ > 0 &&
          (now_us - still_since_us_ >= 3000000) &&
          (now_us - last_wake_us_ >= 3000000)) {
        parked_ = true;
        pre_wake_yaw_ = 0.0f;
        fast_yaw_streak_ = 0;
        lurch_streak_ = 0;
        if (bias_initialized_ && still_quiet_only_) {
          b_yaw_ += 0.25f * (omega_lp_ - b_yaw_);
        }
      }
    }

    omega_prev_raw_ = omega_raw;
    last_imu_us_ = now_us;
  }

  void tick(int64_t now_us) {
    if (has_gps_fix_ && (now_us - last_gps_fix_us_ > 5000000)) {
      has_gps_fix_ = false;
    }
    if (has_gps_speed_ && (now_us - last_speed_epoch_us_ > 3000000)) {
      has_gps_speed_ = false;
      gps_wake_epochs_ = 0;
      straight_epochs_ = 0;
    }
  }

  void on_level_calibrated() {
    bias_initialized_ = false;
    bias_sum_ = 0.0;
    bias_count_ = 0;
    bias_quiet_only_ = true;
    g_lp_init_ = false;
    turn_2s_ = 0.0f;
    abs_turn_2s_ = 0.0f;
    pre_wake_yaw_ = 0.0f;
  }

  void clear() {
    heading_valid_ = false;
    psi_ = 0.0f;
    dr_elapsed_s_ = 0.0f;
    straight_epochs_ = 0;
    gps_locked_since_boot_ = false;
  }

  void restore_persisted_heading(float deg) {
    if (std::isfinite(deg)) {
      psi_ = wrap_360(deg);
      heading_valid_ = true;
      dr_elapsed_s_ = 0.0f;
      parked_ = true;
      gps_locked_since_boot_ = false;
    }
  }

  float heading() const { return psi_; }
  bool heading_valid() const { return heading_valid_; }
  bool moving() const { return !parked_; }
  bool parked() const { return parked_; }
  bool gps_fix_active() const { return has_gps_fix_; }
  float dr_age() const { return dr_elapsed_s_; }
  bool bias_initialized() const { return bias_initialized_; }
  float yaw_bias() const { return b_yaw_; }
  bool gps_locked_since_boot() const { return gps_locked_since_boot_; }

 private:
  struct Token {
    const char *ptr{nullptr};
    size_t len{0};
    bool present{false};
  };

  static int hex_val_(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
    if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
    return -1;
  }

  static bool parse_float_(const Token &tok, float &out) {
    if (!tok.present || tok.len == 0 || tok.len >= 32) return false;
    const char c0 = tok.ptr[0];
    if (!((c0 >= '0' && c0 <= '9') || c0 == '+' || c0 == '-' || c0 == '.')) return false;
    for (size_t i = 0; i < tok.len; i++) {
      if (tok.ptr[i] == 'x' || tok.ptr[i] == 'X') return false;
    }
    char buf[32];
    std::memcpy(buf, tok.ptr, tok.len);
    buf[tok.len] = '\0';
    char *end = nullptr;
    float val = std::strtof(buf, &end);
    if (end != buf + tok.len || !std::isfinite(val)) return false;
    out = val;
    return true;
  }

  static size_t split_fields_(const char *start, const char *end, Token *fields, size_t max_fields) {
    size_t count = 0;
    const char *cur = start;
    while (count < max_fields) {
      const char *comma = cur;
      while (comma < end && *comma != ',') {
        comma++;
      }
      fields[count++] = Token{cur, static_cast<size_t>(comma - cur), true};
      if (comma >= end) break;
      cur = comma + 1;
    }
    return count;
  }

  void process_nmea_line_(const char *line, size_t len, int64_t now_us) {
    if (len < 7 || line[0] != '$') return;

    size_t star = len;
    for (size_t i = 1; i < len; i++) {
      if (line[i] == '*') {
        star = i;
        break;
      }
    }
    if (star >= len || star + 3 > len) return;

    const int hi = hex_val_(line[star + 1]);
    const int lo = hex_val_(line[star + 2]);
    if (hi < 0 || lo < 0) return;

    uint8_t xsum = 0;
    for (size_t i = 1; i < star; i++) {
      xsum ^= static_cast<uint8_t>(line[i]);
    }
    const uint8_t expected = static_cast<uint8_t>((hi << 4) | lo);
    if (xsum != expected) return;

    if (star < 7) return;

    const char *type = line + 3;
    Token fields[16]{};
    const size_t n_fields = split_fields_(line + 7, line + star, fields, 16);

    if (std::memcmp(type, "RMC,", 4) == 0) {
      handle_rmc_(fields, n_fields, now_us);
    } else if (std::memcmp(type, "GGA,", 4) == 0) {
      handle_gga_(fields, n_fields, now_us);
    } else if (std::memcmp(type, "VTG,", 4) == 0) {
      handle_vtg_(fields, n_fields, now_us);
    }
  }

  void handle_rmc_(const Token *fields, size_t n_fields, int64_t now_us) {
    // Field 1 -> fields[0], Field 2 -> fields[1], Field 7 -> fields[6], Field 8 -> fields[7], Field 12 -> fields[11]
    if (n_fields < 7) return;
    if (!fields[1].present || fields[1].len != 1 || fields[1].ptr[0] != 'A') return;

    if (n_fields >= 12 && fields[11].present && fields[11].len > 0) {
      const char mode = fields[11].ptr[0];
      if (mode == 'N' || mode == 'V') return;
    }

    float knots = 0.0f;
    if (!parse_float_(fields[6], knots)) return;
    const float speed_mps = knots * 0.5144444f;
    if (!std::isfinite(speed_mps) || speed_mps < 0.0f || speed_mps >= 150.0f) return;

    bool has_track = false;
    float track_deg = 0.0f;
    if (n_fields >= 8 && fields[7].present && fields[7].len > 0) {
      float raw_track = 0.0f;
      if (parse_float_(fields[7], raw_track) && raw_track >= 0.0f && raw_track <= 360.0f) {
        has_track = true;
        track_deg = wrap_360(raw_track);
      }
    }

    const size_t time_len = std::min<size_t>(fields[0].len, 15);
    if (time_len > 0) {
      const bool same_time = (last_rmc_time_len_ == time_len) &&
                             (std::memcmp(last_rmc_time_, fields[0].ptr, time_len) == 0);
      if (has_gps_speed_ && same_time && (now_us - last_speed_epoch_us_ < 900000)) {
        return;
      }
      std::memcpy(last_rmc_time_, fields[0].ptr, time_len);
      last_rmc_time_[time_len] = '\0';
      last_rmc_time_len_ = time_len;
    } else {
      if (has_gps_speed_ && (now_us - last_speed_epoch_us_ < 200000)) {
        return;
      }
    }

    has_gps_fix_ = true;
    last_gps_fix_us_ = now_us;
    if (has_gps_speed_ && (now_us - last_speed_epoch_us_ < 400000)) {
      return;
    }
    process_gnss_epoch_(speed_mps, has_track, track_deg, now_us);
  }

  void handle_gga_(const Token *fields, size_t n_fields, int64_t now_us) {
    // Field 6 -> fields[5]
    if (n_fields < 6 || !fields[5].present || fields[5].len != 1) return;
    const char q = fields[5].ptr[0];
    if (q >= '1' && q <= '8') {
      has_gps_fix_ = true;
      last_gps_fix_us_ = now_us;
    }
  }

  void handle_vtg_(const Token *fields, size_t n_fields, int64_t now_us) {
    // Field 1 -> fields[0], Field 5 -> fields[4], Field 7 -> fields[6], Field 9 -> fields[8]
    if (n_fields >= 9 && fields[8].present && fields[8].len > 0) {
      if (fields[8].ptr[0] == 'N') return;
    } else {
      if (!has_gps_fix_ || (now_us - last_gps_fix_us_ > 2500000)) return;
    }

    if (has_gps_speed_ && (now_us - last_speed_epoch_us_ < 400000)) {
      return;
    }

    float speed_mps = 0.0f;
    bool speed_ok = false;
    if (n_fields >= 5 && fields[4].present && fields[4].len > 0) {
      float knots = 0.0f;
      if (parse_float_(fields[4], knots)) {
        speed_mps = knots * 0.5144444f;
        speed_ok = true;
      }
    } else if (n_fields >= 7 && fields[6].present && fields[6].len > 0) {
      float kmh = 0.0f;
      if (parse_float_(fields[6], kmh)) {
        speed_mps = kmh / 3.6f;
        speed_ok = true;
      }
    }
    if (!speed_ok || !std::isfinite(speed_mps) || speed_mps < 0.0f || speed_mps >= 150.0f) return;

    bool has_track = false;
    float track_deg = 0.0f;
    if (n_fields >= 1 && fields[0].present && fields[0].len > 0) {
      float raw_track = 0.0f;
      if (parse_float_(fields[0], raw_track) && raw_track >= 0.0f && raw_track <= 360.0f) {
        has_track = true;
        track_deg = wrap_360(raw_track);
      }
    }

    process_gnss_epoch_(speed_mps, has_track, track_deg, now_us);
  }

  void process_gnss_epoch_(float speed_mps, bool has_track, float track_deg, int64_t now_us) {
    last_gps_speed_mps_ = speed_mps;
    last_speed_epoch_us_ = now_us;
    has_gps_speed_ = true;

    if (speed_mps >= 1.2f) {
      gps_wake_epochs_ = (gps_wake_epochs_ > 0 && (now_us - last_wake_epoch_us_ <= 2500000))
                             ? (gps_wake_epochs_ + 1)
                             : 1;
      last_wake_epoch_us_ = now_us;
    }

    if (parked_ && (speed_mps >= 2.5f || gps_wake_epochs_ >= 2)) {
      if (heading_valid_ && bias_initialized_) {
        psi_ = wrap_360(psi_ + pre_wake_yaw_);
      }
      pre_wake_yaw_ = 0.0f;
      parked_ = false;
      still_since_us_ = 0;
      still_quiet_only_ = true;
      last_wake_us_ = now_us;
      fast_yaw_streak_ = 0;
      lurch_streak_ = 0;
    }

    if (speed_mps < 1.2f) {
      gps_wake_epochs_ = 0;
    }

    if (!has_track || speed_mps < 2.0f) {
      straight_epochs_ = 0;
      return;
    }

    if (straight_epochs_ == 0 || (now_us - last_track_us_ > 2500000)) {
      straight_epochs_ = 1;
      track_prev1_ = track_deg;
      last_track_us_ = now_us;
      return;
    }

    const float d1 = wrap_180(track_deg - track_prev1_);
    bool straight_ok = (std::fabs(d1) <= 2.5f);
    if (straight_ok && straight_epochs_ >= 2) {
      const float d0 = wrap_180(track_prev1_ - track_prev2_);
      const float mn = std::min({0.0f, d0, d0 + d1});
      const float mx = std::max({0.0f, d0, d0 + d1});
      if ((mx - mn) > 3.5f) {
        straight_ok = false;
      }
    }
    if (!straight_ok) {
      straight_epochs_ = 1;
      track_prev1_ = track_deg;
      last_track_us_ = now_us;
      return;
    }

    track_prev2_ = track_prev1_;
    track_prev1_ = track_deg;
    last_track_us_ = now_us;
    straight_epochs_++;

    if (straight_epochs_ < 3) return;

    if (bias_initialized_) {
      if (std::fabs(turn_2s_) > 2.5f || abs_turn_2s_ > 4.0f ||
          std::fabs(omega_raw_latest_ - b_yaw_) > 2.0f) {
        return;
      }
    } else {
      if (has_prev_imu_ && gyro_jitter_ema_ >= 1.8f) {
        return;
      }
    }

    if (!heading_valid_) {
      if (speed_mps < 5.0f) return;
      parked_ = false;
      pre_wake_yaw_ = 0.0f;
      still_since_us_ = 0;
      still_quiet_only_ = true;
      last_wake_us_ = now_us;
      fast_yaw_streak_ = 0;
      lurch_streak_ = 0;
      psi_ = track_deg;
      heading_valid_ = true;
      dr_elapsed_s_ = 0.0f;
      gps_locked_since_boot_ = true;
    } else {
      const float err = wrap_180(track_deg - psi_);
      if (std::fabs(err) <= 45.0f) {
        parked_ = false;
        pre_wake_yaw_ = 0.0f;
        still_since_us_ = 0;
        still_quiet_only_ = true;
        last_wake_us_ = now_us;
        fast_yaw_streak_ = 0;
        lurch_streak_ = 0;
        if (!bias_initialized_ || (speed_mps >= 5.0f && std::fabs(err) > 25.0f)) {
          psi_ = track_deg;
        } else {
          const float alpha = (speed_mps >= 5.0f) ? 0.30f : 0.22f;
          psi_ = wrap_360(psi_ + alpha * err);
        }
        dr_elapsed_s_ = 0.0f;
        gps_locked_since_boot_ = true;
      } else if (speed_mps >= 7.0f && straight_epochs_ >= 4) {
        parked_ = false;
        pre_wake_yaw_ = 0.0f;
        still_since_us_ = 0;
        still_quiet_only_ = true;
        last_wake_us_ = now_us;
        fast_yaw_streak_ = 0;
        lurch_streak_ = 0;
        psi_ = track_deg;
        dr_elapsed_s_ = 0.0f;
        gps_locked_since_boot_ = true;
      }
    }
  }

  float yaw_sign_{1.0f};

  // Heading & motion state
  float psi_{0.0f};
  bool heading_valid_{false};
  bool parked_{true};
  float dr_elapsed_s_{0.0f};
  bool gps_locked_since_boot_{false};

  // IMU & bias estimation state
  bool has_prev_imu_{false};
  int64_t last_imu_us_{0};
  bool g_lp_init_{false};
  std::array<float, 3> g_lp_{0.0f, 0.0f, 1.0f};
  std::array<float, 3> a_lp_{0.0f, 0.0f, 1.0f};
  std::array<float, 3> g_rate_lp_{0.0f, 0.0f, 0.0f};
  float accel_jitter_ema_{0.0f};
  float gyro_jitter_ema_{0.0f};
  float omega_lp_{0.0f};
  float omega_prev_raw_{0.0f};
  float omega_raw_latest_{0.0f};

  bool bias_initialized_{false};
  float b_yaw_{0.0f};
  double bias_sum_{0.0};
  int bias_count_{0};
  bool bias_quiet_only_{true};

  int64_t still_since_us_{0};
  bool still_quiet_only_{true};
  int64_t last_wake_us_{0};
  float turn_2s_{0.0f};
  float abs_turn_2s_{0.0f};
  float pre_wake_yaw_{0.0f};
  int fast_yaw_streak_{0};
  int lurch_streak_{0};

  // GNSS state
  bool has_gps_fix_{false};
  int64_t last_gps_fix_us_{0};
  bool has_gps_speed_{false};
  float last_gps_speed_mps_{0.0f};
  int64_t last_speed_epoch_us_{0};
  int gps_wake_epochs_{0};
  int64_t last_wake_epoch_us_{0};

  char last_rmc_time_[16]{};
  size_t last_rmc_time_len_{0};

  int straight_epochs_{0};
  float track_prev1_{0.0f};
  float track_prev2_{0.0f};
  int64_t last_track_us_{0};
};

}  // namespace esphome::rv_heading

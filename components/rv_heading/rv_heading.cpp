#include "rv_heading.h"

#include <cmath>

#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#ifdef USE_ESP32
#include <esp_timer.h>
#endif

namespace esphome::rv_heading {

ESPHOME_LOG_TAG(TAG, "rv_heading");

static int64_t get_time_us() {
#ifdef USE_ESP32
  return ::esp_timer_get_time();
#else
  return static_cast<int64_t>(millis_64()) * 1000LL;
#endif
}

void RVHeadingComponent::setup() {
  if (this->persist_heading_) {
    this->pref_ = global_preferences->make_preference<PersistedHeading>(fnv1_hash("rv_heading_state_v1"));
    PersistedHeading rec{};
    if (this->pref_.load(&rec) && rec.magic == PERSIST_MAGIC && std::isfinite(rec.heading_deg)) {
      this->estimator_.restore_persisted_heading(rec.heading_deg);
      this->has_saved_heading_ = true;
      this->last_saved_heading_ = wrap_360(rec.heading_deg);
      ESP_LOGI(TAG, "Restored parked heading %.1f° from NVS", this->last_saved_heading_);
    }
  }

  if (this->udp_parent_ != nullptr) {
    this->udp_parent_->add_listener([this](std::span<const uint8_t> data) {
      const int64_t now_us = get_time_us();
      this->estimator_.on_udp_datagram(data.data(), data.size(), now_us);
      this->maybe_save_nvs_(now_us);
      this->publish_states_(false, now_us);
    });
  }

  this->publish_states_(true, get_time_us());
}

void RVHeadingComponent::loop() {
  const int64_t now_us = get_time_us();
  this->estimator_.tick(now_us);
  this->maybe_save_nvs_(now_us);
  this->publish_states_(false, now_us);
}

void RVHeadingComponent::dump_config() {
  ESP_LOGCONFIG(TAG, "RV Heading:");
  ESP_LOGCONFIG(TAG, "  Invert Yaw: %s", YESNO(this->invert_yaw_));
  ESP_LOGCONFIG(TAG, "  Persist Heading: %s", YESNO(this->persist_heading_));
  LOG_SENSOR("  ", "Heading", this->heading_sensor_);
  LOG_SENSOR("  ", "DR Age", this->dr_age_sensor_);
  LOG_BINARY_SENSOR("  ", "Heading Valid", this->heading_valid_sensor_);
  LOG_BINARY_SENSOR("  ", "Moving", this->moving_sensor_);
  LOG_BINARY_SENSOR("  ", "GPS Fix Active", this->gps_fix_active_sensor_);
}

void RVHeadingComponent::on_motion_data(const motion::MotionData &data) {
  const int64_t now_us = get_time_us();
  this->estimator_.on_imu_sample(
      data.acceleration[motion::X_AXIS], data.acceleration[motion::Y_AXIS], data.acceleration[motion::Z_AXIS],
      data.angular_rate[motion::X_AXIS], data.angular_rate[motion::Y_AXIS], data.angular_rate[motion::Z_AXIS],
      now_us);
  this->publish_states_(false, now_us);
}

void RVHeadingComponent::on_level_calibrated() {
  this->estimator_.on_level_calibrated();
  this->publish_states_(false, get_time_us());
}

void RVHeadingComponent::clear() {
  this->estimator_.clear();
  if (this->persist_heading_) {
    PersistedHeading empty{0U, 0.0f};
    this->pref_.save(&empty);
    global_preferences->sync();
  }
  this->saved_after_gps_lock_ = false;
  this->has_saved_heading_ = false;
  this->publish_states_(true, get_time_us());
}

void RVHeadingComponent::maybe_save_nvs_(int64_t now_us) {
  if (!this->persist_heading_ || !this->estimator_.parked() || !this->estimator_.heading_valid()) {
    return;
  }

  const float hdg = this->estimator_.heading();
  if (this->has_saved_heading_ && std::fabs(wrap_180(hdg - this->last_saved_heading_)) < 2.0f) {
    return;
  }

  const bool first_gps_lock_save = this->estimator_.gps_locked_since_boot() && !this->saved_after_gps_lock_;
  if (!first_gps_lock_save) {
    if (!this->has_nvs_save_ || (now_us - this->last_nvs_save_us_ < 900000000LL)) {
      return;
    }
  }

  PersistedHeading rec{PERSIST_MAGIC, wrap_360(hdg)};
  if (this->pref_.save(&rec)) {
    global_preferences->sync();
    this->last_saved_heading_ = rec.heading_deg;
    this->has_saved_heading_ = true;
    this->last_nvs_save_us_ = now_us;
    this->has_nvs_save_ = true;
    if (this->estimator_.gps_locked_since_boot()) {
      this->saved_after_gps_lock_ = true;
    }
    ESP_LOGD(TAG, "Saved parked heading %.1f° to NVS", rec.heading_deg);
  }
}

void RVHeadingComponent::publish_states_(bool force, int64_t now_us) {
  const bool valid = this->estimator_.heading_valid();

  if (this->heading_sensor_ != nullptr) {
    const float hdg = valid ? this->estimator_.heading() : NAN;
    bool should_pub = force || (valid != this->last_pub_valid_);
    if (!should_pub && valid) {
      const float delta = std::fabs(wrap_180(hdg - this->last_pub_heading_));
      const int64_t elapsed = now_us - this->last_heading_pub_us_;
      if ((delta >= 0.5f && elapsed >= 200000) || (elapsed >= 30000000)) {
        should_pub = true;
      }
    }
    if (should_pub) {
      this->heading_sensor_->publish_state(hdg);
      this->last_pub_valid_ = valid;
      if (valid) {
        this->last_pub_heading_ = hdg;
      }
      this->last_heading_pub_us_ = now_us;
    }
  }

  if (this->dr_age_sensor_ != nullptr) {
    const float age = valid ? this->estimator_.dr_age() : NAN;
    const bool reset_to_zero = valid && (age == 0.0f) && this->last_pub_dr_valid_ && (this->last_pub_dr_age_ > 0.0f);
    const bool due_1hz = valid && (now_us - this->last_dr_pub_us_ >= 1000000) &&
                         (std::fabs(age - this->last_pub_dr_age_) >= 1.0f);
    if (force || (valid != this->last_pub_dr_valid_) || reset_to_zero || due_1hz) {
      this->dr_age_sensor_->publish_state(age);
      this->last_pub_dr_valid_ = valid;
      this->last_pub_dr_age_ = valid ? age : 0.0f;
      this->last_dr_pub_us_ = now_us;
    }
  }

  if (this->heading_valid_sensor_ != nullptr) {
    if (force || !this->has_pub_heading_valid_ || (valid != this->last_pub_heading_valid_)) {
      this->heading_valid_sensor_->publish_state(valid);
      this->has_pub_heading_valid_ = true;
      this->last_pub_heading_valid_ = valid;
    }
  }

  if (this->moving_sensor_ != nullptr) {
    const bool moving = this->estimator_.moving();
    if (force || !this->has_pub_moving_ || (moving != this->last_pub_moving_)) {
      this->moving_sensor_->publish_state(moving);
      this->has_pub_moving_ = true;
      this->last_pub_moving_ = moving;
    }
  }

  if (this->gps_fix_active_sensor_ != nullptr) {
    const bool gps_fix = this->estimator_.gps_fix_active();
    if (force || !this->has_pub_gps_fix_ || (gps_fix != this->last_pub_gps_fix_)) {
      this->gps_fix_active_sensor_->publish_state(gps_fix);
      this->has_pub_gps_fix_ = true;
      this->last_pub_gps_fix_ = gps_fix;
    }
  }
}

}  // namespace esphome::rv_heading

#pragma once

#include <cmath>
#include <cstdint>

#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/motion/motion_component.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/udp/udp_component.h"
#include "esphome/core/automation.h"
#include "esphome/core/component.h"
#include "esphome/core/helpers.h"
#include "esphome/core/preferences.h"
#include "heading_estimator.h"

namespace esphome::rv_heading {

class RVHeadingComponent : public Component {
 public:
  float get_setup_priority() const override { return setup_priority::AFTER_WIFI; }

  void setup() override;
  void loop() override;
  void dump_config() override;

  void set_motion_parent(motion::MotionComponent *motion) { this->motion_parent_ = motion; }
  void set_udp_parent(udp::UDPComponent *udp) { this->udp_parent_ = udp; }
  void set_invert_yaw(bool invert_yaw) {
    this->invert_yaw_ = invert_yaw;
    this->estimator_.set_invert_yaw(invert_yaw);
  }
  void set_persist_heading(bool persist_heading) { this->persist_heading_ = persist_heading; }

  void set_heading_sensor(sensor::Sensor *s) { this->heading_sensor_ = s; }
  void set_dr_age_sensor(sensor::Sensor *s) { this->dr_age_sensor_ = s; }
  void set_heading_valid_sensor(binary_sensor::BinarySensor *s) { this->heading_valid_sensor_ = s; }
  void set_moving_sensor(binary_sensor::BinarySensor *s) { this->moving_sensor_ = s; }
  void set_gps_fix_active_sensor(binary_sensor::BinarySensor *s) { this->gps_fix_active_sensor_ = s; }

  void on_motion_data(const motion::MotionData &data);
  void on_level_calibrated();
  void clear();

 protected:
  struct PersistedHeading {
    uint32_t magic;
    float heading_deg;
  } PACKED;

  static constexpr uint32_t PERSIST_MAGIC = 0x52564831U;  // "RVH1"

  void maybe_save_nvs_(int64_t now_us);
  void publish_states_(bool force, int64_t now_us);

  HeadingEstimator estimator_{};
  motion::MotionComponent *motion_parent_{nullptr};
  udp::UDPComponent *udp_parent_{nullptr};

  sensor::Sensor *heading_sensor_{nullptr};
  sensor::Sensor *dr_age_sensor_{nullptr};
  binary_sensor::BinarySensor *heading_valid_sensor_{nullptr};
  binary_sensor::BinarySensor *moving_sensor_{nullptr};
  binary_sensor::BinarySensor *gps_fix_active_sensor_{nullptr};

  bool invert_yaw_{false};
  bool persist_heading_{true};

  ESPPreferenceObject pref_{};
  bool has_saved_heading_{false};
  float last_saved_heading_{0.0f};
  bool has_nvs_save_{false};
  int64_t last_nvs_save_us_{0};
  bool saved_after_gps_lock_{false};

  bool last_pub_valid_{false};
  float last_pub_heading_{0.0f};
  int64_t last_heading_pub_us_{0};

  bool last_pub_dr_valid_{false};
  float last_pub_dr_age_{0.0f};
  int64_t last_dr_pub_us_{0};

  bool has_pub_heading_valid_{false};
  bool last_pub_heading_valid_{false};
  bool has_pub_moving_{false};
  bool last_pub_moving_{false};
  bool has_pub_gps_fix_{false};
  bool last_pub_gps_fix_{false};
};

template<typename... Ts> class OnLevelCalibratedAction final : public Action<Ts...> {
 public:
  explicit OnLevelCalibratedAction(RVHeadingComponent *parent) : parent_(parent) {}

 protected:
  void play(const Ts &...) override { this->parent_->on_level_calibrated(); }
  RVHeadingComponent *parent_;
};

template<typename... Ts> class ClearHeadingAction final : public Action<Ts...> {
 public:
  explicit ClearHeadingAction(RVHeadingComponent *parent) : parent_(parent) {}

 protected:
  void play(const Ts &...) override { this->parent_->clear(); }
  RVHeadingComponent *parent_;
};

}  // namespace esphome::rv_heading

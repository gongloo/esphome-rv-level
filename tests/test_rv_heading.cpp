#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>

#include "../components/rv_heading/heading_estimator.h"

using esphome::rv_heading::HeadingEstimator;
using esphome::rv_heading::wrap_180;
using esphome::rv_heading::wrap_360;

namespace {

std::string make_nmea(const std::string &body) {
  uint8_t xsum = 0;
  for (char c : body) {
    xsum ^= static_cast<uint8_t>(c);
  }
  char tail[8];
  std::snprintf(tail, sizeof(tail), "*%02X\r\n", xsum);
  return "$" + body + tail;
}

void feed_udp(HeadingEstimator &est, const std::string &msg, int64_t t_us) {
  est.on_udp_datagram(reinterpret_cast<const uint8_t *>(msg.data()), msg.size(), t_us);
}

bool near_deg(float a, float b, float tol = 1.0f) {
  return std::fabs(wrap_180(a - b)) <= tol;
}

// Feed stationary IMU samples at 20 Hz (50 ms)
int64_t feed_quiet_imu(HeadingEstimator &est, int64_t t_us, int count, float gx_bias = 0.0f,
                       float gy_bias = 0.0f, float gz_bias = 0.0f,
                       float ax = 0.0f, float ay = 0.0f, float az = 1.0f) {
  for (int i = 0; i < count; i++) {
    est.on_imu_sample(ax, ay, az, gx_bias, gy_bias, gz_bias, t_us);
    t_us += 50000;
  }
  return t_us;
}

void test_nmea_parsing_and_checksum() {
  HeadingEstimator est;
  int64_t t = 1000000;

  // Bad checksum rejected
  std::string bad = make_nmea("GPRMC,123519,A,4807.038,N,01131.000,E,020.0,090.0,230394,003.1,W,A");
  bad[bad.size() - 3] = (bad[bad.size() - 3] == '0') ? '1' : '0';
  feed_udp(est, bad, t);
  assert(!est.gps_fix_active());
  assert(!est.heading_valid());

  // Stationary missing-track RMC sets GPS fix active but does not lock heading
  std::string stat_rmc = make_nmea("GPRMC,123519,A,4807.038,N,01131.000,E,0.0,,230394,,,A");
  feed_udp(est, stat_rmc, t + 100000);
  assert(est.gps_fix_active());
  assert(!est.heading_valid());

  // Multi-sentence single-epoch dedup: $GPRMC + $GNRMC (same UTC time) + $GPVTG at same epoch
  // should count as only 1 straight epoch, NOT 3 (so 2 epochs must NOT lock heading yet).
  int64_t ep = t + 1000000;
  feed_udp(est, make_nmea("GPRMC,123520,A,4807.038,N,01131.000,E,015.0,090.0,230394,,,A"), ep);
  feed_udp(est, make_nmea("GNRMC,123520,A,4807.038,N,01131.000,E,015.0,090.0,230394,,,A"), ep + 10000);
  feed_udp(est, make_nmea("GPVTG,090.0,T,,M,015.0,N,027.8,K,A"), ep + 20000);
  assert(!est.heading_valid());

  ep += 1000000;
  feed_udp(est, make_nmea("GPRMC,123521,A,4807.038,N,01131.000,E,015.0,090.0,230394,,,A"), ep);
  feed_udp(est, make_nmea("GPVTG,090.0,T,,M,015.0,N,027.8,K,A"), ep + 15000);
  assert(!est.heading_valid());  // still only 2 epochs

  // 3rd epoch locks heading
  ep += 1000000;
  feed_udp(est, make_nmea("GNRMC,123522,A,4807.038,N,01131.000,E,015.0,090.0,230394,,,A"), ep);
  assert(est.heading_valid());
  assert(near_deg(est.heading(), 90.0f, 0.2f));

  // $GPGGA + $GPVTG without mode field (8 fields) updates after clear()
  est.clear();
  assert(!est.heading_valid());
  for (int i = 0; i < 3; i++) {
    ep += 1000000;
    feed_udp(est, make_nmea("GPGGA,12353" + std::to_string(i) + ",4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,"), ep);
    feed_udp(est, make_nmea("GPVTG,180.0,T,,M,015.0,N,027.8,K"), ep + 50000);
  }
  assert(est.gps_fix_active());
  assert(est.heading_valid());
  assert(near_deg(est.heading(), 180.0f, 0.2f));

  // Fix timeout after > 5s
  est.tick(ep + 6000000);
  assert(!est.gps_fix_active());

  // VTG preceding RMC within the same 1 Hz epoch must NOT double-count straight_epochs_
  // or gps_wake_epochs_, and parse_float_ must reject leading whitespace & hex floats.
  est.clear();
  feed_udp(est, make_nmea("GPRMC,123540,A,4807.038,N,01131.000,E, 15.0,090.0,230394,,,A"), ep + 7000000);
  feed_udp(est, make_nmea("GPRMC,123541,A,4807.038,N,01131.000,E,0x10p0,090.0,230394,,,A"), ep + 8000000);
  assert(!est.gps_fix_active());

  int64_t ep2 = ep + 10000000;
  // Epoch 1: GGA -> VTG -> RMC (10ms later)
  feed_udp(est, make_nmea("GPGGA,123550,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,"), ep2);
  feed_udp(est, make_nmea("GPVTG,270.0,T,,M,015.0,N,027.8,K,A"), ep2 + 5000);
  feed_udp(est, make_nmea("GPRMC,123550,A,4807.038,N,01131.000,E,015.0,270.0,230394,,,A"), ep2 + 10000);
  assert(!est.heading_valid());
  // Epoch 2 (1s later): VTG -> RMC (10ms later) -> still only 2 epochs, must NOT lock yet!
  ep2 += 1000000;
  feed_udp(est, make_nmea("GPGGA,123551,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,"), ep2);
  feed_udp(est, make_nmea("GPVTG,270.0,T,,M,015.0,N,027.8,K,A"), ep2 + 5000);
  feed_udp(est, make_nmea("GPRMC,123551,A,4807.038,N,01131.000,E,015.0,270.0,230394,,,A"), ep2 + 10000);
  assert(!est.heading_valid());
  // Epoch 3 (1s later): VTG -> locks at 270 deg
  ep2 += 1000000;
  feed_udp(est, make_nmea("GPVTG,270.0,T,,M,015.0,N,027.8,K,A"), ep2 + 5000);
  assert(est.heading_valid());
  assert(near_deg(est.heading(), 270.0f, 0.2f));
}

void test_cold_boot_bias_quiet_and_diesel_idle() {
  // 1. Engine-off quiet bias initialization (~2s)
  {
    HeadingEstimator est;
    int64_t t = 1000000;
    t = feed_quiet_imu(est, t, 50, 0.1f, -0.2f, 0.85f);  // 2.5s @ 20 Hz
    assert(est.bias_initialized());
    // omega_raw = -(gz) when upright, so b_yaw ~= -0.85
    assert(std::fabs(est.yaw_bias() - (-0.85f)) < 0.05f);
    assert(est.parked());
  }

  // 2. GPS-confirmed diesel idle (vibration above quiet threshold, below gps_still threshold)
  {
    HeadingEstimator est;
    int64_t t = 1000000;
    for (int i = 0; i < 90; i++) {  // 4.5s @ 20 Hz
      if (i % 20 == 0) {
        feed_udp(est, make_nmea("GPRMC,12000" + std::to_string(i / 20) + ",A,4807.0,N,01131.0,E,0.1,,230394,,,A"), t);
      }
      // 0.03g accel jitter & ~0.9 deg/s gyro jitter -> fails quiet_still, passes gps_still
      const float sign = (i % 2 == 0) ? 1.0f : -1.0f;
      est.on_imu_sample(0.03f * sign, 0.0f, 1.0f, 0.9f * sign, 0.0f, 0.60f + 0.9f * sign, t);
      t += 50000;
    }
    assert(est.bias_initialized());
    assert(std::fabs(est.yaw_bias() - (-0.60f)) < 0.25f);
  }
}

void test_3d_gravity_projection_and_centripetal_freeze() {
  HeadingEstimator est;
  // Tilted 30 deg roll/pitch: static gravity vector u = [0.5, 0, sqrt(3)/2]
  const float ux = 0.5f;
  const float uy = 0.0f;
  const float uz = std::sqrt(3.0f) / 2.0f;
  int64_t t = 1000000;
  t = feed_quiet_imu(est, t, 60, 0.0f, 0.0f, 0.0f, ux, uy, uz);
  assert(est.bias_initialized());

  est.restore_persisted_heading(0.0f);
  assert(est.heading_valid());

  // Rotate around true vertical u at -30 deg/s (clockwise yaw = +30 deg/s heading rate)
  // while simultaneously pulling 0.35g lateral centripetal accel (amag > 1.08 -> g_lp freezes!)
  const float omega = -30.0f;
  for (int i = 0; i < 60; i++) {  // 3.0s -> +90 deg
    est.on_imu_sample(ux, uy + 0.35f, uz, omega * ux, omega * uy, omega * uz, t);
    t += 50000;
  }
  assert(est.moving());
  assert(near_deg(est.heading(), 90.0f, 2.5f));
}

void test_thermal_drift_park_entry_no_spin_deadlock() {
  HeadingEstimator est;
  int64_t t = 1000000;
  t = feed_quiet_imu(est, t, 50, 0.0f, 0.0f, 0.0f);
  assert(est.bias_initialized());
  est.restore_persisted_heading(45.0f);

  // Wake up via quick turn
  for (int i = 0; i < 10; i++) {
    est.on_imu_sample(0.0f, 0.0f, 1.0f, 0.0f, 0.0f, -10.0f, t);
    t += 50000;
  }
  assert(est.moving());

  // Now park with 1.0 deg/s uncompensated thermal gyro drift (-1.0 in gz -> +1.0 omega_raw)
  // Wait > 3s to enter parked_, then continue 15s and verify it stays parked without re-waking!
  for (int i = 0; i < 360; i++) {
    est.on_imu_sample(0.0f, 0.0f, 1.0f, 0.0f, 0.0f, -1.0f, t);
    t += 50000;
    if (i >= 100) {
      assert(est.parked());
    }
  }
  assert(est.parked());
  assert(std::fabs(est.yaw_bias() - 1.0f) < 0.3f);
}

void test_footstep_rejection_vs_lurch_and_turn_wake() {
  // Footstep rejection
  {
    HeadingEstimator est;
    int64_t t = 1000000;
    t = feed_quiet_imu(est, t, 50, 0.0f, 0.0f, 0.0f);
    assert(est.parked());

    // Brief 2-sample footstep jolt -> stays parked
    est.on_imu_sample(0.0f, 0.0f, 1.35f, 0.0f, 0.0f, -1.0f, t);
    t += 50000;
    est.on_imu_sample(0.0f, 0.0f, 0.70f, 0.0f, 0.0f, 1.0f, t);
    t += 50000;
    t = feed_quiet_imu(est, t, 10, 0.0f, 0.0f, 0.0f);
    assert(est.parked());

    // Sustained ramp lurch (accel_jitter >= 0.055 for >= 5 samples) -> wakes
    for (int i = 0; i < 15; i++) {
      const float dz = (i % 2 == 0) ? 0.25f : -0.25f;
      est.on_imu_sample(0.0f, 0.0f, 1.0f + dz, 0.0f, 0.0f, 0.0f, t);
      t += 50000;
    }
    assert(est.moving());
  }

  // Turn wake folds pre_wake_yaw into heading
  {
    HeadingEstimator est;
    int64_t t = 1000000;
    t = feed_quiet_imu(est, t, 50, 0.0f, 0.0f, 0.0f);
    est.restore_persisted_heading(10.0f);
    for (int i = 0; i < 6; i++) {
      est.on_imu_sample(0.0f, 0.0f, 1.0f, 0.0f, 0.0f, -10.0f, t);  // +10 deg/s for 0.3s = +3 deg
      t += 50000;
    }
    assert(est.moving());
    assert(est.heading() > 11.0f && est.heading() < 15.0f);
  }
}

void test_campground_slow_fusion_and_reverse_immunity() {
  HeadingEstimator est;
  int64_t t = 1000000;
  t = feed_quiet_imu(est, t, 50, 0.0f, 0.0f, 0.0f);

  // Without valid heading, 3 m/s (5.83 kt) must NOT lock heading from scratch
  for (int i = 0; i < 4; i++) {
    t += 1000000;
    feed_udp(est, make_nmea("GPRMC,12010" + std::to_string(i) + ",A,4807.0,N,01131.0,E,5.83,100.0,230394,,,A"), t);
    t = feed_quiet_imu(est, t, 18, 0.0f, 0.0f, 0.0f);
  }
  assert(!est.heading_valid());

  // With valid heading = 90 deg, slow campground 3 m/s straight at 105 deg fuses toward 105 deg
  est.restore_persisted_heading(90.0f);
  for (int i = 0; i < 5; i++) {
    t += 1000000;
    feed_udp(est, make_nmea("GPRMC,12020" + std::to_string(i) + ",A,4807.0,N,01131.0,E,5.83,105.0,230394,,,A"), t);
    t = feed_quiet_imu(est, t, 18, 0.0f, 0.0f, 0.0f);
  }
  assert(est.heading() > 95.0f && est.heading() <= 105.0f);

  // Reverse at 3 m/s (track = psi + 180 deg) must NOT flip heading
  const float before_rev = est.heading();
  const float rev_track = wrap_360(before_rev + 180.0f);
  char track_buf[16];
  std::snprintf(track_buf, sizeof(track_buf), "%.1f", rev_track);
  for (int i = 0; i < 5; i++) {
    t += 1000000;
    feed_udp(est, make_nmea("GPRMC,12030" + std::to_string(i) + ",A,4807.0,N,01131.0,E,5.83," + std::string(track_buf) + ",230394,,,A"), t);
    t = feed_quiet_imu(est, t, 18, 0.0f, 0.0f, 0.0f);
  }
  assert(near_deg(est.heading(), before_rev, 0.5f));
}

void test_gps_lag_turn_rejection() {
  HeadingEstimator est;
  int64_t t = 1000000;
  t = feed_quiet_imu(est, t, 50, 0.0f, 0.0f, 0.0f);
  est.restore_persisted_heading(90.0f);

  // Two straight GPS epochs at 90 deg, 10 m/s (19.44 kt)
  for (int i = 0; i < 2; i++) {
    t += 1000000;
    feed_udp(est, make_nmea("GPRMC,12040" + std::to_string(i) + ",A,4807.0,N,01131.0,E,19.44,90.0,230394,,,A"), t);
    for (int j = 0; j < 19; j++) {
      est.on_imu_sample(0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, t);
      t += 50000;
    }
  }

  // Turn right at +20 deg/s for 0.8s -> heading moves to ~106 deg
  for (int j = 0; j < 16; j++) {
    est.on_imu_sample(0.0f, 0.0f, 1.0f, 0.0f, 0.0f, -20.0f, t);
    t += 50000;
  }
  const float hdg_mid_turn = est.heading();
  assert(hdg_mid_turn > 103.0f);

  // 1s-lagged GPS packet arrives claiming straight 90.0 deg while turning!
  feed_udp(est, make_nmea("GPRMC,120402,A,4807.0,N,01131.0,E,19.44,90.0,230394,,,A"), t);
  assert(near_deg(est.heading(), hdg_mid_turn, 0.01f));
}

void test_north_wraparound() {
  HeadingEstimator est;
  int64_t t = 1000000;
  t = feed_quiet_imu(est, t, 50, 0.0f, 0.0f, 0.0f);
  est.restore_persisted_heading(358.0f);

  // Rotate +4 deg clockwise -> 2.0 deg
  for (int i = 0; i < 16; i++) {
    est.on_imu_sample(0.0f, 0.0f, 1.0f, 0.0f, 0.0f, -5.0f, t);  // +5 deg/s * 0.8s = +4 deg
    t += 50000;
  }
  assert(est.heading() >= 0.0f && est.heading() < 360.0f);
  assert(near_deg(est.heading(), 2.0f, 0.5f));

  // Fuse with straight GNSS across 359 <-> 1 deg boundary
  for (int i = 0; i < 4; i++) {
    t += 1000000;
    feed_udp(est, make_nmea("GPRMC,12050" + std::to_string(i) + ",A,4807.0,N,01131.0,E,15.0,359.0,230394,,,A"), t);
    for (int j = 0; j < 19; j++) {
      est.on_imu_sample(0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, t);
      t += 50000;
    }
  }
  assert(near_deg(est.heading(), 359.0f, 1.5f));
}

}  // namespace

int main() {
  test_nmea_parsing_and_checksum();
  test_cold_boot_bias_quiet_and_diesel_idle();
  test_3d_gravity_projection_and_centripetal_freeze();
  test_thermal_drift_park_entry_no_spin_deadlock();
  test_footstep_rejection_vs_lurch_and_turn_wake();
  test_campground_slow_fusion_and_reverse_immunity();
  test_gps_lag_turn_rejection();
  test_north_wraparound();
  std::printf("All rv_heading tests passed!\n");
  return 0;
}

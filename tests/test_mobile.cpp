#include "keel/mobile.h"
#include "keel/arena.h"
#include "keel/format.h"
#include "keel/math.h"

namespace {

using namespace keel::mobile;

keel::i32 g_failures = 0;

void check_impl(bool cond, const char* expr, const char* file, keel::i32 line) {
    if (!cond) {
        keel::eprintln("[FAIL] {}:{}: {}", file, line, expr);
        ++g_failures;
    }
}

#define CHECK(expr) check_impl((expr), #expr, __FILE__, __LINE__)
#define CHECK_NEAR(a, b, tol) check_impl(keel::abs(keel::as<keel::f64>(a) - keel::as<keel::f64>(b)) <= keel::as<keel::f64>(tol), #a " ~= " #b, __FILE__, __LINE__)

void test_sensors() {
    // Sea level standard pressure = 1013.25 hPa -> 0.0 m
    const keel::f32 alt_sea = SensorManager::pressure_to_altitude_meters(1013.25f, 1013.25f);
    CHECK_NEAR(alt_sea, 0.0f, 0.05f);

    // ~900 hPa is roughly ~988 meters above sea level
    const keel::f32 alt_900 = SensorManager::pressure_to_altitude_meters(900.0f, 1013.25f);
    CHECK(alt_900 > 950.0f && alt_900 < 1030.0f);

    // Identity quaternion (1, 0, 0, 0): device flat on table facing North
    const Quaternion identity{1.0f, 0.0f, 0.0f, 0.0f};
    const EulerAngles flat = SensorManager::quaternion_to_euler(identity, AttitudeReference::FlatTable);
    CHECK_NEAR(flat.pitch_deg, 0.0f, 0.01f);
    CHECK_NEAR(flat.roll_deg, 0.0f, 0.01f);
    CHECK_NEAR(flat.yaw_deg, 0.0f, 0.01f);

    // Rotation of +90 degrees around X axis (phone held upright in portrait mode)
    const keel::f32 half_rad = 45.0f * (3.1415926535f / 180.0f);
    const Quaternion upright{keel::cos(half_rad), keel::sin(half_rad), 0.0f, 0.0f};
    const EulerAngles handheld = SensorManager::quaternion_to_euler(upright, AttitudeReference::Handheld);
    CHECK_NEAR(handheld.pitch_deg, 0.0f, 0.2f);
    CHECK_NEAR(handheld.roll_deg, 0.0f, 0.2f);

    keel::Arena arena(65536);
    SensorManager sensors(arena.allocator());
    CHECK(!sensors.snapshot().has_data);
    CHECK(sensors.initialize().is_ok());
    sensors.set_sampling_rate(SensorRate::Game);

    const auto sim_infos = sim::make_simulated_sensor_infos();
    sensors.register_sensor_infos(keel::ArrayRef<SensorInfo>(sim_infos.data(), sim_infos.size()));
    CHECK(sensors.is_sensor_available(SensorType::Accelerometer));
    CHECK(sensors.set_sensor_enabled(SensorType::Accelerometer, true).is_ok());

    sim::ImuSimulator imu_sim;
    imu_sim.config().animate_motion = true;
    imu_sim.config().manual_pitch_deg = 6.5f;
    imu_sim.config().manual_roll_deg = -12.0f;
    sim::SensorHistoryBuffer hist(256, arena.allocator());

    for (keel::i32 i = 0; i < 15; ++i) {
        const SensorSnapshot snap = imu_sim.step(1.0 / 60.0);
        sensors.push_snapshot(snap);
        hist.push(sensors.snapshot());
    }

    CHECK(sensors.snapshot().has_data);
    CHECK(hist.accel_x().size() == 15u);
    CHECK(hist.gyro_magnitude().size() == 15u);
    CHECK(hist.baro_altitude().size() == 15u);
    CHECK(sensors.snapshot().accelerometer.magnitude() > 8.0f);

    // Move semantics check
    SensorManager moved_sensors = keel::move(sensors);
    CHECK(moved_sensors.is_initialized());

    // Tare should zero pitch and roll at current orientation
    imu_sim.config().animate_motion = false;
    moved_sensors.push_snapshot(imu_sim.step(0.0));
    moved_sensors.tare_attitude();
    CHECK(moved_sensors.has_attitude_tare());
    CHECK_NEAR(moved_sensors.snapshot().attitude.pitch_deg, 0.0f, 0.25f);
    CHECK_NEAR(moved_sensors.snapshot().attitude.roll_deg, 0.0f, 0.25f);

    moved_sensors.reset_attitude_tare();
    CHECK(!moved_sensors.has_attitude_tare());
    moved_sensors.shutdown();
}

void test_camera() {
    keel::Arena arena(1024 * 1024);
    CameraService cam(arena.allocator());
    CHECK(cam.initialize().is_ok());
    // Pure HAL has no synthetic cameras until registered
    CHECK(cam.devices().empty());
    CHECK(cam.open_camera(0).code == keel::ErrorCode::NotFound);

    const auto sim_cams = sim::make_simulated_cameras();
    cam.register_external_device(sim_cams[0]);
    cam.register_external_device(sim_cams[1]);
    CHECK(cam.devices().size() == 2u);

    CHECK(cam.open_camera(0, 360, 480).is_ok());
    CHECK(cam.is_streaming());
    CHECK(cam.active_device().is_ok());

    sim::ProceduralCamera proc_cam;
    keel::Array<keel::u8> frame_buf(360u * 480u * 3u, arena.allocator());
    CHECK(proc_cam.render_rgb_frame(
        360, 480, 1.0 / 60.0,
        CameraFacing::Back,
        cam.focus_point(),
        cam.exposure_compensation_ev(),
        cam.zoom_factor(),
        cam.is_torch_enabled(),
        keel::MutByteRef(frame_buf)
    ).is_ok());
    CHECK(cam.push_external_rgb_frame(keel::ByteRef(frame_buf), 360, 480).is_ok());

    const keel::u32 w = cam.frame_width();
    const keel::u32 h = cam.frame_height();
    CHECK(w == 360u && h == 480u);
    CHECK(cam.rgb_pixels().size() == static_cast<keel::usize>(w) * static_cast<keel::usize>(h) * 3u);

    const auto stats_r = sim::compute_frame_stats(cam.rgb_pixels(), w, h);
    CHECK(stats_r.is_ok());
    if (stats_r.is_ok()) {
        const auto& stats = stats_r.value();
        keel::u64 hist_sum = 0;
        for (keel::usize i = 0; i < 256; ++i) {
            hist_sum += stats.hist_luma[i];
        }
        CHECK(hist_sum == static_cast<keel::u64>(w) * static_cast<keel::u64>(h));
        CHECK(stats.mean_luminance > 5.0f && stats.mean_luminance < 250.0f);
    }

    keel::Array<keel::u32> rgba(static_cast<keel::usize>(w) * static_cast<keel::usize>(h), arena.allocator());
    CHECK(sim::rgb_to_rgba(cam.rgb_pixels(), w, h, keel::MutArrayRef<keel::u32>(rgba)).is_ok());

    cam.set_torch_enabled(true);
    CHECK(cam.is_torch_enabled());
    const auto snap_r = cam.capture_snapshot(arena.allocator());
    CHECK(snap_r.is_ok());
    if (snap_r.is_ok()) {
        CHECK(snap_r.value().rgb.size() == cam.rgb_pixels().size());
    }
    CHECK(cam.captured_photo_count() == 1u);

    const keel::usize initial_idx = cam.active_device_index();
    CHECK(cam.switch_camera_facing().is_ok());
    CHECK(cam.active_device_index() != initial_idx);

    cam.shutdown();
}

void test_location() {
    // Clean zeroed defaults on LocationFix!
    const LocationFix default_fix{};
    CHECK(!default_fix.has_fix);
    CHECK_NEAR(default_fix.coord.lat, 0.0, 1e-12);
    CHECK_NEAR(default_fix.coord.lon, 0.0, 1e-12);
    CHECK(default_fix.satellites_in_view == 0);

    // 1 degree of latitude along a meridian is ~111,195 m
    const GeoCoord a{0.0, 0.0};
    const GeoCoord b{1.0, 0.0};
    const keel::f64 dist = LocationService::distance_meters(a, b);
    CHECK_NEAR(dist, 111195.0, 300.0);

    const keel::f32 brg_north = LocationService::bearing_degrees(a, b);
    CHECK_NEAR(brg_north, 0.0f, 0.5f);

    const GeoCoord c{0.0, 1.0};
    const keel::f32 brg_east = LocationService::bearing_degrees(a, c);
    CHECK_NEAR(brg_east, 90.0f, 0.5f);

    LocationService loc;
    CHECK(loc.initialize().is_ok());
    CHECK(!loc.latest_fix().has_fix);
    CHECK(loc.breadcrumb_track().empty());

    sim::RouteSimulator route_sim(GeoCoord{48.8566, 2.3522});
    for (keel::i32 i = 0; i < 20; ++i) {
        CHECK(loc.push_fix(route_sim.step(0.25)).is_ok());
    }

    CHECK(loc.latest_fix().has_fix);
    CHECK(loc.latest_fix().is_mock);
    CHECK(loc.breadcrumb_track().size() >= 2u);
    CHECK(loc.total_track_distance_meters() > 1.0);
    CHECK(loc.latest_fix().satellites_in_view >= 4);

    loc.clear_breadcrumb_track();
    CHECK(loc.breadcrumb_track().empty());
    CHECK_NEAR(loc.total_track_distance_meters(), 0.0, 1e-9);
    loc.shutdown();
}

void test_audio() {
    AudioCapture audio;
    CHECK(audio.initialize(48000, false).is_ok());

    sim::AudioSignalGenerator gen;
    gen.set_fundamental_hz(1000.0f);
    gen.set_noise_floor_db(-60.0f);

    keel::Array<keel::f32> chunk(1024);
    for (keel::i32 i = 0; i < 6; ++i) {
        if (i == 0) {
            gen.generate(48000, keel::MutArrayRef<keel::f32>(chunk));
        } else {
            gen.generate(48000, 1.0 / 60.0, keel::MutArrayRef<keel::f32>(chunk));
        }
        audio.push_samples(keel::ArrayRef<keel::f32>(chunk));
    }

    CHECK(audio.waveform_samples().size() == AudioCapture::kDefaultWindowSamples);

    const auto spec_r = sim::analyze_audio_window(audio.waveform_samples(), audio.sample_rate());
    CHECK(spec_r.is_ok());
    if (spec_r.is_ok()) {
        const auto& spec = spec_r.value();
        CHECK(spec.rms_dbfs > -30.0f);
        CHECK(spec.peak_dbfs > -20.0f);
        CHECK_NEAR(spec.dominant_freq_hz, 1000.0f, 65.0f);
        CHECK(spec.spectrum_db.size() == sim::kAudioSpectrumBins);
    }

    audio.shutdown();
}

void test_system() {
    const DeviceInfo empty_dev{};
    CHECK(empty_dev.platform_name.empty());
    CHECK(empty_dev.sdk_int == 0);

    SystemBridge sys;
    CHECK(sys.initialize().is_ok());
    CHECK(!sys.device_info().platform_name.empty());
    CHECK(sys.permission_status(Permission::Camera) == PermissionStatus::Granted);
    CHECK(SystemBridge::android_permission_string(Permission::Camera) == "android.permission.CAMERA");
    CHECK(SystemBridge::permission_display_name(Permission::Camera) == "Camera");

    bool callback_invoked = false;
    sys.request_permission(Permission::FineLocation, [&](Permission perm, PermissionStatus status) {
        callback_invoked = true;
        CHECK(perm == Permission::FineLocation);
        CHECK(status == PermissionStatus::Granted);
    });
    CHECK(callback_invoked);

    const keel::u64 before = sys.haptic_pulse_count();
    CHECK(sys.trigger_haptic(HapticStyle::Medium).is_ok());
    CHECK(sys.haptic_pulse_count() == before + 1u);

    const SafeAreaInsets portrait_cutout = sim::simulated_cutout_insets(ScreenOrientation::Portrait);
    sys.set_safe_area_insets(portrait_cutout);
    CHECK(sys.safe_area_insets().top > 0.0f);

    const SafeAreaInsets landscape_cutout = sim::simulated_cutout_insets(ScreenOrientation::LandscapeLeft);
    sys.set_screen_orientation(ScreenOrientation::LandscapeLeft);
    sys.set_safe_area_insets(landscape_cutout);
    CHECK_NEAR(sys.safe_area_insets().top, 0.0f, 0.001f);
    CHECK(sys.safe_area_insets().left > 0.0f && sys.safe_area_insets().right > 0.0f);

    // Desktop has no Android JNI toast support -> NotSupported
    CHECK(sys.show_native_toast("Hello").code == keel::ErrorCode::NotSupported);
    CHECK(sys.show_native_toast("").code == keel::ErrorCode::InvalidArgument);

    sys.update_frame(keel::kNaN);
    sys.update_frame(-1.0);
    sys.shutdown();
}

void test_hardening_edge_cases() {
    const keel::f32 nan_f32 = keel::kNaNF;
    const keel::f64 nan_f64 = keel::kNaN;

    const Quaternion unnorm{2.0f, 0.0f, 0.0f, 0.0f};
    const EulerAngles e_unnorm = SensorManager::quaternion_to_euler(unnorm, AttitudeReference::FlatTable);
    CHECK_NEAR(e_unnorm.pitch_deg, 0.0f, 0.01f);
    CHECK_NEAR(e_unnorm.roll_deg, 0.0f, 0.01f);
    CHECK_NEAR(e_unnorm.heading_deg, 0.0f, 0.01f);

    const EulerAngles e_zero = SensorManager::quaternion_to_euler({0.0f, 0.0f, 0.0f, 0.0f});
    CHECK_NEAR(e_zero.pitch_deg, 0.0f, 0.01f);
    const EulerAngles e_nan = SensorManager::quaternion_to_euler({nan_f32, 0.0f, 0.0f, 0.0f});
    CHECK_NEAR(e_nan.pitch_deg, 0.0f, 0.01f);

    CHECK_NEAR(SensorManager::pressure_to_altitude_meters(nan_f32, 1013.25f), 0.0f, 1e-6f);
    CHECK_NEAR(SensorManager::pressure_to_altitude_meters(-10.0f, 1013.25f), 0.0f, 1e-6f);

    sim::ImuSimulator imu_sim;
    imu_sim.config().manual_heading_deg = -400.0f;
    const SensorSnapshot snap = imu_sim.step(0.016);
    CHECK(snap.attitude.heading_deg >= 0.0f && snap.attitude.heading_deg < 360.0f);

    // Location: NaN coords, out-of-range lat/lon rejection, antipodal points, negative bearing wrap
    CHECK_NEAR(LocationService::distance_meters({nan_f64, 0.0}, {1.0, 0.0}), 0.0, 1e-9);
    const keel::f64 antipodal = LocationService::distance_meters({0.0, 0.0}, {0.0, 180.0});
    CHECK_NEAR(antipodal, keel::kPi * 6371008.8, 1.0);
    const keel::f32 brg_west = LocationService::bearing_degrees({0.0, 0.0}, {0.0, -1.0});
    CHECK_NEAR(brg_west, 270.0f, 0.5f);

    LocationService loc;
    CHECK(loc.initialize().is_ok());
    LocationFix bad_fix{};
    bad_fix.coord = {nan_f64, 0.0};
    CHECK(loc.push_fix(bad_fix).code == keel::ErrorCode::InvalidArgument);
    bad_fix.coord = {95.0, 0.0};
    CHECK(loc.push_fix(bad_fix).code == keel::ErrorCode::InvalidArgument);
    loc.shutdown();

    // Camera: NaN setters, oversized external RGB frame rejection (overflow guard)
    CameraService cam;
    CHECK(cam.initialize().is_ok());
    cam.trigger_tap_to_focus({nan_f32, nan_f32});
    CHECK(keel::is_finite(cam.focus_point().x) && keel::is_finite(cam.focus_point().y));
    cam.set_exposure_compensation_ev(nan_f32);
    CHECK(keel::is_finite(cam.exposure_compensation_ev()));
    cam.set_zoom_factor(nan_f32);
    CHECK(keel::is_finite(cam.zoom_factor()));
    keel::u8 dummy_rgb[12]{};
    CHECK(cam.push_external_rgb_frame(keel::ByteRef(dummy_rgb, 12), 1000000u, 1000000u, 0).code == keel::ErrorCode::Overflow);
    cam.update_frame(nan_f64);
    cam.shutdown();

    // Audio: NaN hardware samples sanitized before FFT
    AudioCapture audio;
    CHECK(audio.initialize(48000, false).is_ok());
    keel::Array<keel::f32> clean_sine(1024, 0.0f);
    for (keel::usize i = 0; i < 1024; ++i) {
        clean_sine[i] = 0.5f * keel::sin(2.0f * keel::as<keel::f32>(keel::kPi) * 1500.0f * static_cast<keel::f32>(i) / 48000.0f);
    }
    clean_sine[10] = nan_f32;
    audio.push_samples(keel::ArrayRef<keel::f32>(clean_sine));
    const auto spec_r = sim::analyze_audio_window(audio.waveform_samples(), audio.sample_rate());
    CHECK(spec_r.is_ok());
    if (spec_r.is_ok()) {
        CHECK(keel::is_finite(spec_r.value().rms_dbfs));
        CHECK(keel::is_finite(spec_r.value().peak_dbfs));
        CHECK_NEAR(spec_r.value().dominant_freq_hz, 1500.0f, 50.0f);
    }
    audio.shutdown();
}

} // namespace

int main() {
    test_sensors();
    test_camera();
    test_location();
    test_audio();
    test_system();
    test_hardening_edge_cases();

    if (g_failures == 0) {
        keel::println("All keel_mobile tests passed.");
        return 0;
    }
    keel::eprintln("{} test(s) failed.", g_failures);
    return 1;
}

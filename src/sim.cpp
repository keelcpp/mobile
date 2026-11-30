#include "keel/mobile/sim.h"

#include "keel/algo.h"
#include "keel/math.h"
#include "keel/memory.h"
#include "keel/time.h"

namespace keel::mobile::sim {

namespace {

constexpr f32 kGravityStandard = 9.80665f;
constexpr f32 kRadToDeg = 180.0f / keel::as<f32>(keel::kPi);
constexpr f32 kDegToRad = keel::as<f32>(keel::kPi) / 180.0f;

[[nodiscard]] f32 wrap_deg_360(f32 deg) noexcept {
    if (!keel::is_finite(deg)) return 0.0f;
    f32 w = keel::fmod(deg, 360.0f);
    if (w < 0.0f) w += 360.0f;
    if (w >= 360.0f) w = 0.0f;
    return w;
}

[[nodiscard]] Quaternion euler_to_quaternion(f32 pitch_deg, f32 roll_deg, f32 yaw_deg) noexcept {
    const f32 half_pitch = (pitch_deg * kDegToRad) * 0.5f;
    const f32 half_roll  = (roll_deg  * kDegToRad) * 0.5f;
    const f32 half_yaw   = (yaw_deg   * kDegToRad) * 0.5f;

    const f32 cx = keel::cos(half_pitch);
    const f32 sx = keel::sin(half_pitch);
    const f32 cy = keel::cos(half_roll);
    const f32 sy = keel::sin(half_roll);
    const f32 cz = keel::cos(half_yaw);
    const f32 sz = keel::sin(half_yaw);

    return Quaternion{
        cx * cy * cz + sx * sy * sz,
        sx * cy * cz - cx * sy * sz,
        cx * sy * cz + sx * cy * sz,
        cx * cy * sz - sx * sy * cz
    };
}

void append_ring_sample(Array<f32>& buf, f32 value, usize max_samples) {
    if (max_samples == 0) return;
    if (buf.size() < max_samples) {
        buf.push_back(value);
    } else if (!buf.empty()) {
        mem_move(buf.data(), buf.data() + 1, (buf.size() - 1) * sizeof(f32));
        buf.back() = value;
    }
}

struct ComplexF32 {
    f32 re = 0.0f;
    f32 im = 0.0f;

    [[nodiscard]] constexpr ComplexF32 operator+(const ComplexF32& b) const noexcept {
        return {re + b.re, im + b.im};
    }

    [[nodiscard]] constexpr ComplexF32 operator-(const ComplexF32& b) const noexcept {
        return {re - b.re, im - b.im};
    }

    [[nodiscard]] constexpr ComplexF32 operator*(const ComplexF32& b) const noexcept {
        return {re * b.re - im * b.im, re * b.im + im * b.re};
    }

    [[nodiscard]] f32 abs() const noexcept {
        return keel::sqrt(re * re + im * im);
    }
};

void radix2_fft(ComplexF32* a, usize n) noexcept {
    if (!a || n <= 1 || (n & (n - 1u)) != 0) return;

    for (usize i = 1, j = 0; i < n; ++i) {
        usize bit = n >> 1;
        for (; j & bit; bit >>= 1) {
            j ^= bit;
        }
        j ^= bit;
        if (i < j) {
            keel::swap(a[i], a[j]);
        }
    }

    for (usize len = 2; len <= n; len <<= 1) {
        const f32 angle = -2.0f * keel::as<f32>(keel::kPi) / static_cast<f32>(len);
        const ComplexF32 wlen{keel::cos(angle), keel::sin(angle)};
        for (usize i = 0; i < n; i += len) {
            ComplexF32 w{1.0f, 0.0f};
            for (usize j = 0; j < len / 2u; ++j) {
                const ComplexF32 u = a[i + j];
                const ComplexF32 v = a[i + j + len / 2u] * w;
                a[i + j] = u + v;
                a[i + j + len / 2u] = u - v;
                w = w * wlen;
            }
        }
    }
}

inline u8 clamp_byte_f32(f32 v) noexcept {
    if (!(v > 0.0f)) return 0;
    if (v >= 255.0f) return 255;
    return static_cast<u8>(v + 0.5f);
}

} // namespace

// ============================================================================
// 1. IMU, Barometer & Environmental Simulator
// ============================================================================

StaticArray<SensorInfo, SensorManager::kSensorTypeCount> make_simulated_sensor_infos() noexcept {
    StaticArray<SensorInfo, SensorManager::kSensorTypeCount> out{};
    const auto set_info = [&](SensorType t, StringRef name, f32 max_range, f32 res) {
        auto& info = out[static_cast<usize>(t)];
        info.type = t;
        info.name.assign(name);
        info.vendor.assign("keel::mobile::sim");
        info.max_range = max_range;
        info.resolution = res;
        info.min_delay_us = 5000;
        info.available = true;
        info.enabled = true;
    };

    set_info(SensorType::Accelerometer,      "Simulated 3-Axis Accelerometer", 156.9f,  0.0024f);
    set_info(SensorType::LinearAcceleration, "Simulated Linear Acceleration",  156.9f,  0.0024f);
    set_info(SensorType::Gravity,            "Simulated Gravity Vector",         9.81f, 0.001f);
    set_info(SensorType::Gyroscope,          "Simulated 3-Axis Gyroscope",      34.9f,  0.001f);
    set_info(SensorType::Magnetometer,       "Simulated Geomagnetic Sensor",  4900.0f,  0.15f);
    set_info(SensorType::RotationVector,     "Simulated 9-DOF Attitude",         1.0f,  0.0001f);
    set_info(SensorType::Barometer,          "Simulated Barometer",           1260.0f,  0.01f);
    set_info(SensorType::AmbientLight,       "Simulated Ambient Light",      65535.0f,  1.0f);
    set_info(SensorType::Proximity,          "Simulated Proximity Sensor",       5.0f,  1.0f);
    set_info(SensorType::StepCounter,        "Simulated Step Counter",      100000.0f,  1.0f);
    return out;
}

SensorSnapshot ImuSimulator::step(f64 dt_seconds, f32 sea_level_pressure_hpa) noexcept {
    const f64 safe_dt = keel::is_finite(dt_seconds) ? keel::clamp(dt_seconds, 0.0, 0.25) : 0.0;
    m_sim_time_sec += safe_dt;
    const f32 t = static_cast<f32>(m_sim_time_sec);

    f32 pitch_deg = keel::is_finite(m_config.manual_pitch_deg) ? m_config.manual_pitch_deg : 0.0f;
    f32 roll_deg  = keel::is_finite(m_config.manual_roll_deg)  ? m_config.manual_roll_deg  : 0.0f;
    f32 yaw_deg   = keel::is_finite(m_config.manual_heading_deg) ? m_config.manual_heading_deg : 0.0f;

    if (m_config.animate_motion) {
        pitch_deg += 8.5f * keel::sin(t * 0.85f) + 2.0f * keel::cos(t * 2.1f);
        roll_deg  += 18.0f * keel::sin(t * 0.55f) + 3.5f * keel::sin(t * 1.4f);
        yaw_deg    = wrap_deg_360(yaw_deg + t * 6.0f);
    } else {
        yaw_deg = wrap_deg_360(yaw_deg);
    }

    SensorSnapshot snap{};
    snap.has_data = true;
    snap.timestamp_ns = monotonic_ns();
    snap.sample_sequence = ++m_sample_sequence;

    snap.attitude.pitch_deg   = keel::clamp(pitch_deg, -90.0f, 90.0f);
    snap.attitude.roll_deg    = roll_deg;
    snap.attitude.yaw_deg     = yaw_deg;
    snap.attitude.heading_deg = wrap_deg_360(yaw_deg);
    snap.attitude_quat = euler_to_quaternion(snap.attitude.pitch_deg, snap.attitude.roll_deg, snap.attitude.yaw_deg);

    const f32 pitch_rad = snap.attitude.pitch_deg * kDegToRad;
    const f32 roll_rad  = snap.attitude.roll_deg  * kDegToRad;
    const Vec3f grav{
        kGravityStandard * keel::sin(roll_rad) * keel::cos(pitch_rad),
        -kGravityStandard * keel::sin(pitch_rad),
        kGravityStandard * keel::cos(roll_rad) * keel::cos(pitch_rad)
    };
    snap.gravity = grav;

    const f32 vib_freq = keel::is_finite(m_config.vibration_freq_hz) ? m_config.vibration_freq_hz : 0.0f;
    const f32 vib_amp  = keel::is_finite(m_config.vibration_amp_g) ? m_config.vibration_amp_g : 0.0f;
    const f32 vib_omega = 2.0f * keel::as<f32>(keel::kPi) * vib_freq;
    const f32 vib_amp_ms2 = vib_amp * kGravityStandard;
    const Vec3f lin_acc{
        vib_amp_ms2 * keel::sin(vib_omega * t) + 0.35f * vib_amp_ms2 * keel::sin(2.4f * vib_omega * t),
        vib_amp_ms2 * keel::cos(vib_omega * t * 0.9f),
        vib_amp_ms2 * 0.7f * keel::sin(vib_omega * t * 1.3f)
    };
    snap.linear_acceleration = lin_acc;
    snap.accelerometer = {grav.x + lin_acc.x, grav.y + lin_acc.y, grav.z + lin_acc.z};
    snap.g_load = snap.accelerometer.magnitude() / kGravityStandard;
    snap.slip_skid = keel::clamp(keel::sin(roll_rad) * 0.35f, -1.0f, 1.0f);

    if (m_config.animate_motion) {
        snap.gyroscope = {
            (8.5f * 0.85f * kDegToRad) * keel::cos(t * 0.85f),
            (18.0f * 0.55f * kDegToRad) * keel::cos(t * 0.55f),
            6.0f * kDegToRad
        };
    } else {
        snap.gyroscope = {0.0f, 0.0f, 0.0f};
    }

    const f32 head_rad = snap.attitude.heading_deg * kDegToRad;
    snap.magnetometer = {
        22.0f * keel::cos(head_rad) + 0.6f * keel::sin(vib_omega * t),
        22.0f * keel::sin(head_rad) + 0.6f * keel::cos(vib_omega * t),
        -42.5f + 1.2f * keel::sin(pitch_rad)
    };

    const f32 qnh = (keel::is_finite(sea_level_pressure_hpa) && sea_level_pressure_hpa > 0.0f)
        ? sea_level_pressure_hpa
        : 1013.25f;
    const f32 base_p = (keel::is_finite(m_config.sim_pressure_hpa) && m_config.sim_pressure_hpa > 0.0f)
        ? m_config.sim_pressure_hpa
        : 1013.25f;
    const f32 pressure_wave = m_config.animate_motion ? (0.45f * keel::sin(t * 0.25f)) : 0.0f;
    snap.pressure_hpa = base_p + pressure_wave;
    snap.sea_level_pressure_hpa = qnh;
    snap.barometric_altitude_meters = SensorManager::pressure_to_altitude_meters(snap.pressure_hpa, qnh);
    if (m_has_prev_alt && safe_dt > 0.0001) {
        snap.vertical_speed_mps = static_cast<f32>((snap.barometric_altitude_meters - m_prev_baro_alt_m) / safe_dt);
    }
    m_prev_baro_alt_m = snap.barometric_altitude_meters;
    m_has_prev_alt = true;

    const f32 base_lux = keel::is_finite(m_config.sim_light_lux) ? m_config.sim_light_lux : 350.0f;
    snap.ambient_light_lux = keel::max(1.0f, base_lux + 25.0f * keel::sin(t * 0.4f));
    snap.proximity_near = m_config.sim_proximity_near;
    snap.proximity_cm = m_config.sim_proximity_near ? 0.0f : 5.0f;
    if (m_config.animate_motion && keel::is_finite(t) && t >= 0.0f) {
        snap.step_count = static_cast<u64>(t * 1.6f);
    }

    return snap;
}

SensorHistoryBuffer::SensorHistoryBuffer(usize max_samples, Allocator* alloc)
    : m_max_samples(max_samples > 0 ? max_samples : kDefaultMaxSamples)
    , m_accel_x(alloc)
    , m_accel_y(alloc)
    , m_accel_z(alloc)
    , m_accel_mag(alloc)
    , m_gyro_mag(alloc)
    , m_mag_mag(alloc)
    , m_baro_alt(alloc) {
    m_accel_x.reserve(m_max_samples);
    m_accel_y.reserve(m_max_samples);
    m_accel_z.reserve(m_max_samples);
    m_accel_mag.reserve(m_max_samples);
    m_gyro_mag.reserve(m_max_samples);
    m_mag_mag.reserve(m_max_samples);
    m_baro_alt.reserve(m_max_samples);
}

void SensorHistoryBuffer::push(const SensorSnapshot& snap) {
    append_ring_sample(m_accel_x, snap.accelerometer.x, m_max_samples);
    append_ring_sample(m_accel_y, snap.accelerometer.y, m_max_samples);
    append_ring_sample(m_accel_z, snap.accelerometer.z, m_max_samples);
    const f32 norm_g = keel::clamp(
        (snap.accelerometer.magnitude() - kGravityStandard) / (2.0f * kGravityStandard),
        -1.0f,
        1.0f
    );
    append_ring_sample(m_accel_mag, norm_g, m_max_samples);
    append_ring_sample(m_gyro_mag, keel::clamp(snap.gyroscope.magnitude() / 4.0f, -1.0f, 1.0f), m_max_samples);
    append_ring_sample(m_mag_mag, snap.magnetometer.magnitude(), m_max_samples);
    append_ring_sample(m_baro_alt, snap.barometric_altitude_meters, m_max_samples);
}

void SensorHistoryBuffer::clear() noexcept {
    m_accel_x.clear();
    m_accel_y.clear();
    m_accel_z.clear();
    m_accel_mag.clear();
    m_gyro_mag.clear();
    m_mag_mag.clear();
    m_baro_alt.clear();
}

// ============================================================================
// 2. WGS-84 GNSS Route Simulator
// ============================================================================

RouteSimulator::RouteSimulator(GeoCoord center) noexcept {
    set_center(center);
}

void RouteSimulator::set_center(GeoCoord center) noexcept {
    if (!keel::is_finite(center.lat) || !keel::is_finite(center.lon)) return;
    m_center.lat = keel::clamp(center.lat, -90.0, 90.0);
    m_center.lon = keel::clamp(center.lon, -180.0, 180.0);
    m_prev_coord = m_center;
    m_has_prev = false;
}

LocationFix RouteSimulator::step(f64 dt_seconds) noexcept {
    const f64 safe_dt = keel::is_finite(dt_seconds) ? keel::clamp(dt_seconds, 0.0, 10.0) : 0.0;
    m_sim_time_sec += safe_dt;

    const f64 omega = 0.085;
    const f64 phase = m_sim_time_sec * omega;

    const f64 d_lat = 0.011 * keel::sin(phase);
    const f64 d_lon = 0.018 * keel::sin(phase * 0.5) * keel::cos(phase * 0.5);

    const GeoCoord new_coord{
        keel::clamp(m_center.lat + d_lat, -90.0, 90.0),
        keel::clamp(m_center.lon + d_lon, -180.0, 180.0)
    };

    LocationFix fix{};
    fix.coord = new_coord;
    if (m_has_prev && safe_dt > 0.001) {
        const f64 step_dist = LocationService::distance_meters(m_prev_coord, new_coord);
        if (step_dist > 0.01) {
            fix.speed_mps = static_cast<f32>(keel::clamp(step_dist / safe_dt, 0.0, 45.0));
            fix.course_deg = LocationService::bearing_degrees(m_prev_coord, new_coord);
        }
    }
    m_prev_coord = new_coord;
    m_has_prev = true;

    fix.altitude_meters = 16.0f + 4.5f * static_cast<f32>(keel::sin(m_sim_time_sec * 0.2));
    fix.horizontal_accuracy_m = 2.8f + 0.6f * static_cast<f32>(keel::cos(m_sim_time_sec * 0.35));
    fix.vertical_accuracy_m = 4.5f;
    fix.satellites_in_view = 18;
    fix.satellites_used = 12;
    fix.timestamp_ms = monotonic_ms();
    fix.has_fix = true;
    fix.is_mock = true;
    return fix;
}

// ============================================================================
// 3. Synthetic Audio Generator & 1024-Point Hann FFT Analyzer
// ============================================================================

Result<AudioSpectrumAnalysis> analyze_audio_window(ArrayRef<f32> samples, u32 sample_rate) noexcept {
    constexpr usize kFftSize = kAudioSpectrumBins * 2u;
    if (samples.size() < kFftSize || sample_rate == 0) {
        return Error{ErrorCode::InvalidArgument};
    }

    const f32* window_start = samples.data() + (samples.size() - kFftSize);
    f64 sum_sq = 0.0;
    f32 peak = 0.0f;
    ComplexF32 fft_buf[kFftSize]{};

    for (usize i = 0; i < kFftSize; ++i) {
        const f32 raw_s = window_start[i];
        const f32 s = keel::is_finite(raw_s) ? raw_s : 0.0f;
        sum_sq += static_cast<f64>(s) * static_cast<f64>(s);
        peak = keel::max(peak, keel::abs(s));

        const f32 w = 0.5f * (1.0f - keel::cos(
            2.0f * keel::as<f32>(keel::kPi) * static_cast<f32>(i) / static_cast<f32>(kFftSize - 1u)
        ));
        fft_buf[i] = {s * w, 0.0f};
    }

    AudioSpectrumAnalysis out{};
    const f32 rms = static_cast<f32>(keel::sqrt(sum_sq / static_cast<f64>(kFftSize)));
    out.rms_dbfs = keel::clamp(20.0f * keel::log10(keel::max(rms, 1e-5f)), -60.0f, 0.0f);
    out.peak_dbfs = keel::clamp(20.0f * keel::log10(keel::max(peak, 1e-5f)), -60.0f, 0.0f);
    out.stereo_meter_db[0] = out.rms_dbfs;
    out.stereo_meter_db[1] = keel::clamp(out.rms_dbfs - 1.2f, -60.0f, 0.0f);

    radix2_fft(fft_buf, kFftSize);

    const f32 inv_norm = 2.0f / static_cast<f32>(kFftSize);
    f32 max_bin_db = -120.0f;
    usize max_bin_idx = 1;

    for (usize k = 0; k < kAudioSpectrumBins; ++k) {
        const f32 mag = fft_buf[k].abs() * inv_norm;
        const f32 db = keel::clamp(20.0f * keel::log10(keel::max(mag, 1e-6f)), -110.0f, 0.0f);
        out.spectrum_db[k] = db;
        if (k > 1 && db > max_bin_db) {
            max_bin_db = db;
            max_bin_idx = k;
        }
    }

    out.dominant_peak_db = max_bin_db;
    out.dominant_freq_hz = static_cast<f32>(max_bin_idx) *
        (static_cast<f32>(sample_rate) * 0.5f) / static_cast<f32>(kAudioSpectrumBins);
    return out;
}

void AudioSignalGenerator::generate(u32 sample_rate, f64 dt_seconds, MutArrayRef<f32> out_samples) noexcept {
    if (out_samples.empty() || sample_rate == 0) return;

    const f64 safe_dt = keel::is_finite(dt_seconds) ? keel::clamp(dt_seconds, 0.0, 1.0) : 0.0;
    m_sim_time_sec += safe_dt;

    const f64 two_pi = 2.0 * keel::kPi;
    const f64 raw_f0 = keel::is_finite(m_freq_hz) ? static_cast<f64>(m_freq_hz) : 1000.0;
    const f64 f0 = keel::clamp(raw_f0, 20.0, static_cast<f64>(sample_rate) * 0.45);
    const f64 phase_step = two_pi * f0 / static_cast<f64>(sample_rate);
    const f32 safe_noise_db = keel::is_finite(m_noise_db) ? keel::clamp(m_noise_db, -120.0f, 0.0f) : -52.0f;
    const f32 noise_amp = keel::pow(10.0f, safe_noise_db / 20.0f);
    const f32 am_mod = 0.65f + 0.25f * keel::sin(static_cast<f32>(m_sim_time_sec * 2.2));

    for (usize i = 0; i < out_samples.size(); ++i) {
        m_rng_state = m_rng_state * 1664525u + 1013904223u;
        const f32 white = (static_cast<f32>(m_rng_state & 0xFFFFu) / 32768.0f) - 1.0f;

        const f32 s1 = 0.48f * am_mod * static_cast<f32>(keel::sin(m_phase));
        const f32 s2 = 0.14f * static_cast<f32>(keel::sin(m_phase * 2.0));
        const f32 s3 = 0.06f * static_cast<f32>(keel::sin(m_phase * 3.0));
        out_samples[i] = keel::clamp(s1 + s2 + s3 + white * noise_amp, -1.0f, 1.0f);

        m_phase += phase_step;
        if (m_phase > two_pi) m_phase -= two_pi;
    }
}

// ============================================================================
// 4. Procedural Optical Test Camera & RGB Frame Histogram / RGBA Utilities
// ============================================================================

StaticArray<CameraDeviceInfo, 2> make_simulated_cameras() noexcept {
    StaticArray<CameraDeviceInfo, 2> out{};

    out[0].device_index = 0;
    out[0].name = FixedString<64>("Optical Test Camera (Rear 1x)");
    out[0].facing = CameraFacing::Back;
    out[0].sensor_orientation_deg = 90;
    out[0].has_flash_unit = true;
    out[0].preferred_width = 360;
    out[0].preferred_height = 480;
    out[0].preferred_fps = 60.0f;
    out[0].is_synthetic = true;

    out[1].device_index = 1;
    out[1].name = FixedString<64>("Optical Test Camera (Front Selfie)");
    out[1].facing = CameraFacing::Front;
    out[1].sensor_orientation_deg = 270;
    out[1].has_flash_unit = false;
    out[1].preferred_width = 360;
    out[1].preferred_height = 480;
    out[1].preferred_fps = 60.0f;
    out[1].is_synthetic = true;

    return out;
}

Result<CameraFrameStats> compute_frame_stats(ByteRef rgb, u32 width, u32 height) noexcept {
    const usize pixel_count = static_cast<usize>(width) * static_cast<usize>(height);
    if (width == 0 || height == 0 || rgb.size() < pixel_count * 3u) {
        return Error{ErrorCode::InvalidArgument};
    }

    CameraFrameStats stats{};
    stats.width = width;
    stats.height = height;

    f64 sum_luma = 0.0;
    f64 sum_luma_sq = 0.0;
    const u8* src = rgb.data();

    for (usize i = 0; i < pixel_count; ++i) {
        const u8 r = src[i * 3u + 0];
        const u8 g = src[i * 3u + 1];
        const u8 b = src[i * 3u + 2];

        const u32 luma_u = (77u * static_cast<u32>(r) +
                            150u * static_cast<u32>(g) +
                            29u * static_cast<u32>(b)) >> 8;
        const u8 luma = static_cast<u8>(keel::min<u32>(luma_u, 255u));

        stats.hist_r[r]++;
        stats.hist_g[g]++;
        stats.hist_b[b]++;
        stats.hist_luma[luma]++;

        const f64 lf = static_cast<f64>(luma);
        sum_luma += lf;
        sum_luma_sq += lf * lf;
    }

    const f64 mean = sum_luma / static_cast<f64>(pixel_count);
    const f64 variance = keel::max(0.0, (sum_luma_sq / static_cast<f64>(pixel_count)) - (mean * mean));
    stats.mean_luminance = static_cast<f32>(mean);
    stats.contrast_rms = static_cast<f32>(keel::sqrt(variance));
    return stats;
}

Error rgb_to_rgba(ByteRef rgb, u32 width, u32 height, MutArrayRef<u32> out_rgba) noexcept {
    const usize pixel_count = static_cast<usize>(width) * static_cast<usize>(height);
    if (width == 0 || height == 0 || rgb.size() < pixel_count * 3u || out_rgba.size() < pixel_count) {
        return Error{ErrorCode::InvalidArgument};
    }

    const u8* src = rgb.data();
    for (usize i = 0; i < pixel_count; ++i) {
        const u8 r = src[i * 3u + 0];
        const u8 g = src[i * 3u + 1];
        const u8 b = src[i * 3u + 2];
        out_rgba[i] = 0xFF000000u |
                      (static_cast<u32>(b) << 16) |
                      (static_cast<u32>(g) << 8) |
                      static_cast<u32>(r);
    }
    return Error::ok();
}

Error ProceduralCamera::render_rgb_frame(
    u32 width,
    u32 height,
    f64 dt_seconds,
    CameraFacing facing,
    Vec2f focus_point,
    f32 exposure_ev,
    f32 zoom_factor,
    bool torch_enabled,
    MutByteRef out_rgb
) noexcept {
    const usize total_bytes = static_cast<usize>(width) * static_cast<usize>(height) * 3u;
    if (width == 0 || height == 0 || out_rgb.size() < total_bytes) {
        return Error{ErrorCode::InvalidArgument};
    }

    const f64 safe_dt = keel::is_finite(dt_seconds) ? keel::clamp(dt_seconds, 0.0, 0.25) : 0.0;
    m_sim_time_sec += safe_dt;

    const bool is_front = (facing == CameraFacing::Front);
    const f32 safe_ev = keel::is_finite(exposure_ev) ? keel::clamp(exposure_ev, -3.0f, 3.0f) : 0.0f;
    const f32 ev_gain = keel::pow(2.0f, safe_ev * 0.5f) * (torch_enabled ? 1.25f : 1.0f);
    const f32 zoom = keel::is_finite(zoom_factor) ? keel::clamp(zoom_factor, 1.0f, 8.0f) : 1.0f;
    const f32 fx = keel::is_finite(focus_point.x) ? keel::clamp(focus_point.x, 0.05f, 0.95f) : 0.5f;
    const f32 fy = keel::is_finite(focus_point.y) ? keel::clamp(focus_point.y, 0.05f, 0.95f) : 0.5f;
    const f32 t = static_cast<f32>(m_sim_time_sec);

    const f32 target_cx = 0.5f + 0.22f * keel::cos(t * 0.9f) * (is_front ? -1.0f : 1.0f);
    const f32 target_cy = 0.46f + 0.16f * keel::sin(t * 1.3f);

    static constexpr u8 kBars[7][3] = {
        {215, 215, 215},
        {215, 215,  24},
        { 24, 215, 215},
        { 24, 215,  24},
        {215,  24, 215},
        {215,  24,  24},
        { 24,  24, 215}
    };

    const f32 inv_w = 1.0f / static_cast<f32>(width);
    const f32 inv_h = 1.0f / static_cast<f32>(height);
    const f32 aspect = static_cast<f32>(width) / static_cast<f32>(height);

    for (u32 y = 0; y < height; ++y) {
        const f32 v_raw = (static_cast<f32>(y) + 0.5f) * inv_h;
        const f32 v = (v_raw - fy) / zoom + fy;
        u8* row_ptr = out_rgb.data() + static_cast<usize>(y) * static_cast<usize>(width) * 3u;

        for (u32 x = 0; x < width; ++x) {
            const f32 u_raw = (static_cast<f32>(x) + 0.5f) * inv_w;
            const f32 u = (u_raw - fx) / zoom + fx;

            f32 r = 24.0f;
            f32 g = 28.0f;
            f32 b = 36.0f;

            if (v < 0.20f) {
                const i32 bar_idx = keel::clamp(static_cast<i32>(u * 7.0f), 0, 6);
                const i32 idx = is_front ? (6 - bar_idx) : bar_idx;
                r = static_cast<f32>(kBars[idx][0]);
                g = static_cast<f32>(kBars[idx][1]);
                b = static_cast<f32>(kBars[idx][2]);
            } else if (v > 0.85f) {
                const f32 luma = keel::clamp(u * 255.0f, 0.0f, 255.0f);
                r = luma;
                g = luma;
                b = luma;
            } else {
                const f32 sky = 1.0f - (v - 0.20f) / 0.65f;
                r = 26.0f + 38.0f * sky;
                g = 34.0f + 56.0f * sky;
                b = 48.0f + 85.0f * sky;

                const f32 gx = keel::fmod(u * 12.0f + 100.0f, 1.0f);
                const f32 gy = keel::fmod(v * 16.0f + 100.0f, 1.0f);
                if (gx < 0.035f || gy < 0.035f) {
                    r += 18.0f;
                    g += 24.0f;
                    b += 30.0f;
                }

                const f32 dx = (u - target_cx) * aspect;
                const f32 dy = (v - target_cy);
                const f32 dist = keel::sqrt(dx * dx + dy * dy);
                if (dist < 0.16f) {
                    const f32 angle = keel::atan2(dy, dx) + t * 0.6f;
                    const f32 spoke = keel::cos(angle * 12.0f);
                    const f32 star_val = (spoke > 0.0f) ? 225.0f : 42.0f;
                    const f32 ring_edge = keel::abs(dist - 0.155f);
                    if (ring_edge < 0.006f) {
                        r = 46.0f;
                        g = 215.0f;
                        b = 145.0f;
                    } else if (dist < 0.02f) {
                        r = 245.0f;
                        g = 90.0f;
                        b = 75.0f;
                    } else {
                        r = star_val * (is_front ? 0.88f : 1.0f);
                        g = star_val * 0.95f;
                        b = star_val;
                    }
                }
            }

            const f32 vig_dx = (u_raw - 0.5f) * 1.35f;
            const f32 vig_dy = (v_raw - 0.5f) * 1.35f;
            const f32 vig = keel::clamp(1.0f - 0.28f * (vig_dx * vig_dx + vig_dy * vig_dy), 0.55f, 1.0f);

            row_ptr[x * 3u + 0] = clamp_byte_f32(r * vig * ev_gain);
            row_ptr[x * 3u + 1] = clamp_byte_f32(g * vig * ev_gain);
            row_ptr[x * 3u + 2] = clamp_byte_f32(b * vig * ev_gain);
        }
    }
    return Error::ok();
}

SafeAreaInsets simulated_cutout_insets(ScreenOrientation orientation) noexcept {
    if (orientation == ScreenOrientation::Portrait ||
        orientation == ScreenOrientation::PortraitUpsideDown) {
        return SafeAreaInsets{28.0f, 0.0f, 16.0f, 0.0f};
    }
    return SafeAreaInsets{0.0f, 28.0f, 14.0f, 28.0f};
}

} // namespace keel::mobile::sim

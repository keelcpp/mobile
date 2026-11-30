#pragma once

#include "keel/array.h"
#include "keel/error.h"
#include "keel/mobile/audio.h"
#include "keel/mobile/camera.h"
#include "keel/mobile/location.h"
#include "keel/mobile/sensors.h"
#include "keel/mobile/system.h"
#include "keel/result.h"
#include "keel/static_array.h"

namespace keel::mobile::sim {

// ============================================================================
// 1. IMU, Barometer & Environmental Sensor Simulator + Rolling History
// ============================================================================

struct SensorSimConfig {
    bool animate_motion = true;
    f32 manual_pitch_deg = 0.0f;
    f32 manual_roll_deg = 0.0f;
    f32 manual_heading_deg = 0.0f;
    f32 vibration_freq_hz = 18.0f;
    f32 vibration_amp_g = 0.15f;
    f32 sim_pressure_hpa = 1013.25f;
    f32 sim_light_lux = 350.0f;
    bool sim_proximity_near = false;
};

[[nodiscard]] StaticArray<SensorInfo, SensorManager::kSensorTypeCount> make_simulated_sensor_infos() noexcept;

class ImuSimulator {
public:
    ImuSimulator() noexcept = default;
    explicit ImuSimulator(const SensorSimConfig& cfg) noexcept : m_config(cfg) {}

    [[nodiscard]] SensorSimConfig& config() noexcept KEEL_LIFETIMEBOUND { return m_config; }
    [[nodiscard]] const SensorSimConfig& config() const noexcept KEEL_LIFETIMEBOUND { return m_config; }

    [[nodiscard]] SensorSnapshot step(f64 dt_seconds, f32 sea_level_pressure_hpa = 1013.25f) noexcept;
    void reset() noexcept {
        m_sim_time_sec = 0.0;
        m_sample_sequence = 0;
        m_prev_baro_alt_m = 0.0f;
        m_has_prev_alt = false;
    }

private:
    SensorSimConfig m_config{};
    f64 m_sim_time_sec = 0.0;
    u64 m_sample_sequence = 0;
    f32 m_prev_baro_alt_m = 0.0f;
    bool m_has_prev_alt = false;
};

class SensorHistoryBuffer {
public:
    static constexpr usize kDefaultMaxSamples = 1024;

    explicit SensorHistoryBuffer(usize max_samples = kDefaultMaxSamples, Allocator* alloc = nullptr);

    void push(const SensorSnapshot& snap);
    void clear() noexcept;

    [[nodiscard]] ArrayRef<f32> accel_x() const noexcept KEEL_LIFETIMEBOUND { return m_accel_x; }
    [[nodiscard]] ArrayRef<f32> accel_y() const noexcept KEEL_LIFETIMEBOUND { return m_accel_y; }
    [[nodiscard]] ArrayRef<f32> accel_z() const noexcept KEEL_LIFETIMEBOUND { return m_accel_z; }
    [[nodiscard]] ArrayRef<f32> accel_magnitude() const noexcept KEEL_LIFETIMEBOUND { return m_accel_mag; }
    [[nodiscard]] ArrayRef<f32> gyro_magnitude() const noexcept KEEL_LIFETIMEBOUND { return m_gyro_mag; }
    [[nodiscard]] ArrayRef<f32> mag_magnitude() const noexcept KEEL_LIFETIMEBOUND { return m_mag_mag; }
    [[nodiscard]] ArrayRef<f32> baro_altitude() const noexcept KEEL_LIFETIMEBOUND { return m_baro_alt; }

private:
    usize m_max_samples = kDefaultMaxSamples;
    Array<f32> m_accel_x;
    Array<f32> m_accel_y;
    Array<f32> m_accel_z;
    Array<f32> m_accel_mag;
    Array<f32> m_gyro_mag;
    Array<f32> m_mag_mag;
    Array<f32> m_baro_alt;
};

// ============================================================================
// 2. WGS-84 GNSS Route Simulator
// ============================================================================

class RouteSimulator {
public:
    explicit RouteSimulator(GeoCoord center = GeoCoord{0.0, 0.0}) noexcept;

    void set_center(GeoCoord center) noexcept;
    [[nodiscard]] GeoCoord center() const noexcept { return m_center; }

    [[nodiscard]] LocationFix step(f64 dt_seconds) noexcept;

private:
    GeoCoord m_center{0.0, 0.0};
    GeoCoord m_prev_coord{0.0, 0.0};
    f64 m_sim_time_sec = 0.0;
    bool m_has_prev = false;
};

// ============================================================================
// 3. Synthetic Multi-Harmonic Audio Generator & 1024-Point Hann FFT Analyzer
// ============================================================================

inline constexpr usize kAudioSpectrumBins = 512;

struct AudioSpectrumAnalysis {
    StaticArray<f32, kAudioSpectrumBins> spectrum_db{};
    StaticArray<f32, 2> stereo_meter_db{-60.0f, -60.0f};
    f32 rms_dbfs = -60.0f;
    f32 peak_dbfs = -60.0f;
    f32 dominant_freq_hz = 0.0f;
    f32 dominant_peak_db = -120.0f;
};

[[nodiscard]] Result<AudioSpectrumAnalysis> analyze_audio_window(ArrayRef<f32> samples, u32 sample_rate) noexcept;

class AudioSignalGenerator {
public:
    AudioSignalGenerator() noexcept = default;

    void set_fundamental_hz(f32 freq_hz) noexcept { m_freq_hz = freq_hz; }
    [[nodiscard]] f32 fundamental_hz() const noexcept { return m_freq_hz; }

    void set_noise_floor_db(f32 noise_db) noexcept { m_noise_db = noise_db; }
    [[nodiscard]] f32 noise_floor_db() const noexcept { return m_noise_db; }

    void generate(u32 sample_rate, f64 dt_seconds, MutArrayRef<f32> out_samples) noexcept;
    void generate(u32 sample_rate, MutArrayRef<f32> out_samples) noexcept {
        generate(sample_rate, 0.0, out_samples);
    }

private:
    f32 m_freq_hz = 1000.0f;
    f32 m_noise_db = -52.0f;
    f64 m_phase = 0.0;
    f64 m_sim_time_sec = 0.0;
    u32 m_rng_state = 0x12345678u;
};

// ============================================================================
// 4. Procedural Optical Test Camera & RGB Frame Histogram / RGBA Utilities
// ============================================================================

struct CameraFrameStats {
    u32 width = 0;
    u32 height = 0;
    f32 mean_luminance = 0.0f; // Average luminance [0..255]
    f32 contrast_rms = 0.0f;   // RMS contrast
    StaticArray<u32, 256> hist_luma{};
    StaticArray<u32, 256> hist_r{};
    StaticArray<u32, 256> hist_g{};
    StaticArray<u32, 256> hist_b{};
};

[[nodiscard]] StaticArray<CameraDeviceInfo, 2> make_simulated_cameras() noexcept;

[[nodiscard]] Result<CameraFrameStats> compute_frame_stats(ByteRef rgb, u32 width, u32 height) noexcept;
[[nodiscard]] Error rgb_to_rgba(ByteRef rgb, u32 width, u32 height, MutArrayRef<u32> out_rgba) noexcept;

class ProceduralCamera {
public:
    ProceduralCamera() noexcept = default;

    [[nodiscard]] Error render_rgb_frame(
        u32 width,
        u32 height,
        f64 dt_seconds,
        CameraFacing facing,
        Vec2f focus_point,
        f32 exposure_ev,
        f32 zoom_factor,
        bool torch_enabled,
        MutByteRef out_rgb
    ) noexcept;

private:
    f64 m_sim_time_sec = 0.0;
};

// ============================================================================
// 5. Simulated Display Cutout / Safe-Area Helper
// ============================================================================

[[nodiscard]] SafeAreaInsets simulated_cutout_insets(ScreenOrientation orientation) noexcept;

} // namespace keel::mobile::sim

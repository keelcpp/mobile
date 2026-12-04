#include "keel/mobile/sensors.h"

#include "keel/algo.h"
#include "keel/math.h"
#include "keel/memory.h"
#include "keel/time.h"

#ifdef __ANDROID__
#include <android/looper.h>
#include <android/sensor.h>
#endif

namespace keel::mobile {

f32 Vec3f::magnitude() const noexcept {
    return keel::sqrt(x * x + y * y + z * z);
}

namespace {

#ifdef __ANDROID__
constexpr f32 kGravityStandard = 9.80665f;
#endif
constexpr f32 kRadToDeg = 180.0f / keel::as<f32>(keel::kPi);
constexpr f32 kDegToRad = keel::as<f32>(keel::kPi) / 180.0f;

[[nodiscard]] f32 wrap_deg_360(f32 deg) noexcept {
    if (!keel::is_finite(deg)) return 0.0f;
    f32 w = keel::fmod(deg, 360.0f);
    if (w < 0.0f) w += 360.0f;
    if (w >= 360.0f) w = 0.0f;
    return w;
}

#ifdef __ANDROID__
[[nodiscard]] constexpr i32 rate_to_delay_us(SensorRate rate) noexcept {
    switch (rate) {
        case SensorRate::Ui:      return 60000;
        case SensorRate::Normal:  return 20000;
        case SensorRate::Game:    return 10000;
        case SensorRate::Fastest: return 5000;
    }
    return 10000;
}
#endif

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

#ifdef __ANDROID__
constexpr i32 kAndroidTypeAccelerometer      = ASENSOR_TYPE_ACCELEROMETER;
constexpr i32 kAndroidTypeMagneticField      = ASENSOR_TYPE_MAGNETIC_FIELD;
constexpr i32 kAndroidTypeGyroscope          = ASENSOR_TYPE_GYROSCOPE;
constexpr i32 kAndroidTypeLight              = ASENSOR_TYPE_LIGHT;
constexpr i32 kAndroidTypePressure           = 6;
constexpr i32 kAndroidTypeProximity          = ASENSOR_TYPE_PROXIMITY;
constexpr i32 kAndroidTypeGravity            = 9;
constexpr i32 kAndroidTypeLinearAcceleration = 10;
constexpr i32 kAndroidTypeRotationVector     = 11;
constexpr i32 kAndroidTypeStepCounter        = 19;

[[nodiscard]] i32 to_android_sensor_type(SensorType type) noexcept {
    switch (type) {
        case SensorType::Accelerometer:      return kAndroidTypeAccelerometer;
        case SensorType::LinearAcceleration: return kAndroidTypeLinearAcceleration;
        case SensorType::Gravity:            return kAndroidTypeGravity;
        case SensorType::Gyroscope:          return kAndroidTypeGyroscope;
        case SensorType::Magnetometer:       return kAndroidTypeMagneticField;
        case SensorType::RotationVector:     return kAndroidTypeRotationVector;
        case SensorType::Barometer:          return kAndroidTypePressure;
        case SensorType::AmbientLight:       return kAndroidTypeLight;
        case SensorType::Proximity:          return kAndroidTypeProximity;
        case SensorType::StepCounter:        return kAndroidTypeStepCounter;
    }
    return -1;
}
#endif

} // namespace

struct SensorManager::AndroidImpl {
#ifdef __ANDROID__
    ASensorManager* manager = nullptr;
    ALooper* looper = nullptr;
    ASensorEventQueue* queue = nullptr;
    StaticArray<const ASensor*, kSensorTypeCount> sensors{};
    Vec3f filtered_accel{0.0f, kGravityStandard, 0.0f};
    bool has_filtered_accel = false;
    i64 last_accel_timestamp_ns = 0;
    i64 last_baro_timestamp_ns = 0;
    f32 prev_baro_altitude_meters = 0.0f;
    bool has_prev_baro_altitude = false;
    u64 initial_step_offset = 0;
    bool has_initial_steps = false;
#else
    u8 unused = 0;
#endif
};

SensorManager::SensorManager(Allocator* alloc)
    : m_alloc(alloc ? alloc : default_allocator()) {
    for (usize i = 0; i < kSensorTypeCount; ++i) {
        m_infos[i].type = static_cast<SensorType>(i);
    }
    m_android = m_alloc->create<AndroidImpl>();
}

SensorManager::~SensorManager() noexcept {
    shutdown();
    if (m_android && m_alloc) {
        m_alloc->destroy(m_android);
        m_android = nullptr;
    }
}

SensorManager::SensorManager(SensorManager&& other) noexcept
    : m_alloc(other.m_alloc)
    , m_infos(other.m_infos)
    , m_snapshot(other.m_snapshot)
    , m_rate(other.m_rate)
    , m_attitude_ref(other.m_attitude_ref)
    , m_screen_orientation(other.m_screen_orientation)
    , m_measured_sample_rate_hz(other.m_measured_sample_rate_hz)
    , m_has_attitude_tare(other.m_has_attitude_tare)
    , m_pitch_tare_deg(other.m_pitch_tare_deg)
    , m_roll_tare_deg(other.m_roll_tare_deg)
    , m_raw_untared_pitch_deg(other.m_raw_untared_pitch_deg)
    , m_raw_untared_roll_deg(other.m_raw_untared_roll_deg)
    , m_sea_level_pressure_hpa(other.m_sea_level_pressure_hpa)
    , m_initialized(other.m_initialized)
    , m_paused(other.m_paused)
    , m_has_hardware_backend(other.m_has_hardware_backend)
    , m_android(other.m_android) {
    other.m_android = nullptr;
    other.m_initialized = false;
    other.m_has_hardware_backend = false;
}

SensorManager& SensorManager::operator=(SensorManager&& other) noexcept {
    if (this != &other) {
        shutdown();
        if (m_android && m_alloc) {
            m_alloc->destroy(m_android);
        }
        m_alloc = other.m_alloc;
        m_infos = other.m_infos;
        m_snapshot = other.m_snapshot;
        m_rate = other.m_rate;
        m_attitude_ref = other.m_attitude_ref;
        m_screen_orientation = other.m_screen_orientation;
        m_measured_sample_rate_hz = other.m_measured_sample_rate_hz;
        m_has_attitude_tare = other.m_has_attitude_tare;
        m_pitch_tare_deg = other.m_pitch_tare_deg;
        m_roll_tare_deg = other.m_roll_tare_deg;
        m_raw_untared_pitch_deg = other.m_raw_untared_pitch_deg;
        m_raw_untared_roll_deg = other.m_raw_untared_roll_deg;
        m_sea_level_pressure_hpa = other.m_sea_level_pressure_hpa;
        m_initialized = other.m_initialized;
        m_paused = other.m_paused;
        m_has_hardware_backend = other.m_has_hardware_backend;
        m_android = other.m_android;

        other.m_android = nullptr;
        other.m_initialized = false;
        other.m_has_hardware_backend = false;
    }
    return *this;
}

Error SensorManager::initialize() {
    if (m_initialized) return Error::ok();

    if (!m_android) {
        if (!m_alloc) m_alloc = default_allocator();
        m_android = m_alloc->create<AndroidImpl>();
        if (!m_android) return Error{ErrorCode::OutOfRange};
    }

    for (usize i = 0; i < kSensorTypeCount; ++i) {
        m_infos[i].type = static_cast<SensorType>(i);
    }

#ifdef __ANDROID__
#if __ANDROID_API__ >= 26
    m_android->manager = ASensorManager_getInstanceForPackage("io.keelcpp.mobile");
#else
    m_android->manager = ASensorManager_getInstance();
#endif
    if (m_android->manager) {
        m_android->looper = ALooper_forThread();
        if (!m_android->looper) {
            m_android->looper = ALooper_prepare(ALOOPER_PREPARE_ALLOW_NON_CALLBACKS);
        }
        m_android->queue = ASensorManager_createEventQueue(
            m_android->manager,
            m_android->looper,
            ALOOPER_POLL_CALLBACK,
            nullptr,
            nullptr
        );

        if (m_android->queue) {
            m_has_hardware_backend = true;
            const i32 delay_us = rate_to_delay_us(m_rate);

            for (usize i = 0; i < kSensorTypeCount; ++i) {
                const auto st = static_cast<SensorType>(i);
                const i32 android_type = to_android_sensor_type(st);
                const ASensor* s = ASensorManager_getDefaultSensor(m_android->manager, android_type);
                m_android->sensors[i] = s;

                auto& info = m_infos[i];
                if (s) {
                    if (const char* sname = ASensor_getName(s)) {
                        info.name.assign(StringRef(sname));
                    }
                    if (const char* svend = ASensor_getVendor(s)) {
                        info.vendor.assign(StringRef(svend));
                    } else {
                        info.vendor.assign("Android NDK");
                    }
                    info.resolution = ASensor_getResolution(s);
                    info.min_delay_us = ASensor_getMinDelay(s);
                    info.available = true;
                    if (ASensorEventQueue_enableSensor(m_android->queue, s) >= 0) {
                        const i32 target_us = keel::max(delay_us, info.min_delay_us);
                        ASensorEventQueue_setEventRate(m_android->queue, s, target_us);
                        info.enabled = true;
                    }
                } else {
                    info.available = false;
                    info.enabled = false;
                }
            }
        }
    }
#endif

    m_initialized = true;
    return Error::ok();
}

void SensorManager::shutdown() noexcept {
    if (!m_initialized) return;

#ifdef __ANDROID__
    if (m_android && m_android->manager && m_android->queue) {
        for (usize i = 0; i < kSensorTypeCount; ++i) {
            if (m_android->sensors[i] && m_infos[i].enabled) {
                ASensorEventQueue_disableSensor(m_android->queue, m_android->sensors[i]);
            }
            m_android->sensors[i] = nullptr;
        }
        ASensorManager_destroyEventQueue(m_android->manager, m_android->queue);
        m_android->queue = nullptr;
    }
#endif

    m_initialized = false;
}

void SensorManager::register_sensor_infos(ArrayRef<SensorInfo> infos) noexcept {
    for (usize i = 0; i < infos.size(); ++i) {
        const usize idx = as<usize>(keel::to_underlying(infos[i].type));
        if (idx < kSensorTypeCount) {
            m_infos[idx] = infos[i];
        }
    }
}

void SensorManager::set_paused(bool paused) noexcept {
    if (m_paused == paused) return;
    m_paused = paused;

#ifdef __ANDROID__
    if (m_android && m_android->queue) {
        const i32 delay_us = rate_to_delay_us(m_rate);
        for (usize i = 0; i < kSensorTypeCount; ++i) {
            const ASensor* s = m_android->sensors[i];
            if (!s || !m_infos[i].enabled) continue;
            if (paused) {
                ASensorEventQueue_disableSensor(m_android->queue, s);
            } else {
                ASensorEventQueue_enableSensor(m_android->queue, s);
                ASensorEventQueue_setEventRate(m_android->queue, s, keel::max(delay_us, m_infos[i].min_delay_us));
            }
        }
    }
#endif
}

Error SensorManager::set_sensor_enabled(SensorType type, bool enabled) noexcept {
    const auto idx = as<usize>(keel::to_underlying(type));
    if (idx >= kSensorTypeCount) return Error{ErrorCode::InvalidArgument};

    auto& info = m_infos[idx];
    if (!info.available) return Error{ErrorCode::NotSupported};
    info.enabled = enabled;

#ifdef __ANDROID__
    if (m_android && m_android->queue && m_android->sensors[idx] && !m_paused) {
        if (enabled) {
            ASensorEventQueue_enableSensor(m_android->queue, m_android->sensors[idx]);
            const i32 delay_us = keel::max(rate_to_delay_us(m_rate), info.min_delay_us);
            ASensorEventQueue_setEventRate(m_android->queue, m_android->sensors[idx], delay_us);
        } else {
            ASensorEventQueue_disableSensor(m_android->queue, m_android->sensors[idx]);
        }
    }
#endif
    return Error::ok();
}

bool SensorManager::is_sensor_enabled(SensorType type) const noexcept {
    const auto idx = as<usize>(keel::to_underlying(type));
    return idx < kSensorTypeCount ? m_infos[idx].enabled : false;
}

bool SensorManager::is_sensor_available(SensorType type) const noexcept {
    const auto idx = as<usize>(keel::to_underlying(type));
    return idx < kSensorTypeCount ? m_infos[idx].available : false;
}

void SensorManager::set_sampling_rate(SensorRate rate) noexcept {
    m_rate = rate;
#ifdef __ANDROID__
    if (m_android && m_android->queue && !m_paused) {
        const i32 delay_us = rate_to_delay_us(m_rate);
        for (usize i = 0; i < kSensorTypeCount; ++i) {
            if (m_android->sensors[i] && m_infos[i].enabled) {
                ASensorEventQueue_setEventRate(
                    m_android->queue,
                    m_android->sensors[i],
                    keel::max(delay_us, m_infos[i].min_delay_us)
                );
            }
        }
    }
#endif
}

f32 SensorManager::estimated_sample_rate_hz() const noexcept {
    if (m_has_hardware_backend && m_measured_sample_rate_hz >= 5.0f) {
        return m_measured_sample_rate_hz;
    }
    switch (m_rate) {
        case SensorRate::Ui:      return 16.6f;
        case SensorRate::Normal:  return 50.0f;
        case SensorRate::Game:    return 100.0f;
        case SensorRate::Fastest: return 200.0f;
    }
    return 100.0f;
}

void SensorManager::set_sea_level_pressure_hpa(f32 qnh_hpa) noexcept {
    if (keel::is_finite(qnh_hpa) && qnh_hpa > 0.0f) {
        m_sea_level_pressure_hpa = qnh_hpa;
    }
}

void SensorManager::update_frame(f64 dt_seconds) {
    if (m_paused || !keel::is_finite(dt_seconds)) return;
    if (m_has_hardware_backend) {
        poll_android_sensors();
    }
}

void SensorManager::push_snapshot(const SensorSnapshot& snap) noexcept {
    if (m_paused) return;
    m_snapshot = snap;
    m_snapshot.has_data = true;
    m_raw_untared_pitch_deg = snap.attitude.pitch_deg;
    m_raw_untared_roll_deg  = snap.attitude.roll_deg;
    m_snapshot.attitude.pitch_deg = keel::clamp(
        m_raw_untared_pitch_deg - (m_has_attitude_tare ? m_pitch_tare_deg : 0.0f),
        -90.0f,
        90.0f
    );
    m_snapshot.attitude.roll_deg = m_raw_untared_roll_deg - (m_has_attitude_tare ? m_roll_tare_deg : 0.0f);
    m_snapshot.attitude.heading_deg = wrap_deg_360(m_snapshot.attitude.heading_deg);
    m_snapshot.attitude_quat = euler_to_quaternion(
        m_snapshot.attitude.pitch_deg,
        m_snapshot.attitude.roll_deg,
        m_snapshot.attitude.yaw_deg
    );
    m_snapshot.sea_level_pressure_hpa = m_sea_level_pressure_hpa;
    if (m_snapshot.pressure_hpa > 0.0f) {
        m_snapshot.barometric_altitude_meters =
            pressure_to_altitude_meters(m_snapshot.pressure_hpa, m_sea_level_pressure_hpa);
    }
}

void SensorManager::poll_android_sensors() {
#ifdef __ANDROID__
    if (!m_android || !m_android->queue) return;

    ASensorEvent ev{};
    bool got_event = false;

    const ScreenOrientation orient = m_screen_orientation;
    const auto remap_to_screen = [orient](f32 x, f32 y, f32 z) noexcept -> Vec3f {
        switch (orient) {
            case ScreenOrientation::LandscapeLeft:      return {-y,  x, z};
            case ScreenOrientation::LandscapeRight:     return { y, -x, z};
            case ScreenOrientation::PortraitUpsideDown: return {-x, -y, z};
            default:                                    return { x,  y, z};
        }
    };

    const bool has_accelerometer = m_infos[as<usize>(keel::to_underlying(SensorType::Accelerometer))].available;

    while (ASensorEventQueue_getEvents(m_android->queue, &ev, 1) > 0) {
        got_event = true;
        m_snapshot.has_data = true;
        m_snapshot.timestamp_ns = as<u64>(ev.timestamp);

        switch (ev.type) {
            case kAndroidTypeAccelerometer: {
                m_snapshot.accelerometer = remap_to_screen(ev.acceleration.x, ev.acceleration.y, ev.acceleration.z);
                m_snapshot.g_load = m_snapshot.accelerometer.magnitude() / kGravityStandard;
                m_snapshot.slip_skid = keel::clamp(-m_snapshot.accelerometer.x / kGravityStandard, -1.0f, 1.0f);

                f32 dt_accel = 0.01f;
                if (m_android->last_accel_timestamp_ns > 0 && ev.timestamp > m_android->last_accel_timestamp_ns) {
                    const f32 raw_dt = as<f32>(ev.timestamp - m_android->last_accel_timestamp_ns) * 1e-9f;
                    if (raw_dt >= 0.0005f && raw_dt <= 0.25f) {
                        dt_accel = raw_dt;
                        const f32 inst_rate_hz = keel::clamp(1.0f / raw_dt, 5.0f, 500.0f);
                        m_measured_sample_rate_hz = (m_measured_sample_rate_hz <= 0.0f)
                            ? inst_rate_hz
                            : (m_measured_sample_rate_hz + 0.05f * (inst_rate_hz - m_measured_sample_rate_hz));
                    }
                }
                m_android->last_accel_timestamp_ns = ev.timestamp;

                constexpr f32 kFilterTauSec = 0.035f;
                const f32 alpha = dt_accel / (kFilterTauSec + dt_accel);
                if (!m_android->has_filtered_accel) {
                    m_android->filtered_accel = m_snapshot.accelerometer;
                    m_android->has_filtered_accel = true;
                } else {
                    m_android->filtered_accel.x += alpha * (m_snapshot.accelerometer.x - m_android->filtered_accel.x);
                    m_android->filtered_accel.y += alpha * (m_snapshot.accelerometer.y - m_android->filtered_accel.y);
                    m_android->filtered_accel.z += alpha * (m_snapshot.accelerometer.z - m_android->filtered_accel.z);
                }

                const Vec3f& g = m_android->filtered_accel;
                const f32 xy_mag = keel::sqrt(g.x * g.x + g.y * g.y);
                const f32 yz_mag = keel::sqrt(g.y * g.y + g.z * g.z);
                if (m_attitude_ref == AttitudeReference::Handheld) {
                    m_raw_untared_pitch_deg = keel::clamp(keel::atan2(-g.z, xy_mag) * kRadToDeg, -90.0f, 90.0f);
                } else {
                    m_raw_untared_pitch_deg = keel::clamp(keel::atan2(g.y, g.z) * kRadToDeg, -90.0f, 90.0f);
                }
                m_raw_untared_roll_deg = keel::atan2(-g.x, yz_mag) * kRadToDeg;
                m_snapshot.attitude.pitch_deg = keel::clamp(
                    m_raw_untared_pitch_deg - (m_has_attitude_tare ? m_pitch_tare_deg : 0.0f),
                    -90.0f,
                    90.0f
                );
                m_snapshot.attitude.roll_deg = m_raw_untared_roll_deg - (m_has_attitude_tare ? m_roll_tare_deg : 0.0f);
                m_snapshot.attitude_quat = euler_to_quaternion(
                    m_snapshot.attitude.pitch_deg,
                    m_snapshot.attitude.roll_deg,
                    m_snapshot.attitude.yaw_deg
                );
                break;
            }

            case kAndroidTypeLinearAcceleration:
                m_snapshot.linear_acceleration = remap_to_screen(ev.acceleration.x, ev.acceleration.y, ev.acceleration.z);
                break;

            case kAndroidTypeGravity:
                m_snapshot.gravity = remap_to_screen(ev.vector.x, ev.vector.y, ev.vector.z);
                break;

            case kAndroidTypeGyroscope:
                m_snapshot.gyroscope = remap_to_screen(ev.vector.x, ev.vector.y, ev.vector.z);
                break;

            case kAndroidTypeMagneticField:
                m_snapshot.magnetometer = remap_to_screen(ev.magnetic.x, ev.magnetic.y, ev.magnetic.z);
                break;

            case kAndroidTypeRotationVector: {
                const Vec3f qv = remap_to_screen(ev.data[0], ev.data[1], ev.data[2]);
                const f32 qw = (ev.data[3] != 0.0f)
                    ? ev.data[3]
                    : keel::sqrt(keel::max(0.0f, 1.0f - (qv.x * qv.x + qv.y * qv.y + qv.z * qv.z)));
                EulerAngles raw_euler = quaternion_to_euler({qw, qv.x, qv.y, qv.z}, m_attitude_ref);
                m_snapshot.attitude.yaw_deg = raw_euler.yaw_deg;
                m_snapshot.attitude.heading_deg = raw_euler.heading_deg;
                if (!has_accelerometer) {
                    m_snapshot.attitude_quat = {qw, qv.x, qv.y, qv.z};
                    m_raw_untared_pitch_deg = raw_euler.pitch_deg;
                    m_raw_untared_roll_deg  = raw_euler.roll_deg;
                    m_snapshot.attitude.pitch_deg = keel::clamp(
                        raw_euler.pitch_deg - (m_has_attitude_tare ? m_pitch_tare_deg : 0.0f),
                        -90.0f,
                        90.0f
                    );
                    m_snapshot.attitude.roll_deg = raw_euler.roll_deg - (m_has_attitude_tare ? m_roll_tare_deg : 0.0f);
                }
                break;
            }

            case kAndroidTypePressure: {
                const f32 new_alt = pressure_to_altitude_meters(ev.pressure, m_sea_level_pressure_hpa);
                if (m_android->has_prev_baro_altitude && m_android->last_baro_timestamp_ns > 0 &&
                    ev.timestamp > m_android->last_baro_timestamp_ns) {
                    const f32 dt_baro = as<f32>(ev.timestamp - m_android->last_baro_timestamp_ns) * 1e-9f;
                    if (dt_baro >= 0.005f && dt_baro <= 2.0f) {
                        const f32 raw_vs = (new_alt - m_android->prev_baro_altitude_meters) / dt_baro;
                        m_snapshot.vertical_speed_mps += 0.25f * (raw_vs - m_snapshot.vertical_speed_mps);
                    }
                }
                m_android->prev_baro_altitude_meters = new_alt;
                m_android->last_baro_timestamp_ns = ev.timestamp;
                m_android->has_prev_baro_altitude = true;
                m_snapshot.pressure_hpa = ev.pressure;
                m_snapshot.sea_level_pressure_hpa = m_sea_level_pressure_hpa;
                m_snapshot.barometric_altitude_meters = new_alt;
                break;
            }

            case kAndroidTypeLight:
                m_snapshot.ambient_light_lux = ev.light;
                break;

            case kAndroidTypeProximity:
                m_snapshot.proximity_cm = ev.distance;
                m_snapshot.proximity_near = (ev.distance < m_infos[as<usize>(keel::to_underlying(SensorType::Proximity))].max_range);
                break;

            case kAndroidTypeStepCounter: {
                const auto raw_steps = as<u64>(ev.u64.step_counter);
                if (!m_android->has_initial_steps) {
                    m_android->initial_step_offset = raw_steps;
                    m_android->has_initial_steps = true;
                }
                m_snapshot.step_count = (raw_steps >= m_android->initial_step_offset)
                    ? (raw_steps - m_android->initial_step_offset)
                    : raw_steps;
                break;
            }
            default:
                break;
        }
    }

    if (got_event) {
        ++m_snapshot.sample_sequence;
    }
#endif
}

void SensorManager::set_attitude_reference(AttitudeReference ref) noexcept {
    if (m_attitude_ref != ref) {
        m_attitude_ref = ref;
        reset_attitude_tare();
    }
}

void SensorManager::tare_attitude() noexcept {
    m_pitch_tare_deg = m_raw_untared_pitch_deg;
    m_roll_tare_deg  = m_raw_untared_roll_deg;
    m_has_attitude_tare = true;
    m_snapshot.attitude.pitch_deg = 0.0f;
    m_snapshot.attitude.roll_deg  = 0.0f;
}

void SensorManager::reset_attitude_tare() noexcept {
    m_has_attitude_tare = false;
    m_pitch_tare_deg = 0.0f;
    m_roll_tare_deg  = 0.0f;
}

f32 SensorManager::pressure_to_altitude_meters(f32 pressure_hpa, f32 sea_level_hpa) noexcept {
    if (!keel::is_finite(pressure_hpa) || !keel::is_finite(sea_level_hpa) ||
        pressure_hpa <= 0.0f || sea_level_hpa <= 0.0f) {
        return 0.0f;
    }
    return 44330.0f * (1.0f - keel::pow(pressure_hpa / sea_level_hpa, 0.190294957f));
}

EulerAngles SensorManager::quaternion_to_euler(Quaternion q, AttitudeReference ref) noexcept {
    EulerAngles out{};
    if (!keel::is_finite(q.w) || !keel::is_finite(q.x) ||
        !keel::is_finite(q.y) || !keel::is_finite(q.z)) {
        return out;
    }
    const f32 norm_sq = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    if (!(norm_sq > 0.0f)) {
        return out;
    }
    const f32 inv_norm = 1.0f / keel::sqrt(norm_sq);
    q.w *= inv_norm;
    q.x *= inv_norm;
    q.y *= inv_norm;
    q.z *= inv_norm;

    const f32 ux = 2.0f * (q.x * q.z - q.w * q.y);
    const f32 uy = 2.0f * (q.y * q.z + q.w * q.x);
    const f32 uz = 1.0f - 2.0f * (q.x * q.x + q.y * q.y);

    const f32 xy_mag = keel::sqrt(ux * ux + uy * uy);
    const f32 yz_mag = keel::sqrt(uy * uy + uz * uz);

    if (ref == AttitudeReference::Handheld) {
        out.pitch_deg = keel::clamp(keel::atan2(-uz, xy_mag) * kRadToDeg, -90.0f, 90.0f);
    } else {
        out.pitch_deg = keel::clamp(keel::atan2(uy, uz) * kRadToDeg, -90.0f, 90.0f);
    }

    out.roll_deg = keel::atan2(-ux, yz_mag) * kRadToDeg;

    const f32 x_east  = 1.0f - 2.0f * (q.y * q.y + q.z * q.z);
    const f32 x_north = 2.0f * (q.x * q.y + q.w * q.z);
    out.yaw_deg = keel::atan2(-x_north, x_east) * kRadToDeg;
    out.heading_deg = wrap_deg_360(out.yaw_deg);

    return out;
}

} // namespace keel::mobile

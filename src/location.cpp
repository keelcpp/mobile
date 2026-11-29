#include "keel/mobile/location.h"

#include "keel/algo.h"
#include "keel/math.h"
#include "keel/time.h"

#ifdef __ANDROID__
#include <jni.h>
#endif

namespace keel::mobile {

namespace {

constexpr f64 kEarthRadiusMeters = 6371008.8;
constexpr f64 kDegToRad = keel::kPi / 180.0;
constexpr f64 kRadToDeg = 180.0 / keel::kPi;

} // namespace

LocationService::LocationService(Allocator* alloc)
    : m_track_history(alloc) {
    m_track_history.reserve(kMaxTrackHistory);
}

LocationService::~LocationService() noexcept {
    shutdown();
}

LocationService::LocationService(LocationService&& other) noexcept
    : m_jni_env(other.m_jni_env)
    , m_android_activity(other.m_android_activity)
    , m_latest_fix(other.m_latest_fix)
    , m_track_history(keel::move(other.m_track_history))
    , m_total_distance_meters(other.m_total_distance_meters)
    , m_initialized(other.m_initialized)
    , m_enabled(other.m_enabled) {
    other.m_jni_env = nullptr;
    other.m_android_activity = nullptr;
    other.m_initialized = false;
}

LocationService& LocationService::operator=(LocationService&& other) noexcept {
    if (this != &other) {
        shutdown();
        m_jni_env = other.m_jni_env;
        m_android_activity = other.m_android_activity;
        m_latest_fix = other.m_latest_fix;
        m_track_history = keel::move(other.m_track_history);
        m_total_distance_meters = other.m_total_distance_meters;
        m_initialized = other.m_initialized;
        m_enabled = other.m_enabled;
        other.m_jni_env = nullptr;
        other.m_android_activity = nullptr;
        other.m_initialized = false;
    }
    return *this;
}

Error LocationService::initialize(void* jni_env, void* android_activity) {
    if (jni_env) m_jni_env = jni_env;
    if (android_activity) m_android_activity = android_activity;
    if (m_initialized) return Error::ok();

    m_latest_fix = LocationFix{};
    m_track_history.clear();
    m_total_distance_meters = 0.0;
    m_initialized = true;
    (void)poll_android_location();
    return Error::ok();
}

void LocationService::shutdown() noexcept {
    m_initialized = false;
}

Error LocationService::push_fix(const LocationFix& fix) {
    if (!keel::is_finite(fix.coord.lat) || !keel::is_finite(fix.coord.lon) ||
        fix.coord.lat < -90.0 || fix.coord.lat > 90.0 ||
        fix.coord.lon < -180.0 || fix.coord.lon > 180.0) {
        return Error{ErrorCode::InvalidArgument};
    }

    m_latest_fix = fix;
    if (m_latest_fix.timestamp_ms == 0) {
        m_latest_fix.timestamp_ms = monotonic_ms();
    }
    if (m_latest_fix.has_fix) {
        append_track_point(m_latest_fix.coord);
    }
    return Error::ok();
}

void LocationService::update_frame(f64 dt_seconds) {
    if (!m_enabled || !keel::is_finite(dt_seconds)) return;
    (void)poll_android_location();
}

bool LocationService::poll_android_location() {
#ifdef __ANDROID__
    auto* env = static_cast<JNIEnv*>(m_jni_env);
    jobject activity = static_cast<jobject>(m_android_activity);
    if (!env || !activity) return false;

    bool got_fix = false;
    jclass activity_class = env->GetObjectClass(activity);
    jmethodID get_system_service = env->GetMethodID(
        activity_class,
        "getSystemService",
        "(Ljava/lang/String;)Ljava/lang/Object;"
    );

    if (get_system_service) {
        jstring loc_str = env->NewStringUTF("location");
        jobject loc_manager = env->CallObjectMethod(activity, get_system_service, loc_str);
        env->DeleteLocalRef(loc_str);

        if (!env->ExceptionCheck() && loc_manager) {
            jclass lm_class = env->GetObjectClass(loc_manager);
            jmethodID get_last_known = env->GetMethodID(
                lm_class,
                "getLastKnownLocation",
                "(Ljava/lang/String;)Landroid/location/Location;"
            );

            if (get_last_known) {
                jstring gps_provider = env->NewStringUTF("gps");
                jobject location_obj = env->CallObjectMethod(loc_manager, get_last_known, gps_provider);
                env->DeleteLocalRef(gps_provider);

                if (env->ExceptionCheck()) {
                    env->ExceptionClear();
                    location_obj = nullptr;
                }

                if (!location_obj) {
                    jstring net_provider = env->NewStringUTF("network");
                    location_obj = env->CallObjectMethod(loc_manager, get_last_known, net_provider);
                    env->DeleteLocalRef(net_provider);
                    if (env->ExceptionCheck()) {
                        env->ExceptionClear();
                        location_obj = nullptr;
                    }
                }

                if (location_obj) {
                    jclass loc_class = env->GetObjectClass(location_obj);
                    jmethodID get_lat = env->GetMethodID(loc_class, "getLatitude", "()D");
                    jmethodID get_lon = env->GetMethodID(loc_class, "getLongitude", "()D");
                    jmethodID get_alt = env->GetMethodID(loc_class, "getAltitude", "()D");
                    jmethodID get_acc = env->GetMethodID(loc_class, "getAccuracy", "()F");
                    jmethodID get_spd = env->GetMethodID(loc_class, "getSpeed", "()F");
                    jmethodID get_brg = env->GetMethodID(loc_class, "getBearing", "()F");

                    const f64 lat = env->CallDoubleMethod(location_obj, get_lat);
                    const f64 lon = env->CallDoubleMethod(location_obj, get_lon);
                    const f64 alt = env->CallDoubleMethod(location_obj, get_alt);
                    const f32 acc = env->CallFloatMethod(location_obj, get_acc);
                    const f32 spd = env->CallFloatMethod(location_obj, get_spd);
                    const f32 brg = env->CallFloatMethod(location_obj, get_brg);

                    m_latest_fix.coord = {lat, lon};
                    m_latest_fix.altitude_meters = static_cast<f32>(alt);
                    m_latest_fix.horizontal_accuracy_m = keel::max(1.0f, acc);
                    m_latest_fix.speed_mps = spd;
                    m_latest_fix.course_deg = brg;
                    m_latest_fix.timestamp_ms = monotonic_ms();
                    m_latest_fix.has_fix = true;
                    m_latest_fix.is_mock = false;
                    append_track_point(m_latest_fix.coord);
                    got_fix = true;

                    env->DeleteLocalRef(loc_class);
                    env->DeleteLocalRef(location_obj);
                }
            }
            env->DeleteLocalRef(lm_class);
            env->DeleteLocalRef(loc_manager);
        } else if (env->ExceptionCheck()) {
            env->ExceptionClear();
        }
    }

    env->DeleteLocalRef(activity_class);
    return got_fix;
#else
    return false;
#endif
}

void LocationService::append_track_point(GeoCoord pt) {
    if (!m_track_history.empty()) {
        const f64 d = distance_meters(m_track_history.back(), pt);
        if (d < 1.5) return;
        m_total_distance_meters += d;
    }

    if (m_track_history.size() < kMaxTrackHistory) {
        m_track_history.push_back(pt);
    } else {
        mem_move(
            m_track_history.data(),
            m_track_history.data() + 1,
            (m_track_history.size() - 1) * sizeof(GeoCoord)
        );
        m_track_history.back() = pt;
    }
}

f64 LocationService::distance_meters(GeoCoord a, GeoCoord b) noexcept {
    if (!keel::is_finite(a.lat) || !keel::is_finite(a.lon) ||
        !keel::is_finite(b.lat) || !keel::is_finite(b.lon)) {
        return 0.0;
    }
    const f64 lat1 = a.lat * kDegToRad;
    const f64 lat2 = b.lat * kDegToRad;
    const f64 d_lat = (b.lat - a.lat) * kDegToRad;
    const f64 d_lon = (b.lon - a.lon) * kDegToRad;

    const f64 sin_lat = keel::sin(d_lat * 0.5);
    const f64 sin_lon = keel::sin(d_lon * 0.5);
    const f64 h = keel::clamp(
        sin_lat * sin_lat + keel::cos(lat1) * keel::cos(lat2) * sin_lon * sin_lon,
        0.0,
        1.0
    );
    return 2.0 * kEarthRadiusMeters * keel::asin(keel::sqrt(h));
}

f32 LocationService::bearing_degrees(GeoCoord a, GeoCoord b) noexcept {
    if (!keel::is_finite(a.lat) || !keel::is_finite(a.lon) ||
        !keel::is_finite(b.lat) || !keel::is_finite(b.lon)) {
        return 0.0f;
    }
    const f64 lat1 = a.lat * kDegToRad;
    const f64 lat2 = b.lat * kDegToRad;
    const f64 d_lon = (b.lon - a.lon) * kDegToRad;

    const f64 y = keel::sin(d_lon) * keel::cos(lat2);
    const f64 x = keel::cos(lat1) * keel::sin(lat2) -
                  keel::sin(lat1) * keel::cos(lat2) * keel::cos(d_lon);
    f64 brg = keel::fmod(keel::atan2(y, x) * kRadToDeg, 360.0);
    if (brg < 0.0) brg += 360.0;
    if (brg >= 360.0) brg = 0.0;
    return static_cast<f32>(brg);
}

} // namespace keel::mobile

#pragma once

#include "keel/array.h"
#include "keel/error.h"
#include "keel/mobile/types.h"

namespace keel::mobile {

// Single GNSS / Fused Location fix (GPS / GLONASS / Galileo / Network).
struct LocationFix {
    GeoCoord coord{0.0, 0.0};         // Latitude & Longitude in WGS-84 degrees
    f32 altitude_meters = 0.0f;       // Altitude above WGS-84 ellipsoid / MSL in meters
    f32 horizontal_accuracy_m = 0.0f; // 1-sigma horizontal accuracy radius in meters
    f32 vertical_accuracy_m = 0.0f;   // Vertical accuracy in meters
    f32 speed_mps = 0.0f;             // Ground speed in m/s
    f32 course_deg = 0.0f;            // Ground track / bearing in degrees [0..360)
    i32 satellites_in_view = 0;
    i32 satellites_used = 0;
    u64 timestamp_ms = 0;
    bool has_fix = false;
    bool is_mock = false;

    [[nodiscard]] constexpr f32 speed_knots() const noexcept { return speed_mps * 1.943844f; }
    [[nodiscard]] constexpr f32 speed_kmh() const noexcept { return speed_mps * 3.6f; }
};

// Mobile GNSS / Location service (Android LocationManager JNI + external/simulator fix injection).
class LocationService {
public:
    static constexpr usize kMaxTrackHistory = 512;

    explicit LocationService(Allocator* alloc = nullptr);
    ~LocationService() noexcept;

    LocationService(const LocationService&) = delete;
    LocationService& operator=(const LocationService&) = delete;
    LocationService(LocationService&& other) noexcept;
    LocationService& operator=(LocationService&& other) noexcept;

    [[nodiscard]] Error initialize(void* jni_env = nullptr, void* android_activity = nullptr);
    void shutdown() noexcept;
    [[nodiscard]] bool is_initialized() const noexcept { return m_initialized; }

    void set_android_context(void* jni_env, void* android_activity) noexcept {
        m_jni_env = jni_env;
        m_android_activity = android_activity;
    }

    void set_enabled(bool enabled) noexcept { m_enabled = enabled; }
    [[nodiscard]] bool is_enabled() const noexcept { return m_enabled; }

    // Polls native GNSS location when running on Android.
    void update_frame(f64 dt_seconds);

    // Injects an external or simulator-produced GNSS fix and updates breadcrumb track.
    [[nodiscard]] Error push_fix(const LocationFix& fix);

    [[nodiscard]] const LocationFix& latest_fix() const noexcept KEEL_LIFETIMEBOUND { return m_latest_fix; }
    [[nodiscard]] ArrayRef<GeoCoord> breadcrumb_track() const noexcept KEEL_LIFETIMEBOUND { return m_track_history; }

    void clear_breadcrumb_track() noexcept {
        m_track_history.clear();
        m_total_distance_meters = 0.0;
    }

    [[nodiscard]] static f64 distance_meters(GeoCoord a, GeoCoord b) noexcept;
    [[nodiscard]] static f32 bearing_degrees(GeoCoord a, GeoCoord b) noexcept;

    [[nodiscard]] f64 total_track_distance_meters() const noexcept { return m_total_distance_meters; }

private:
    bool poll_android_location();
    void append_track_point(GeoCoord pt);

    void* m_jni_env = nullptr;
    void* m_android_activity = nullptr;
    LocationFix m_latest_fix{};
    Array<GeoCoord> m_track_history;
    f64 m_total_distance_meters = 0.0;
    bool m_initialized = false;
    bool m_enabled = true;
};

} // namespace keel::mobile

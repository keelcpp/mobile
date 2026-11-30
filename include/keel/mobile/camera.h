#pragma once

#include "keel/array.h"
#include "keel/error.h"
#include "keel/mobile/types.h"
#include "keel/result.h"
#include "keel/small_array.h"

namespace keel::mobile {

enum class CameraFacing : u8 {
    Back = 0, // Rear-facing primary/ultra-wide/telephoto camera
    Front,    // Front-facing selfie / FaceID camera
    External  // USB UVC or desktop webcam
};

enum class FlashMode : u8 {
    Off = 0,
    Auto,
    On,
    Torch     // Continuous LED flashlight illumination
};

struct CameraDeviceInfo {
    u32 device_index = 0;
    u32 platform_camera_id = 0;
    FixedString<64> android_camera_id{};
    FixedString<64> name{};
    CameraFacing facing = CameraFacing::Back;
    i32 sensor_orientation_deg = 90;
    bool has_flash_unit = false;
    u32 preferred_width = 640;
    u32 preferred_height = 480;
    f32 preferred_fps = 30.0f;
    bool is_synthetic = false;
};

struct CameraFrame {
    u32 width = 0;
    u32 height = 0;
    Array<u8> rgb{};

    CameraFrame() noexcept = default;
    explicit CameraFrame(Allocator* alloc) noexcept : rgb(alloc) {}
};

// Mobile Camera HAL Service (Android Camera2 NDK + external/simulator frame injection).
class CameraService {
public:
    explicit CameraService(Allocator* alloc = nullptr);
    ~CameraService() noexcept;

    CameraService(const CameraService&) = delete;
    CameraService& operator=(const CameraService&) = delete;
    CameraService(CameraService&& other) noexcept;
    CameraService& operator=(CameraService&& other) noexcept;

    [[nodiscard]] Error initialize();
    void shutdown() noexcept;
    [[nodiscard]] bool is_initialized() const noexcept { return m_initialized; }

    void register_external_device(const CameraDeviceInfo& dev);
    [[nodiscard]] Error push_external_rgb_frame(ByteRef rgb, u32 width, u32 height, usize row_stride = 0);

    [[nodiscard]] Error open_camera(usize device_index = 0, u32 width = 640, u32 height = 480);
    void close_camera() noexcept;
    [[nodiscard]] bool is_streaming() const noexcept { return m_streaming; }

    void set_paused(bool paused) noexcept { m_paused = paused; }
    [[nodiscard]] bool is_paused() const noexcept { return m_paused; }

    [[nodiscard]] Error switch_camera_facing();

    void set_display_rotation_degrees(i32 degrees) noexcept { m_display_rotation_deg = degrees; }
    [[nodiscard]] i32 display_rotation_degrees() const noexcept { return m_display_rotation_deg; }

    void update_frame(f64 dt_seconds);

    [[nodiscard]] ArrayRef<CameraDeviceInfo> devices() const noexcept KEEL_LIFETIMEBOUND { return m_devices; }
    [[nodiscard]] usize active_device_index() const noexcept { return m_active_device_index; }
    [[nodiscard]] bool has_active_device() const noexcept { return m_active_device_index < m_devices.size(); }
    [[nodiscard]] Result<CameraDeviceInfo> active_device() const noexcept;

    [[nodiscard]] u32 frame_width() const noexcept { return m_frame_width; }
    [[nodiscard]] u32 frame_height() const noexcept { return m_frame_height; }
    [[nodiscard]] ByteRef rgb_pixels() const noexcept KEEL_LIFETIMEBOUND { return m_rgb_pixels; }
    [[nodiscard]] u64 frame_sequence() const noexcept { return m_frame_sequence; }
    [[nodiscard]] f32 measured_fps() const noexcept { return m_measured_fps; }

    void set_flash_mode(FlashMode mode) noexcept;
    [[nodiscard]] FlashMode flash_mode() const noexcept { return m_flash_mode; }

    void set_torch_enabled(bool enabled) noexcept;
    [[nodiscard]] bool is_torch_enabled() const noexcept { return m_torch_enabled; }

    void trigger_tap_to_focus(Vec2f normalized_point) noexcept;
    [[nodiscard]] Vec2f focus_point() const noexcept { return m_focus_point; }

    void set_exposure_compensation_ev(f32 ev) noexcept;
    [[nodiscard]] f32 exposure_compensation_ev() const noexcept { return m_exposure_ev; }

    void set_zoom_factor(f32 zoom) noexcept;
    [[nodiscard]] f32 zoom_factor() const noexcept { return m_zoom_factor; }

    [[nodiscard]] Result<CameraFrame> capture_snapshot(Allocator* alloc = nullptr);
    [[nodiscard]] u32 captured_photo_count() const noexcept { return m_captured_photos; }

private:
    bool open_android_camera(const CameraDeviceInfo& dev, u32 width, u32 height);
    void close_android_camera() noexcept;

    struct AndroidCameraState;
    Allocator* m_alloc = nullptr;
    [[maybe_unused]] AndroidCameraState* m_android_cam = nullptr;

    SmallArray<CameraDeviceInfo, 4> m_devices{};
    usize m_active_device_index = 0;
    i32 m_display_rotation_deg = 0;

    u32 m_frame_width = 0;
    u32 m_frame_height = 0;
    Array<u8> m_rgb_pixels;
    u64 m_frame_sequence = 0;
    f32 m_measured_fps = 0.0f;

    bool m_initialized = false;
    bool m_streaming = false;
    bool m_paused = false;
    bool m_torch_enabled = false;
    FlashMode m_flash_mode = FlashMode::Off;
    Vec2f m_focus_point{0.5f, 0.5f};
    f32 m_exposure_ev = 0.0f;
    f32 m_zoom_factor = 1.0f;
    u32 m_captured_photos = 0;
    [[maybe_unused]] f64 m_retry_timer_sec = 0.0;
    f64 m_fps_accum_sec = 0.0;
    u32 m_fps_frame_count = 0;
};

} // namespace keel::mobile

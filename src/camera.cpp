#include "keel/mobile/camera.h"

#include "keel/algo.h"
#include "keel/atomic.h"
#include "keel/math.h"
#include "keel/memory.h"
#include "keel/sync.h"

#if defined(__ANDROID__)
#include <android/log.h>
#include <android/native_window.h>
#include <camera/NdkCameraCaptureSession.h>
#include <camera/NdkCameraDevice.h>
#include <camera/NdkCameraError.h>
#include <camera/NdkCameraManager.h>
#include <camera/NdkCameraMetadata.h>
#include <media/NdkImage.h>
#include <media/NdkImageReader.h>
#define KEEL_CAM_LOGI(...) __android_log_print(ANDROID_LOG_INFO, "keel::Camera", __VA_ARGS__)
#define KEEL_CAM_LOGW(...) __android_log_print(ANDROID_LOG_WARN, "keel::Camera", __VA_ARGS__)
#define KEEL_CAM_LOGE(...) __android_log_print(ANDROID_LOG_ERROR, "keel::Camera", __VA_ARGS__)
#endif

namespace keel::mobile {

namespace {

#if defined(__ANDROID__)
inline u8 clamp_byte(i32 v) noexcept {
    if (v < 0) return 0;
    if (v > 255) return 255;
    return static_cast<u8>(v);
}
#endif

} // namespace

#if defined(__ANDROID__)
struct CameraService::AndroidCameraState {
    Allocator* alloc = nullptr;
    ACameraManager* manager = nullptr;
    ACameraDevice* device = nullptr;
    AImageReader* image_reader = nullptr;
    ANativeWindow* reader_window = nullptr;
    ACameraOutputTarget* output_target = nullptr;
    ACaptureRequest* capture_request = nullptr;
    ACaptureSessionOutputContainer* session_outputs = nullptr;
    ACaptureSessionOutput* session_output = nullptr;
    ACameraCaptureSession* capture_session = nullptr;

    keel::Mutex frame_mutex{};
    Array<u8> latest_rgb;
    u32 latest_width = 0;
    u32 latest_height = 0;
    keel::Atomic<bool> has_new_frame{false};
    keel::Atomic<bool> device_disconnected{false};

    i32 sensor_orientation_deg = 90;
    CameraFacing facing = CameraFacing::Back;
    FixedString<64> camera_id{};
    bool torch_supported = false;

    explicit AndroidCameraState(Allocator* a) : alloc(a), latest_rgb(a) {}

    static void on_device_disconnected(void* context, ACameraDevice* /*device*/) {
        auto* self = static_cast<AndroidCameraState*>(context);
        if (self) {
            self->device_disconnected.store(true, keel::MemoryOrder::Release);
        }
    }

    static void on_device_error(void* context, ACameraDevice* /*device*/, int error) { // keel-lint: ignore
        auto* self = static_cast<AndroidCameraState*>(context);
        KEEL_CAM_LOGW("Camera2 device error: %d", error);
        if (self) {
            self->device_disconnected.store(true, keel::MemoryOrder::Release);
        }
    }

    static void on_session_closed(void* /*context*/, ACameraCaptureSession* /*session*/) {}
    static void on_session_ready(void* /*context*/, ACameraCaptureSession* /*session*/) {}
    static void on_session_active(void* /*context*/, ACameraCaptureSession* /*session*/) {}

    static void on_image_available(void* context, AImageReader* reader) {
        auto* self = static_cast<AndroidCameraState*>(context);
        if (!self || !reader) return;

        AImage* image = nullptr;
        media_status_t status = AImageReader_acquireLatestImage(reader, &image);
        if (status != AMEDIA_OK || !image) {
            return;
        }

        i32 src_w = 0;
        i32 src_h = 0;
        AImage_getWidth(image, &src_w);
        AImage_getHeight(image, &src_h);

        u8* y_data = nullptr;
        u8* u_data = nullptr;
        u8* v_data = nullptr;
        i32 y_len = 0, u_len = 0, v_len = 0;
        i32 y_row_stride = 0, uv_row_stride = 0;
        i32 uv_pixel_stride = 1;

        if (AImage_getPlaneData(image, 0, &y_data, &y_len) == AMEDIA_OK &&
            AImage_getPlaneData(image, 1, &u_data, &u_len) == AMEDIA_OK &&
            AImage_getPlaneData(image, 2, &v_data, &v_len) == AMEDIA_OK &&
            y_data && u_data && v_data && src_w > 0 && src_h > 0) {
            AImage_getPlaneRowStride(image, 0, &y_row_stride);
            AImage_getPlaneRowStride(image, 1, &uv_row_stride);
            AImage_getPlanePixelStride(image, 1, &uv_pixel_stride);

            const i32 rot = ((self->sensor_orientation_deg % 360) + 360) % 360;
            const bool swap_wh = (rot == 90 || rot == 270);
            const u32 dst_w = static_cast<u32>(swap_wh ? src_h : src_w);
            const u32 dst_h = static_cast<u32>(swap_wh ? src_w : src_h);
            const bool mirror_x = (self->facing == CameraFacing::Front);

            Array<u8> rgb(static_cast<usize>(dst_w) * static_cast<usize>(dst_h) * 3u, self->alloc);

            for (i32 sy = 0; sy < src_h; ++sy) {
                const u8* y_row = y_data + sy * y_row_stride;
                const u8* u_row = u_data + (sy >> 1) * uv_row_stride;
                const u8* v_row = v_data + (sy >> 1) * uv_row_stride;

                for (i32 sx = 0; sx < src_w; ++sx) {
                    const i32 Y = static_cast<i32>(y_row[sx]);
                    const i32 uv_offset = (sx >> 1) * uv_pixel_stride;
                    const i32 U = static_cast<i32>(u_row[uv_offset]) - 128;
                    const i32 V = static_cast<i32>(v_row[uv_offset]) - 128;

                    const i32 r = Y + ((359 * V) >> 8);
                    const i32 g = Y - ((88 * U + 183 * V) >> 8);
                    const i32 b = Y + ((454 * U) >> 8);

                    u32 dx = 0;
                    u32 dy = 0;
                    if (rot == 90) {
                        dx = static_cast<u32>(src_h - 1 - sy);
                        dy = static_cast<u32>(sx);
                    } else if (rot == 270) {
                        dx = static_cast<u32>(sy);
                        dy = static_cast<u32>(src_w - 1 - sx);
                    } else if (rot == 180) {
                        dx = static_cast<u32>(src_w - 1 - sx);
                        dy = static_cast<u32>(src_h - 1 - sy);
                    } else {
                        dx = static_cast<u32>(sx);
                        dy = static_cast<u32>(sy);
                    }

                    if (mirror_x) {
                        dx = dst_w - 1u - dx;
                    }

                    const usize out_idx = (static_cast<usize>(dy) * dst_w + dx) * 3u;
                    rgb[out_idx + 0] = clamp_byte(r);
                    rgb[out_idx + 1] = clamp_byte(g);
                    rgb[out_idx + 2] = clamp_byte(b);
                }
            }

            {
                keel::LockGuard<keel::Mutex> lock(self->frame_mutex);
                self->latest_rgb = keel::move(rgb);
                self->latest_width = dst_w;
                self->latest_height = dst_h;
                self->has_new_frame.store(true, keel::MemoryOrder::Release);
            }
        }

        AImage_delete(image);
    }
};
#else
struct CameraService::AndroidCameraState {
    explicit AndroidCameraState(Allocator* /*alloc*/) noexcept {}
};
#endif

CameraService::CameraService(Allocator* alloc)
    : m_alloc(alloc ? alloc : default_allocator())
    , m_rgb_pixels(m_alloc) {}

CameraService::~CameraService() noexcept {
    shutdown();
}

CameraService::CameraService(CameraService&& other) noexcept
    : m_alloc(other.m_alloc)
    , m_android_cam(other.m_android_cam)
    , m_devices(keel::move(other.m_devices))
    , m_active_device_index(other.m_active_device_index)
    , m_display_rotation_deg(other.m_display_rotation_deg)
    , m_frame_width(other.m_frame_width)
    , m_frame_height(other.m_frame_height)
    , m_rgb_pixels(keel::move(other.m_rgb_pixels))
    , m_frame_sequence(other.m_frame_sequence)
    , m_measured_fps(other.m_measured_fps)
    , m_initialized(other.m_initialized)
    , m_streaming(other.m_streaming)
    , m_paused(other.m_paused)
    , m_torch_enabled(other.m_torch_enabled)
    , m_flash_mode(other.m_flash_mode)
    , m_focus_point(other.m_focus_point)
    , m_exposure_ev(other.m_exposure_ev)
    , m_zoom_factor(other.m_zoom_factor)
    , m_captured_photos(other.m_captured_photos)
    , m_retry_timer_sec(other.m_retry_timer_sec)
    , m_fps_accum_sec(other.m_fps_accum_sec)
    , m_fps_frame_count(other.m_fps_frame_count) {
    other.m_android_cam = nullptr;
    other.m_initialized = false;
    other.m_streaming = false;
}

CameraService& CameraService::operator=(CameraService&& other) noexcept {
    if (this != &other) {
        shutdown();
        m_alloc = other.m_alloc;
        m_android_cam = other.m_android_cam;
        m_devices = keel::move(other.m_devices);
        m_active_device_index = other.m_active_device_index;
        m_display_rotation_deg = other.m_display_rotation_deg;
        m_frame_width = other.m_frame_width;
        m_frame_height = other.m_frame_height;
        m_rgb_pixels = keel::move(other.m_rgb_pixels);
        m_frame_sequence = other.m_frame_sequence;
        m_measured_fps = other.m_measured_fps;
        m_initialized = other.m_initialized;
        m_streaming = other.m_streaming;
        m_paused = other.m_paused;
        m_torch_enabled = other.m_torch_enabled;
        m_flash_mode = other.m_flash_mode;
        m_focus_point = other.m_focus_point;
        m_exposure_ev = other.m_exposure_ev;
        m_zoom_factor = other.m_zoom_factor;
        m_captured_photos = other.m_captured_photos;
        m_retry_timer_sec = other.m_retry_timer_sec;
        m_fps_accum_sec = other.m_fps_accum_sec;
        m_fps_frame_count = other.m_fps_frame_count;

        other.m_android_cam = nullptr;
        other.m_initialized = false;
        other.m_streaming = false;
    }
    return *this;
}

Error CameraService::initialize() {
    if (m_initialized) return Error::ok();

    if (!m_alloc) m_alloc = default_allocator();

#if defined(__ANDROID__)
    m_android_cam = m_alloc->create<AndroidCameraState>(m_alloc);
    if (!m_android_cam) return Error{ErrorCode::OutOfRange};
    m_android_cam->manager = ACameraManager_create();
    if (m_android_cam->manager) {
        ACameraIdList* id_list = nullptr;
        if (ACameraManager_getCameraIdList(m_android_cam->manager, &id_list) == ACAMERA_OK && id_list) {
            for (i32 i = 0; i < id_list->numCameras; ++i) {
                const char* id_str = id_list->cameraIds[i];
                if (!id_str) continue;

                ACameraMetadata* chars = nullptr;
                if (ACameraManager_getCameraCharacteristics(m_android_cam->manager, id_str, &chars) != ACAMERA_OK || !chars) {
                    continue;
                }

                CameraDeviceInfo info{};
                info.device_index = static_cast<u32>(m_devices.size());
                info.android_camera_id = FixedString<64>(StringRef(id_str));
                info.preferred_width = 640;
                info.preferred_height = 480;
                info.preferred_fps = 30.0f;
                info.is_synthetic = false;

                ACameraMetadata_const_entry entry{};
                if (ACameraMetadata_getConstEntry(chars, ACAMERA_LENS_FACING, &entry) == ACAMERA_OK && entry.count > 0) {
                    const u8 facing = entry.data.u8[0];
                    if (facing == ACAMERA_LENS_FACING_FRONT) {
                        info.facing = CameraFacing::Front;
                        info.name = FixedString<64>("Front Selfie Camera");
                    } else if (facing == ACAMERA_LENS_FACING_EXTERNAL) {
                        info.facing = CameraFacing::External;
                        info.name = FixedString<64>("External USB Camera");
                    } else {
                        info.facing = CameraFacing::Back;
                        info.name = FixedString<64>("Rear Main Camera");
                    }
                } else {
                    info.name = FixedString<64>("Android Camera");
                }

                if (ACameraMetadata_getConstEntry(chars, ACAMERA_SENSOR_ORIENTATION, &entry) == ACAMERA_OK && entry.count > 0) {
                    info.sensor_orientation_deg = entry.data.i32[0];
                }

                if (ACameraMetadata_getConstEntry(chars, ACAMERA_FLASH_INFO_AVAILABLE, &entry) == ACAMERA_OK && entry.count > 0) {
                    info.has_flash_unit = (entry.data.u8[0] != 0);
                }

                ACameraMetadata_free(chars);

                bool already_have_facing = false;
                for (const auto& existing : m_devices) {
                    if (existing.facing == info.facing) {
                        already_have_facing = true;
                        break;
                    }
                }
                if (!already_have_facing) {
                    m_devices.push_back(keel::move(info));
                }
            }
            ACameraManager_deleteCameraIdList(id_list);
        }
    }
#endif

    m_initialized = true;
    return Error::ok();
}

void CameraService::shutdown() noexcept {
    close_camera();
#if defined(__ANDROID__)
    if (m_android_cam) {
        if (m_android_cam->manager) {
            ACameraManager_delete(m_android_cam->manager);
            m_android_cam->manager = nullptr;
        }
        if (m_alloc) {
            m_alloc->destroy(m_android_cam);
        }
        m_android_cam = nullptr;
    }
#endif
    m_devices.clear();
    m_initialized = false;
}

void CameraService::register_external_device(const CameraDeviceInfo& dev) {
    CameraDeviceInfo copy{};
    copy.device_index = static_cast<u32>(m_devices.size());
    copy.platform_camera_id = dev.platform_camera_id;
    copy.android_camera_id = FixedString<64>(dev.android_camera_id.as_ref());
    copy.name = FixedString<64>(dev.name.as_ref());
    copy.facing = dev.facing;
    copy.sensor_orientation_deg = dev.sensor_orientation_deg;
    copy.has_flash_unit = dev.has_flash_unit;
    copy.preferred_width = dev.preferred_width;
    copy.preferred_height = dev.preferred_height;
    copy.preferred_fps = dev.preferred_fps;
    copy.is_synthetic = dev.is_synthetic;
    m_devices.push_back(keel::move(copy));
}

Error CameraService::push_external_rgb_frame(ByteRef rgb, u32 width, u32 height, usize row_stride) {
    static constexpr u32 kMaxFrameDim = 16384u;
    if (width == 0 || height == 0 || rgb.empty()) {
        return Error{ErrorCode::InvalidArgument};
    }
    if (width > kMaxFrameDim || height > kMaxFrameDim) {
        return Error{ErrorCode::Overflow};
    }

    const usize packed_row = static_cast<usize>(width) * 3u;
    if (row_stride != 0 && row_stride < packed_row) {
        return Error{ErrorCode::InvalidArgument};
    }
    const usize stride = (row_stride >= packed_row) ? row_stride : packed_row;
    if (rgb.size() < packed_row) {
        return Error{ErrorCode::InvalidArgument};
    }
    if (height > 1u && (rgb.size() - packed_row) / stride < static_cast<usize>(height - 1u)) {
        return Error{ErrorCode::InvalidArgument};
    }

    m_frame_width = width;
    m_frame_height = height;
    const usize total_bytes = packed_row * static_cast<usize>(height);
    if (m_rgb_pixels.size() != total_bytes) {
        m_rgb_pixels.resize(total_bytes);
    }

    if (stride == packed_row) {
        keel::mem_copy(m_rgb_pixels.data(), rgb.data(), total_bytes);
    } else {
        for (u32 y = 0; y < height; ++y) {
            keel::mem_copy(
                m_rgb_pixels.data() + static_cast<usize>(y) * packed_row,
                rgb.data() + static_cast<usize>(y) * stride,
                packed_row
            );
        }
    }

    ++m_frame_sequence;
    ++m_fps_frame_count;
    return Error::ok();
}

bool CameraService::open_android_camera(const CameraDeviceInfo& dev, u32 width, u32 height) {
#if defined(__ANDROID__)
    if (!m_android_cam || !m_android_cam->manager || dev.android_camera_id.empty()) {
        return false;
    }

    close_android_camera();

    m_android_cam->sensor_orientation_deg = dev.sensor_orientation_deg;
    m_android_cam->facing = dev.facing;
    m_android_cam->camera_id = dev.android_camera_id;
    m_android_cam->torch_supported = dev.has_flash_unit;
    m_android_cam->device_disconnected.store(false, keel::MemoryOrder::Release);
    m_android_cam->has_new_frame.store(false, keel::MemoryOrder::Release);

    const i32 req_w = static_cast<i32>(keel::max(width, height));
    const i32 req_h = static_cast<i32>(keel::min(width, height));

    media_status_t mstatus = AImageReader_new(req_w, req_h, AIMAGE_FORMAT_YUV_420_888, 3, &m_android_cam->image_reader);
    if (mstatus != AMEDIA_OK || !m_android_cam->image_reader) {
        KEEL_CAM_LOGE("AImageReader_new(%d, %d) failed: %d", req_w, req_h, as<i32>(mstatus));
        close_android_camera();
        return false;
    }

    AImageReader_ImageListener img_listener{};
    img_listener.context = m_android_cam;
    img_listener.onImageAvailable = &AndroidCameraState::on_image_available;
    AImageReader_setImageListener(m_android_cam->image_reader, &img_listener);

    if (AImageReader_getWindow(m_android_cam->image_reader, &m_android_cam->reader_window) != AMEDIA_OK ||
        !m_android_cam->reader_window) {
        close_android_camera();
        return false;
    }

    ACameraDevice_StateCallbacks dev_callbacks{};
    dev_callbacks.context = m_android_cam;
    dev_callbacks.onDisconnected = &AndroidCameraState::on_device_disconnected;
    dev_callbacks.onError = &AndroidCameraState::on_device_error;

    camera_status_t cstatus = ACameraManager_openCamera(
        m_android_cam->manager, dev.android_camera_id.c_str(), &dev_callbacks, &m_android_cam->device);
    if (cstatus != ACAMERA_OK || !m_android_cam->device) {
        KEEL_CAM_LOGW("ACameraManager_openCamera(%s) failed: %d",
                      dev.android_camera_id.c_str(), as<i32>(cstatus));
        close_android_camera();
        return false;
    }

    if (ACameraDevice_createCaptureRequest(m_android_cam->device, TEMPLATE_PREVIEW, &m_android_cam->capture_request) != ACAMERA_OK) {
        close_android_camera();
        return false;
    }

    if (ACameraOutputTarget_create(m_android_cam->reader_window, &m_android_cam->output_target) != ACAMERA_OK) {
        close_android_camera();
        return false;
    }
    ACaptureRequest_addTarget(m_android_cam->capture_request, m_android_cam->output_target);

    if (ACaptureSessionOutputContainer_create(&m_android_cam->session_outputs) != ACAMERA_OK) {
        close_android_camera();
        return false;
    }
    if (ACaptureSessionOutput_create(m_android_cam->reader_window, &m_android_cam->session_output) != ACAMERA_OK) {
        close_android_camera();
        return false;
    }
    ACaptureSessionOutputContainer_add(m_android_cam->session_outputs, m_android_cam->session_output);

    ACameraCaptureSession_stateCallbacks session_callbacks{};
    session_callbacks.context = m_android_cam;
    session_callbacks.onClosed = &AndroidCameraState::on_session_closed;
    session_callbacks.onReady = &AndroidCameraState::on_session_ready;
    session_callbacks.onActive = &AndroidCameraState::on_session_active;

    if (ACameraDevice_createCaptureSession(
            m_android_cam->device, m_android_cam->session_outputs, &session_callbacks, &m_android_cam->capture_session) != ACAMERA_OK) {
        close_android_camera();
        return false;
    }

    if (ACameraCaptureSession_setRepeatingRequest(
            m_android_cam->capture_session, nullptr, 1, &m_android_cam->capture_request, nullptr) != ACAMERA_OK) {
        close_android_camera();
        return false;
    }

    KEEL_CAM_LOGI("Camera2 streaming started on camera %s (%dx%d)", dev.android_camera_id.c_str(), req_w, req_h);
    return true;
#else
    (void)dev;
    (void)width;
    (void)height;
    return false;
#endif
}

void CameraService::close_android_camera() noexcept {
#if defined(__ANDROID__)
    if (!m_android_cam) return;

    if (m_android_cam->capture_session) {
        ACameraCaptureSession_stopRepeating(m_android_cam->capture_session);
        ACameraCaptureSession_close(m_android_cam->capture_session);
        m_android_cam->capture_session = nullptr;
    }
    if (m_android_cam->capture_request) {
        if (m_android_cam->output_target) {
            ACaptureRequest_removeTarget(m_android_cam->capture_request, m_android_cam->output_target);
        }
        ACaptureRequest_free(m_android_cam->capture_request);
        m_android_cam->capture_request = nullptr;
    }
    if (m_android_cam->output_target) {
        ACameraOutputTarget_free(m_android_cam->output_target);
        m_android_cam->output_target = nullptr;
    }
    if (m_android_cam->session_output) {
        if (m_android_cam->session_outputs) {
            ACaptureSessionOutputContainer_remove(m_android_cam->session_outputs, m_android_cam->session_output);
        }
        ACaptureSessionOutput_free(m_android_cam->session_output);
        m_android_cam->session_output = nullptr;
    }
    if (m_android_cam->session_outputs) {
        ACaptureSessionOutputContainer_free(m_android_cam->session_outputs);
        m_android_cam->session_outputs = nullptr;
    }
    if (m_android_cam->device) {
        ACameraDevice_close(m_android_cam->device);
        m_android_cam->device = nullptr;
    }
    if (m_android_cam->image_reader) {
        AImageReader_delete(m_android_cam->image_reader);
        m_android_cam->image_reader = nullptr;
        m_android_cam->reader_window = nullptr;
    }
#endif
}

Error CameraService::open_camera(usize device_index, u32 width, u32 height) {
    if (!m_initialized) {
        KEEL_TRY(initialize());
    }
    if (m_devices.empty()) return Error{ErrorCode::NotFound};
    if (device_index >= m_devices.size()) return Error{ErrorCode::OutOfRange};
    if (width == 0 || height == 0) return Error{ErrorCode::InvalidArgument};

    close_camera();
    m_active_device_index = device_index;

    const auto& dev = m_devices[device_index];
    if (!dev.is_synthetic && !dev.android_camera_id.empty()) {
        if (!open_android_camera(dev, width, height)) {
            return Error{ErrorCode::IoError};
        }
    }

    m_frame_width = keel::clamp<u32>(width, 16u, 16384u);
    m_frame_height = keel::clamp<u32>(height, 16u, 16384u);
    m_rgb_pixels.clear();
    m_rgb_pixels.resize(static_cast<usize>(m_frame_width) * static_cast<usize>(m_frame_height) * 3u, 0);
    m_streaming = true;
    m_paused = false;
    return Error::ok();
}

void CameraService::close_camera() noexcept {
    close_android_camera();
    m_streaming = false;
    m_paused = false;
}

Error CameraService::switch_camera_facing() {
    if (m_devices.size() <= 1u) return Error{ErrorCode::NotFound};
    const usize next_idx = (m_active_device_index + 1u) % m_devices.size();
    const u32 w = m_frame_width > 0 ? m_frame_width : m_devices[next_idx].preferred_width;
    const u32 h = m_frame_height > 0 ? m_frame_height : m_devices[next_idx].preferred_height;
    return open_camera(next_idx, w, h);
}

Result<CameraDeviceInfo> CameraService::active_device() const noexcept {
    if (m_active_device_index < m_devices.size()) {
        return m_devices[m_active_device_index];
    }
    return Error{ErrorCode::NotFound};
}

void CameraService::set_flash_mode(FlashMode mode) noexcept {
    m_flash_mode = mode;
    set_torch_enabled(mode == FlashMode::Torch);
}

void CameraService::set_torch_enabled(bool enabled) noexcept {
    m_torch_enabled = enabled;
#if defined(__ANDROID__)
    if (m_android_cam && m_android_cam->capture_request && m_android_cam->capture_session &&
        m_android_cam->torch_supported) {
        u8 flash_mode = enabled ? ACAMERA_FLASH_MODE_TORCH : ACAMERA_FLASH_MODE_OFF;
        ACaptureRequest_setEntry_u8(m_android_cam->capture_request, ACAMERA_FLASH_MODE, 1, &flash_mode);
        ACameraCaptureSession_setRepeatingRequest(
            m_android_cam->capture_session, nullptr, 1, &m_android_cam->capture_request, nullptr);
    }
#endif
}

void CameraService::trigger_tap_to_focus(Vec2f normalized_point) noexcept {
    if (keel::is_finite(normalized_point.x)) {
        m_focus_point.x = keel::clamp(normalized_point.x, 0.05f, 0.95f);
    }
    if (keel::is_finite(normalized_point.y)) {
        m_focus_point.y = keel::clamp(normalized_point.y, 0.05f, 0.95f);
    }
}

void CameraService::set_exposure_compensation_ev(f32 ev) noexcept {
    if (!keel::is_finite(ev)) return;
    m_exposure_ev = keel::clamp(ev, -3.0f, 3.0f);
#if defined(__ANDROID__)
    if (m_android_cam && m_android_cam->capture_request && m_android_cam->capture_session) {
        i32 ev_steps = static_cast<i32>(keel::round(m_exposure_ev * 2.0f));
        ACaptureRequest_setEntry_i32(
            m_android_cam->capture_request, ACAMERA_CONTROL_AE_EXPOSURE_COMPENSATION, 1, &ev_steps);
        ACameraCaptureSession_setRepeatingRequest(
            m_android_cam->capture_session, nullptr, 1, &m_android_cam->capture_request, nullptr);
    }
#endif
}

void CameraService::set_zoom_factor(f32 zoom) noexcept {
    if (!keel::is_finite(zoom)) return;
    m_zoom_factor = keel::clamp(zoom, 1.0f, 8.0f);
}

Result<CameraFrame> CameraService::capture_snapshot(Allocator* alloc) {
    if (!m_streaming || m_rgb_pixels.empty() || m_frame_width == 0 || m_frame_height == 0) {
        return Error{ErrorCode::InvalidArgument};
    }
    Allocator* a = alloc ? alloc : m_alloc;
    CameraFrame out{};
    out.width = m_frame_width;
    out.height = m_frame_height;
    out.rgb = Array<u8>(a);
    out.rgb.resize(m_rgb_pixels.size());
    keel::mem_copy(out.rgb.data(), m_rgb_pixels.data(), m_rgb_pixels.size());
    ++m_captured_photos;
    return out;
}

void CameraService::update_frame(f64 dt_seconds) {
    if (!m_streaming || m_paused) return;

    const f64 clamped_dt = keel::is_finite(dt_seconds) ? keel::clamp(dt_seconds, 0.0, 0.1) : 0.0;
    m_fps_accum_sec += clamped_dt;

#if defined(__ANDROID__)
    if (m_android_cam) {
        if (m_android_cam->device_disconnected.load(keel::MemoryOrder::Acquire)) {
            close_android_camera();
            m_retry_timer_sec += clamped_dt;
            if (m_retry_timer_sec >= 1.5 && m_active_device_index < m_devices.size()) {
                m_retry_timer_sec = 0.0;
                const auto& dev = m_devices[m_active_device_index];
                (void)open_android_camera(dev, dev.preferred_width, dev.preferred_height);
            }
        } else if (m_android_cam->has_new_frame.exchange(false, keel::MemoryOrder::AcqRel)) {
            keel::LockGuard<keel::Mutex> lock(m_android_cam->frame_mutex);
            if (!m_android_cam->latest_rgb.empty() &&
                m_android_cam->latest_width > 0 &&
                m_android_cam->latest_height > 0) {
                m_frame_width = m_android_cam->latest_width;
                m_frame_height = m_android_cam->latest_height;
                m_rgb_pixels = keel::move(m_android_cam->latest_rgb);
                ++m_frame_sequence;
                ++m_fps_frame_count;
            }
        }
    }
#endif

    if (m_fps_accum_sec >= 0.5) {
        m_measured_fps = static_cast<f32>(static_cast<f64>(m_fps_frame_count) / m_fps_accum_sec);
        m_fps_accum_sec = 0.0;
        m_fps_frame_count = 0;
    }
}

} // namespace keel::mobile

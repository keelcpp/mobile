#include "keel/mobile/system.h"

#include "keel/algo.h"
#include "keel/math.h"
#include "keel/memory.h"
#include "keel/number.h"

#if defined(__ANDROID__)
#include <android/log.h>
#include <jni.h>
#include <sys/system_properties.h>
#define KEEL_SYS_LOGI(...) __android_log_print(ANDROID_LOG_INFO, "keel::System", __VA_ARGS__)
#elif defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace keel::mobile {

SystemBridge::SystemBridge(Allocator* alloc)
    : m_alloc(alloc ? alloc : default_allocator()) {
    for (usize i = 0; i < kPermissionCount; ++i) {
        m_permissions[i] = PermissionStatus::Unknown;
    }
}

SystemBridge::~SystemBridge() noexcept {
    shutdown();
}

SystemBridge::SystemBridge(SystemBridge&& other) noexcept
    : m_alloc(other.m_alloc)
    , m_jni_env(other.m_jni_env)
    , m_android_activity(other.m_android_activity)
    , m_device_info(other.m_device_info)
    , m_safe_area(other.m_safe_area)
    , m_screen_orientation(other.m_screen_orientation)
    , m_battery(other.m_battery)
    , m_permissions(other.m_permissions)
    , m_initialized(other.m_initialized)
    , m_haptics_enabled(other.m_haptics_enabled)
    , m_haptic_count(other.m_haptic_count)
    , m_poll_timer_sec(other.m_poll_timer_sec) {
    other.m_jni_env = nullptr;
    other.m_android_activity = nullptr;
    other.m_initialized = false;
}

SystemBridge& SystemBridge::operator=(SystemBridge&& other) noexcept {
    if (this != &other) {
        shutdown();
        m_alloc = other.m_alloc;
        m_jni_env = other.m_jni_env;
        m_android_activity = other.m_android_activity;
        m_device_info = other.m_device_info;
        m_safe_area = other.m_safe_area;
        m_screen_orientation = other.m_screen_orientation;
        m_battery = other.m_battery;
        m_permissions = other.m_permissions;
        m_initialized = other.m_initialized;
        m_haptics_enabled = other.m_haptics_enabled;
        m_haptic_count = other.m_haptic_count;
        m_poll_timer_sec = other.m_poll_timer_sec;

        other.m_jni_env = nullptr;
        other.m_android_activity = nullptr;
        other.m_initialized = false;
    }
    return *this;
}

Error SystemBridge::initialize(void* jni_env, void* android_activity) {
    if (m_initialized) return Error::ok();

    if (jni_env) m_jni_env = jni_env;
    if (android_activity) m_android_activity = android_activity;

    query_host_device_info();
    refresh_android_permissions();
    poll_battery_status();

    m_initialized = true;
    return Error::ok();
}

void SystemBridge::shutdown() noexcept {
    m_initialized = false;
}

void SystemBridge::query_host_device_info() {
#if defined(__ANDROID__)
    m_device_info.platform_name = FixedString<64>("Android");
    m_device_info.is_simulator = false;

    char prop_buf[PROP_VALUE_MAX] = {0};
    if (__system_property_get("ro.product.manufacturer", prop_buf) > 0) {
        m_device_info.manufacturer = FixedString<64>(StringRef(prop_buf));
    }
    if (__system_property_get("ro.product.model", prop_buf) > 0) {
        m_device_info.model = FixedString<64>(StringRef(prop_buf));
    }
    if (__system_property_get("ro.build.version.release", prop_buf) > 0) {
        m_device_info.os_version = FixedString<64>(StringRef(prop_buf));
    }
    if (__system_property_get("ro.build.version.sdk", prop_buf) > 0) {
        m_device_info.sdk_int = parse_i32(StringRef(prop_buf)).value_or(0);
    }
    KEEL_SYS_LOGI("Device: %s %s (Android %s, SDK %d)",
                  m_device_info.manufacturer.c_str(),
                  m_device_info.model.c_str(),
                  m_device_info.os_version.c_str(),
                  m_device_info.sdk_int);
#elif defined(_WIN32)
    m_device_info.platform_name = FixedString<64>("Windows");
    m_device_info.is_simulator = false;
#elif defined(__APPLE__)
    m_device_info.platform_name = FixedString<64>("Apple");
    m_device_info.is_simulator = false;
#else
    m_device_info.platform_name = FixedString<64>("Linux");
    m_device_info.is_simulator = false;
#endif
}

void SystemBridge::poll_battery_status() {
#if defined(__ANDROID__)
    if (m_jni_env && m_android_activity) {
        auto* env = static_cast<JNIEnv*>(m_jni_env);
        auto activity = static_cast<jobject>(m_android_activity);
        jclass activity_cls = env->GetObjectClass(activity);
        if (activity_cls) {
            jmethodID get_service = env->GetMethodID(
                activity_cls, "getSystemService", "(Ljava/lang/String;)Ljava/lang/Object;");
            if (get_service) {
                jstring bm_name = env->NewStringUTF("batterymanager");
                jobject bm_obj = env->CallObjectMethod(activity, get_service, bm_name);
                env->DeleteLocalRef(bm_name);
                if (!env->ExceptionCheck() && bm_obj) {
                    jclass bm_cls = env->GetObjectClass(bm_obj);
                    if (bm_cls) {
                        jmethodID get_int_prop = env->GetMethodID(bm_cls, "getIntProperty", "(I)I");
                        if (get_int_prop) {
                            const jint cap = env->CallIntMethod(bm_obj, get_int_prop, 4);
                            if (!env->ExceptionCheck() && cap >= 0 && cap <= 100) {
                                m_battery.level_pct = static_cast<f32>(cap);
                                m_battery.has_battery = true;
                            }
                        }
                        jmethodID is_charging = env->GetMethodID(bm_cls, "isCharging", "()Z");
                        if (is_charging) {
                            m_battery.is_charging = (env->CallBooleanMethod(bm_obj, is_charging) == JNI_TRUE);
                        }
                        env->DeleteLocalRef(bm_cls);
                    }
                    env->DeleteLocalRef(bm_obj);
                }
            }
            env->DeleteLocalRef(activity_cls);
        }
        if (env->ExceptionCheck()) {
            env->ExceptionClear();
        }
    }
#elif defined(_WIN32)
    SYSTEM_POWER_STATUS sps{};
    if (GetSystemPowerStatus(&sps)) {
        const bool no_system_battery = (sps.BatteryFlag & 128) != 0;
        if (!no_system_battery && sps.BatteryLifePercent <= 100) {
            m_battery.level_pct = static_cast<f32>(sps.BatteryLifePercent);
            m_battery.has_battery = true;
        }
        m_battery.is_charging = (sps.ACLineStatus == 1) || ((sps.BatteryFlag & 8) != 0);
    }
#endif
}

void SystemBridge::refresh_android_permissions() {
#if defined(__ANDROID__)
    if (!m_jni_env || !m_android_activity) return;
    auto* env = static_cast<JNIEnv*>(m_jni_env);
    auto activity = static_cast<jobject>(m_android_activity);
    jclass activity_cls = env->GetObjectClass(activity);
    if (!activity_cls) return;

    jmethodID check_self = env->GetMethodID(activity_cls, "checkSelfPermission", "(Ljava/lang/String;)I");
    if (check_self) {
        for (usize i = 0; i < kPermissionCount; ++i) {
            const auto perm = static_cast<Permission>(i);
            const StringRef perm_str = android_permission_string(perm);
            if (perm_str.empty()) continue;

            FixedString<64> perm_buf(perm_str);
            jstring jperm = env->NewStringUTF(perm_buf.c_str());
            const jint res = env->CallIntMethod(activity, check_self, jperm);
            env->DeleteLocalRef(jperm);
            if (!env->ExceptionCheck()) {
                m_permissions[i] = (res == 0) ? PermissionStatus::Granted : PermissionStatus::Denied;
            } else {
                env->ExceptionClear();
            }
        }
    }
    env->DeleteLocalRef(activity_cls);
#else
    for (usize i = 0; i < kPermissionCount; ++i) {
        if (m_permissions[i] == PermissionStatus::Unknown) {
            m_permissions[i] = PermissionStatus::Granted;
        }
    }
#endif
}

void SystemBridge::update_frame(f64 dt_seconds) {
    if (!keel::is_finite(dt_seconds) || dt_seconds <= 0.0) return;
    m_poll_timer_sec += dt_seconds;
    if (m_poll_timer_sec < 1.5) return;
    m_poll_timer_sec = 0.0;

    refresh_android_permissions();
    poll_battery_status();
}

PermissionStatus SystemBridge::permission_status(Permission perm) const noexcept {
    const usize idx = static_cast<usize>(perm);
    if (idx >= kPermissionCount) return PermissionStatus::Denied;
    return m_permissions[idx];
}

void SystemBridge::set_permission_status(Permission perm, PermissionStatus status) noexcept {
    const usize idx = static_cast<usize>(perm);
    if (idx < kPermissionCount) {
        m_permissions[idx] = status;
    }
}

StringRef SystemBridge::android_permission_string(Permission perm) noexcept {
    switch (perm) {
        case Permission::Camera:         return "android.permission.CAMERA";
        case Permission::RecordAudio:    return "android.permission.RECORD_AUDIO";
        case Permission::FineLocation:   return "android.permission.ACCESS_FINE_LOCATION";
        case Permission::CoarseLocation: return "android.permission.ACCESS_COARSE_LOCATION";
        case Permission::BodySensors:    return "android.permission.BODY_SENSORS";
        case Permission::Bluetooth:      return "android.permission.BLUETOOTH_CONNECT";
        case Permission::Notifications:  return "android.permission.POST_NOTIFICATIONS";
        case Permission::Count:          break;
    }
    return {};
}

StringRef SystemBridge::permission_display_name(Permission perm) noexcept {
    switch (perm) {
        case Permission::Camera:         return "Camera";
        case Permission::RecordAudio:    return "Microphone";
        case Permission::FineLocation:   return "Precise Location (GNSS)";
        case Permission::CoarseLocation: return "Approximate Location";
        case Permission::BodySensors:    return "Body & Motion Sensors";
        case Permission::Bluetooth:      return "Bluetooth Devices";
        case Permission::Notifications:  return "Notifications";
        case Permission::Count:          break;
    }
    return "Unknown";
}

void SystemBridge::request_permission(Permission perm, PermissionCallback callback) {
    const usize idx = static_cast<usize>(perm);
    if (idx >= kPermissionCount) {
        if (callback) callback(perm, PermissionStatus::Denied);
        return;
    }

#if defined(__ANDROID__)
    if (m_jni_env && m_android_activity) {
        auto* env = static_cast<JNIEnv*>(m_jni_env);
        auto activity = static_cast<jobject>(m_android_activity);
        jclass activity_cls = env->GetObjectClass(activity);
        if (activity_cls) {
            const StringRef perm_str = android_permission_string(perm);
            FixedString<64> perm_buf(perm_str);
            jmethodID check_self = env->GetMethodID(activity_cls, "checkSelfPermission", "(Ljava/lang/String;)I");
            jstring jperm = env->NewStringUTF(perm_buf.c_str());
            if (check_self && env->CallIntMethod(activity, check_self, jperm) == 0) {
                env->DeleteLocalRef(jperm);
                env->DeleteLocalRef(activity_cls);
                m_permissions[idx] = PermissionStatus::Granted;
                if (callback) callback(perm, PermissionStatus::Granted);
                return;
            }
            if (env->ExceptionCheck()) env->ExceptionClear();

            jmethodID req_perms = env->GetMethodID(activity_cls, "requestPermissions", "([Ljava/lang/String;I)V");
            jclass str_cls = env->FindClass("java/lang/String");
            if (req_perms && str_cls) {
                jobjectArray arr = env->NewObjectArray(1, str_cls, jperm);
                if (arr) {
                    env->CallVoidMethod(activity, req_perms, arr, static_cast<jint>(100 + idx));
                    env->DeleteLocalRef(arr);
                }
            }
            if (str_cls) env->DeleteLocalRef(str_cls);
            env->DeleteLocalRef(jperm);
            env->DeleteLocalRef(activity_cls);
            if (env->ExceptionCheck()) env->ExceptionClear();
            return;
        }
    }
#endif

    if (m_permissions[idx] == PermissionStatus::Unknown) {
        m_permissions[idx] = PermissionStatus::Granted;
    }
    if (callback) {
        callback(perm, m_permissions[idx]);
    }
}

Error SystemBridge::trigger_haptic(HapticStyle style) noexcept {
    if (!m_haptics_enabled) return Error::ok();

    u32 duration_ms = 12;
    switch (style) {
        case HapticStyle::Selection: duration_ms = 8;  break;
        case HapticStyle::Light:     duration_ms = 14; break;
        case HapticStyle::Medium:    duration_ms = 25; break;
        case HapticStyle::Heavy:     duration_ms = 45; break;
        case HapticStyle::Success:   duration_ms = 30; break;
        case HapticStyle::Warning:   duration_ms = 40; break;
        case HapticStyle::Error:     duration_ms = 60; break;
    }
    return vibrate_ms(duration_ms);
}

Error SystemBridge::vibrate_ms(u32 duration_ms) noexcept {
    if (!m_haptics_enabled || duration_ms == 0) return Error::ok();
    ++m_haptic_count;

#if defined(__ANDROID__)
    if (m_jni_env && m_android_activity) {
        auto* env = static_cast<JNIEnv*>(m_jni_env);
        auto activity = static_cast<jobject>(m_android_activity);
        jclass activity_cls = env->GetObjectClass(activity);
        if (activity_cls) {
            jmethodID get_service = env->GetMethodID(
                activity_cls, "getSystemService", "(Ljava/lang/String;)Ljava/lang/Object;");
            if (get_service) {
                jstring service_name = env->NewStringUTF("vibrator");
                jobject vibrator = env->CallObjectMethod(activity, get_service, service_name);
                env->DeleteLocalRef(service_name);
                if (vibrator) {
                    jclass vib_cls = env->GetObjectClass(vibrator);
                    if (vib_cls) {
                        jmethodID vib_method = env->GetMethodID(vib_cls, "vibrate", "(J)V");
                        if (vib_method) {
                            env->CallVoidMethod(vibrator, vib_method, static_cast<jlong>(duration_ms));
                        }
                        env->DeleteLocalRef(vib_cls);
                    }
                    env->DeleteLocalRef(vibrator);
                }
            }
            env->DeleteLocalRef(activity_cls);
        }
        if (env->ExceptionCheck()) {
            env->ExceptionClear();
            return Error{ErrorCode::IoError};
        }
    }
#endif
    return Error::ok();
}

Error SystemBridge::show_native_toast(StringRef message, bool long_duration) {
    if (message.empty()) return Error{ErrorCode::InvalidArgument};
#if defined(__ANDROID__)
    if (!m_jni_env || !m_android_activity) return Error{ErrorCode::NotSupported};
    auto* env = static_cast<JNIEnv*>(m_jni_env);
    auto activity = static_cast<jobject>(m_android_activity);
    jclass toast_cls = env->FindClass("android/widget/Toast");
    if (!toast_cls) return Error{ErrorCode::NotSupported};

    jmethodID make_text = env->GetStaticMethodID(
        toast_cls,
        "makeText",
        "(Landroid/content/Context;Ljava/lang/CharSequence;I)Landroid/widget/Toast;"
    );
    jmethodID show_method = env->GetMethodID(toast_cls, "show", "()V");
    if (make_text && show_method) {
        SmallString<256> msg_buf(message);
        jstring jmsg = env->NewStringUTF(msg_buf.c_str());
        jobject toast_obj = env->CallStaticObjectMethod(
            toast_cls, make_text, activity, jmsg, static_cast<jint>(long_duration ? 1 : 0));
        env->DeleteLocalRef(jmsg);
        if (!env->ExceptionCheck() && toast_obj) {
            env->CallVoidMethod(toast_obj, show_method);
            env->DeleteLocalRef(toast_obj);
        }
    }
    env->DeleteLocalRef(toast_cls);
    if (env->ExceptionCheck()) {
        env->ExceptionClear();
        return Error{ErrorCode::IoError};
    }
    return Error::ok();
#else
    (void)long_duration;
    return Error{ErrorCode::NotSupported};
#endif
}

} // namespace keel::mobile

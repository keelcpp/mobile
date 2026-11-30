#pragma once

#include "keel/array.h"
#include "keel/error.h"
#include "keel/mobile/types.h"

namespace keel::mobile {

struct AudioCaptureOptions {
    u32 sample_rate = 48000;
    usize window_samples = 4096;
    bool require_hardware = false; // When false, succeeds in headless mode if no mic is available
};

// Real-time Microphone PCM Audio Capture HAL.
// Native hardware backends:
// - Android: NDK AAudio (<aaudio/AAudio.h>) low-latency microphone stream
// - Windows: WinMM waveIn PCM capture
// - Headless / External injection: push_samples(ArrayRef<f32>)
class AudioCapture {
public:
    static constexpr u32 kDefaultSampleRate = 48000;
    static constexpr usize kDefaultWindowSamples = 4096;

    explicit AudioCapture(Allocator* alloc = nullptr);
    ~AudioCapture() noexcept;

    AudioCapture(const AudioCapture&) = delete;
    AudioCapture& operator=(const AudioCapture&) = delete;
    AudioCapture(AudioCapture&& other) noexcept;
    AudioCapture& operator=(AudioCapture&& other) noexcept;

    [[nodiscard]] Error initialize(const AudioCaptureOptions& options = {});
    [[nodiscard]] Error initialize(u32 sample_rate, bool require_hardware = false) {
        AudioCaptureOptions opts{};
        opts.sample_rate = sample_rate;
        opts.require_hardware = require_hardware;
        return initialize(opts);
    }
    void shutdown() noexcept;

    [[nodiscard]] bool is_initialized() const noexcept { return m_initialized; }
    [[nodiscard]] bool has_hardware_stream() const noexcept { return m_has_hardware_stream; }

    [[nodiscard]] Error set_capturing(bool enabled) noexcept;
    [[nodiscard]] bool is_capturing() const noexcept { return m_capturing; }

    // Feeds external or simulated mono PCM samples in [-1..+1] (NaN/Inf sanitized to 0).
    void push_samples(ArrayRef<f32> samples);

    // Polls latest captured hardware PCM samples into the sliding window.
    void update_frame(f64 dt_seconds);

    [[nodiscard]] u32 sample_rate() const noexcept { return m_sample_rate; }
    [[nodiscard]] ArrayRef<f32> waveform_samples() const noexcept KEEL_LIFETIMEBOUND { return m_waveform; }
    [[nodiscard]] u64 sample_sequence() const noexcept { return m_sample_sequence; }

private:
    bool open_hardware_stream();
    void close_hardware_stream() noexcept;
    bool poll_hardware_stream();

    struct NativeAudioState;
    Allocator* m_alloc = nullptr;
    NativeAudioState* m_native = nullptr;

    u32 m_sample_rate = kDefaultSampleRate;
    usize m_window_samples = kDefaultWindowSamples;
    Array<f32> m_waveform;
    u64 m_sample_sequence = 0;

    bool m_initialized = false;
    bool m_capturing = false;
    bool m_has_hardware_stream = false;
};

} // namespace keel::mobile

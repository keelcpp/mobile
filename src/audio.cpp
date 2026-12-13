#include "keel/mobile/audio.h"

#include "keel/algo.h"
#include "keel/math.h"
#include "keel/memory.h"
#include "keel/sync.h"

#if defined(__ANDROID__)
#include <aaudio/AAudio.h>
#include <android/log.h>
#elif defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <mmsystem.h>
#endif

namespace keel::mobile {

struct AudioCapture::NativeAudioState {
#if defined(__ANDROID__)
    AAudioStream* stream = nullptr;
    keel::Mutex mutex{};
    Array<f32> staging;

    explicit NativeAudioState(Allocator* alloc) : staging(alloc) {}

    static aaudio_data_callback_result_t on_audio_ready(
        AAudioStream* /*stream*/,
        void* user_data,
        void* audio_data,
        i32 num_frames
    ) {
        auto* self = static_cast<NativeAudioState*>(user_data);
        if (!self || !audio_data || num_frames <= 0) {
            return AAUDIO_CALLBACK_RESULT_CONTINUE;
        }
        const auto* samples = static_cast<const f32*>(audio_data);
        const usize count = as<usize>(num_frames);
        keel::LockGuard<keel::Mutex> lock(self->mutex);
        if (self->staging.size() + count > AudioCapture::kDefaultWindowSamples * 2u) {
            self->staging.clear();
        }
        const usize old_sz = self->staging.size();
        self->staging.resize(old_sz + count);
        mem_copy(self->staging.data() + old_sz, samples, count * sizeof(f32));
        return AAUDIO_CALLBACK_RESULT_CONTINUE;
    }
#elif defined(_WIN32)
    static constexpr usize kNumBuffers = 4;
    static constexpr usize kBufferSamples = 1024;
    HWAVEIN wave_in = nullptr;
    WAVEHDR headers[kNumBuffers]{};
    i16 pcm_buffers[kNumBuffers][kBufferSamples]{};
    bool headers_prepared[kNumBuffers]{};

    explicit NativeAudioState(Allocator* /*alloc*/) noexcept {}
#else
    explicit NativeAudioState(Allocator* /*alloc*/) noexcept {}
#endif
};

AudioCapture::AudioCapture(Allocator* alloc)
    : m_alloc(alloc ? alloc : default_allocator())
    , m_waveform(m_alloc) {
    m_waveform.resize(kDefaultWindowSamples, 0.0f);
}

AudioCapture::~AudioCapture() noexcept {
    shutdown();
}

AudioCapture::AudioCapture(AudioCapture&& other) noexcept
    : m_alloc(other.m_alloc)
    , m_native(other.m_native)
    , m_sample_rate(other.m_sample_rate)
    , m_window_samples(other.m_window_samples)
    , m_waveform(keel::move(other.m_waveform))
    , m_sample_sequence(other.m_sample_sequence)
    , m_initialized(other.m_initialized)
    , m_capturing(other.m_capturing)
    , m_has_hardware_stream(other.m_has_hardware_stream) {
    other.m_native = nullptr;
    other.m_initialized = false;
    other.m_capturing = false;
    other.m_has_hardware_stream = false;
}

AudioCapture& AudioCapture::operator=(AudioCapture&& other) noexcept {
    if (this != &other) {
        shutdown();
        m_alloc = other.m_alloc;
        m_native = other.m_native;
        m_sample_rate = other.m_sample_rate;
        m_window_samples = other.m_window_samples;
        m_waveform = keel::move(other.m_waveform);
        m_sample_sequence = other.m_sample_sequence;
        m_initialized = other.m_initialized;
        m_capturing = other.m_capturing;
        m_has_hardware_stream = other.m_has_hardware_stream;

        other.m_native = nullptr;
        other.m_initialized = false;
        other.m_capturing = false;
        other.m_has_hardware_stream = false;
    }
    return *this;
}

bool AudioCapture::open_hardware_stream() {
    close_hardware_stream();
    if (!m_alloc) m_alloc = default_allocator();
    void* state_mem = m_alloc->alloc_bytes(sizeof(NativeAudioState), alignof(NativeAudioState));
    m_native = state_mem ? ::new (state_mem) NativeAudioState(m_alloc) : nullptr;
    if (!m_native) return false;

#if defined(__ANDROID__)
    AAudioStreamBuilder* builder = nullptr;
    if (AAudio_createStreamBuilder(&builder) != AAUDIO_OK || !builder) {
        close_hardware_stream();
        return false;
    }

    AAudioStreamBuilder_setDirection(builder, AAUDIO_DIRECTION_INPUT);
    AAudioStreamBuilder_setSampleRate(builder, as<i32>(m_sample_rate));
    AAudioStreamBuilder_setChannelCount(builder, 1);
    AAudioStreamBuilder_setFormat(builder, AAUDIO_FORMAT_PCM_FLOAT);
    AAudioStreamBuilder_setPerformanceMode(builder, AAUDIO_PERFORMANCE_MODE_LOW_LATENCY);
    AAudioStreamBuilder_setSharingMode(builder, AAUDIO_SHARING_MODE_SHARED);
    AAudioStreamBuilder_setDataCallback(builder, &NativeAudioState::on_audio_ready, m_native);

    const aaudio_result_t open_res = AAudioStreamBuilder_openStream(builder, &m_native->stream);
    AAudioStreamBuilder_delete(builder);

    if (open_res != AAUDIO_OK || !m_native->stream) {
        close_hardware_stream();
        return false;
    }

    const i32 actual_rate = AAudioStream_getSampleRate(m_native->stream);
    if (actual_rate > 0) {
        m_sample_rate = as<u32>(actual_rate);
    }

    if (AAudioStream_requestStart(m_native->stream) != AAUDIO_OK) {
        close_hardware_stream();
        return false;
    }
    return true;
#elif defined(_WIN32)
    if (waveInGetNumDevs() == 0) {
        close_hardware_stream();
        return false;
    }

    WAVEFORMATEX wfx{};
    wfx.wFormatTag = WAVE_FORMAT_PCM;
    wfx.nChannels = 1;
    wfx.nSamplesPerSec = m_sample_rate;
    wfx.wBitsPerSample = 16;
    wfx.nBlockAlign = static_cast<WORD>(wfx.nChannels * (wfx.wBitsPerSample / 8));
    wfx.nAvgBytesPerSec = wfx.nSamplesPerSec * wfx.nBlockAlign;

    if (waveInOpen(&m_native->wave_in, WAVE_MAPPER, &wfx, 0, 0, CALLBACK_NULL) != MMSYSERR_NOERROR ||
        !m_native->wave_in) {
        close_hardware_stream();
        return false;
    }

    for (usize i = 0; i < NativeAudioState::kNumBuffers; ++i) {
        auto& hdr = m_native->headers[i];
        hdr = WAVEHDR{};
        hdr.lpData = reinterpret_cast<LPSTR>(m_native->pcm_buffers[i]);
        hdr.dwBufferLength = static_cast<DWORD>(NativeAudioState::kBufferSamples * sizeof(i16));
        if (waveInPrepareHeader(m_native->wave_in, &hdr, sizeof(WAVEHDR)) == MMSYSERR_NOERROR) {
            m_native->headers_prepared[i] = true;
            waveInAddBuffer(m_native->wave_in, &hdr, sizeof(WAVEHDR));
        }
    }

    if (waveInStart(m_native->wave_in) != MMSYSERR_NOERROR) {
        close_hardware_stream();
        return false;
    }
    return true;
#else
    close_hardware_stream();
    return false;
#endif
}

void AudioCapture::close_hardware_stream() noexcept {
    if (!m_native) return;

#if defined(__ANDROID__)
    if (m_native->stream) {
        AAudioStream_requestStop(m_native->stream);
        AAudioStream_close(m_native->stream);
        m_native->stream = nullptr;
    }
#elif defined(_WIN32)
    if (m_native->wave_in) {
        waveInReset(m_native->wave_in);
        for (usize i = 0; i < NativeAudioState::kNumBuffers; ++i) {
            if (m_native->headers_prepared[i]) {
                waveInUnprepareHeader(m_native->wave_in, &m_native->headers[i], sizeof(WAVEHDR));
                m_native->headers_prepared[i] = false;
            }
        }
        waveInClose(m_native->wave_in);
        m_native->wave_in = nullptr;
    }
#endif

    if (m_alloc) {
        m_alloc->destroy(m_native);
    }
    m_native = nullptr;
    m_has_hardware_stream = false;
}

bool AudioCapture::poll_hardware_stream() {
    if (!m_native) return false;

#if defined(__ANDROID__)
    Array<f32> captured(m_alloc);
    {
        keel::LockGuard<keel::Mutex> lock(m_native->mutex);
        if (!m_native->staging.empty()) {
            captured = keel::move(m_native->staging);
            m_native->staging = Array<f32>(m_alloc);
        }
    }
    if (!captured.empty()) {
        push_samples(captured);
        return true;
    }
    return false;
#elif defined(_WIN32)
    if (!m_native->wave_in) return false;

    bool got_any = false;
    f32 conv_buf[NativeAudioState::kBufferSamples]{};
    constexpr f32 kScale = 1.0f / 32768.0f;

    for (usize i = 0; i < NativeAudioState::kNumBuffers; ++i) {
        auto& hdr = m_native->headers[i];
        if ((hdr.dwFlags & WHDR_DONE) != 0) {
            const usize samples_read = keel::min<usize>(
                hdr.dwBytesRecorded / sizeof(i16),
                NativeAudioState::kBufferSamples
            );
            if (samples_read > 0) {
                const i16* src = m_native->pcm_buffers[i];
                for (usize s = 0; s < samples_read; ++s) {
                    conv_buf[s] = as<f32>(src[s]) * kScale;
                }
                push_samples(ArrayRef<f32>(conv_buf, samples_read));
                got_any = true;
            }
            hdr.dwBytesRecorded = 0;
            waveInAddBuffer(m_native->wave_in, &hdr, sizeof(WAVEHDR));
        }
    }
    return got_any;
#else
    return false;
#endif
}

Error AudioCapture::initialize(const AudioCaptureOptions& options) {
    if (options.sample_rate < 8000u || options.sample_rate > 192000u || options.window_samples == 0) {
        return Error{ErrorCode::InvalidArgument};
    }
    if (m_initialized) {
        shutdown();
    }

    m_sample_rate = options.sample_rate;
    m_window_samples = options.window_samples;
    m_waveform.clear();
    m_waveform.resize(m_window_samples, 0.0f);

    if (open_hardware_stream()) {
        m_has_hardware_stream = true;
    } else {
        m_has_hardware_stream = false;
        if (options.require_hardware) {
            return Error{ErrorCode::NotFound};
        }
    }

    m_initialized = true;
    m_capturing = true;
    return Error::ok();
}

void AudioCapture::shutdown() noexcept {
    close_hardware_stream();
    m_initialized = false;
    m_capturing = false;
}

Error AudioCapture::set_capturing(bool enabled) noexcept {
    if (!m_initialized) return Error{ErrorCode::InvalidArgument};
    m_capturing = enabled;
#if defined(__ANDROID__)
    if (m_native && m_native->stream) {
        const aaudio_result_t r = enabled
            ? AAudioStream_requestStart(m_native->stream)
            : AAudioStream_requestPause(m_native->stream);
        if (r != AAUDIO_OK) return Error{ErrorCode::IoError, as<i32>(r)};
    }
#elif defined(_WIN32)
    if (m_native && m_native->wave_in) {
        const MMRESULT r = enabled
            ? waveInStart(m_native->wave_in)
            : waveInStop(m_native->wave_in);
        if (r != MMSYSERR_NOERROR) return Error{ErrorCode::IoError, as<i32>(r)};
    }
#endif
    return Error::ok();
}

void AudioCapture::push_samples(ArrayRef<f32> samples) {
    if (samples.empty()) return;
    if (m_window_samples == 0) m_window_samples = kDefaultWindowSamples;
    if (m_waveform.size() < m_window_samples) {
        m_waveform.resize(m_window_samples, 0.0f);
    }

    const usize count = samples.size();
    if (count >= m_waveform.size()) {
        const usize offset = count - m_waveform.size();
        for (usize i = 0; i < m_waveform.size(); ++i) {
            const f32 v = samples[offset + i];
            m_waveform[i] = keel::is_finite(v) ? keel::clamp(v, -1.0f, 1.0f) : 0.0f;
        }
    } else {
        const usize keep = m_waveform.size() - count;
        mem_move(m_waveform.data(), m_waveform.data() + count, keep * sizeof(f32));
        for (usize i = 0; i < count; ++i) {
            const f32 v = samples[i];
            m_waveform[keep + i] = keel::is_finite(v) ? keel::clamp(v, -1.0f, 1.0f) : 0.0f;
        }
    }
    ++m_sample_sequence;
}

void AudioCapture::update_frame(f64 dt_seconds) {
    if (!m_capturing || !keel::is_finite(dt_seconds)) return;
    keel::discard(poll_hardware_stream());
}

} // namespace keel::mobile

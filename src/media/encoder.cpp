#include "media/encoder.hpp"

#include <algorithm>
#include <cstdio>
#include <cstring>

#if defined(_WIN32)
#include <windows.h>
#include <codecapi.h>
#include <mfapi.h>
#include <mferror.h>
#include <mfidl.h>
#include <mfreadwrite.h>
#include <strmif.h>
#include <wrl/client.h>

using Microsoft::WRL::ComPtr;

namespace vy {
namespace {

std::wstring wide(const std::string& s) {
    int n = MultiByteToWideChar(CP_UTF8, 0, s.c_str(), -1, nullptr, 0);
    std::wstring w(n, 0);
    MultiByteToWideChar(CP_UTF8, 0, s.c_str(), -1, w.data(), n);
    w.resize(n - 1);
    return w;
}

bool check(HRESULT hr, const char* what) {
    if (FAILED(hr)) std::fprintf(stderr, "Media Foundation: %s failed (0x%08lx)\n", what, (unsigned long)hr);
    return SUCCEEDED(hr);
}

bool startup() {
    static bool ok = [] {
        CoInitializeEx(nullptr, COINIT_MULTITHREADED);
        return check(MFStartup(MF_VERSION), "MFStartup");
    }();
    return ok;
}

void videoType(IMFMediaType* t, const GUID& sub, int w, int h, int fps) {
    t->SetGUID(MF_MT_MAJOR_TYPE, MFMediaType_Video);
    t->SetGUID(MF_MT_SUBTYPE, sub);
    t->SetUINT32(MF_MT_INTERLACE_MODE, MFVideoInterlace_Progressive);
    MFSetAttributeSize(t, MF_MT_FRAME_SIZE, w, h);
    MFSetAttributeRatio(t, MF_MT_FRAME_RATE, fps, 1);
    MFSetAttributeRatio(t, MF_MT_PIXEL_ASPECT_RATIO, 1, 1);
    t->SetUINT32(MF_MT_VIDEO_PRIMARIES, MFVideoPrimaries_BT709);
    t->SetUINT32(MF_MT_TRANSFER_FUNCTION, MFVideoTransFunc_709);
    t->SetUINT32(MF_MT_YUV_MATRIX, MFVideoTransferMatrix_BT709);
    t->SetUINT32(MF_MT_VIDEO_NOMINAL_RANGE, MFNominalRange_16_235);
}

void codecValue(ICodecAPI* api, const GUID& key, ULONG v) {
    VARIANT x;
    VariantInit(&x);
    x.vt = VT_UI4;
    x.ulVal = v;
    api->SetValue(&key, &x);
}

ComPtr<IMFSample> makeSample(const void* data, DWORD bytes, LONGLONG time, LONGLONG dur) {
    ComPtr<IMFMediaBuffer> b;
    ComPtr<IMFSample> s;
    BYTE* p = nullptr;
    if (FAILED(MFCreateMemoryBuffer(bytes, &b)) || FAILED(b->Lock(&p, nullptr, nullptr))) return nullptr;
    std::memcpy(p, data, bytes);
    b->Unlock();
    b->SetCurrentLength(bytes);
    MFCreateSample(&s);
    s->AddBuffer(b.Get());
    s->SetSampleTime(time);
    s->SetSampleDuration(dur);
    return s;
}

}  // namespace

struct VideoWriter::Impl {
    ComPtr<IMFSinkWriter> sink;
    DWORD stream = 0;
    int w = 0, h = 0, fps = 60;
    LONGLONG n = 0;
    bool ok = false;
};

VideoWriter::VideoWriter(const std::string& path, int w, int h, int fps, int megabits) : p_(new Impl) {
    p_->w = w; p_->h = h; p_->fps = fps;
    if (!startup()) return;
    ComPtr<IMFAttributes> a;
    MFCreateAttributes(&a, 4);
    a->SetUINT32(MF_READWRITE_ENABLE_HARDWARE_TRANSFORMS, TRUE);
    a->SetUINT32(MF_SINK_WRITER_DISABLE_THROTTLING, TRUE);
    if (!check(MFCreateSinkWriterFromURL(wide(path).c_str(), nullptr, a.Get(), &p_->sink), "create file")) return;
    ComPtr<IMFMediaType> out, in;
    MFCreateMediaType(&out);
    videoType(out.Get(), MFVideoFormat_H264, w, h, fps);
    out->SetUINT32(MF_MT_AVG_BITRATE, (UINT32)megabits * 1000000u);
    out->SetUINT32(MF_MT_MPEG2_PROFILE, eAVEncH264VProfile_High);
    if (!check(p_->sink->AddStream(out.Get(), &p_->stream), "add stream")) return;
    MFCreateMediaType(&in);
    videoType(in.Get(), MFVideoFormat_NV12, w, h, fps);
    in->SetUINT32(MF_MT_DEFAULT_STRIDE, w);
    if (!check(p_->sink->SetInputMediaType(p_->stream, in.Get(), nullptr), "input type")) return;
    ComPtr<ICodecAPI> api;
    if (SUCCEEDED(p_->sink->GetServiceForStream(p_->stream, GUID_NULL, IID_PPV_ARGS(&api)))) {
        codecValue(api.Get(), CODECAPI_AVEncCommonRateControlMode, eAVEncCommonRateControlMode_UnconstrainedVBR);
        codecValue(api.Get(), CODECAPI_AVEncCommonMeanBitRate, (ULONG)megabits * 1000000u);
        codecValue(api.Get(), CODECAPI_AVEncCommonQualityVsSpeed, 100);
        codecValue(api.Get(), CODECAPI_AVEncMPVGOPSize, (ULONG)fps);
        codecValue(api.Get(), CODECAPI_AVEncMPVDefaultBPictureCount, 2);
    }
    p_->ok = check(p_->sink->BeginWriting(), "begin");
}
VideoWriter::~VideoWriter() = default;
bool VideoWriter::ok() const { return p_->ok; }

bool VideoWriter::frame(const std::uint8_t* nv12) {
    if (!p_->ok) return false;
    LONGLONG t0 = p_->n * 10000000LL / p_->fps, t1 = (p_->n + 1) * 10000000LL / p_->fps;
    p_->n++;
    auto s = makeSample(nv12, (DWORD)(p_->w * p_->h * 3 / 2), t0, t1 - t0);
    return s && check(p_->sink->WriteSample(p_->stream, s.Get()), "write frame");
}
bool VideoWriter::finish() {
    if (!p_->ok) return false;
    p_->ok = false;
    bool r = check(p_->sink->Finalize(), "finalize");
    p_->sink.Reset();
    return r;
}

bool assemble(const std::vector<std::string>& segments, const Track* sound, const std::string& path) {
    if (segments.empty() || !startup()) return false;
    ComPtr<IMFSinkWriter> sink;
    if (!check(MFCreateSinkWriterFromURL(wide(path).c_str(), nullptr, nullptr, &sink), "create film")) return false;
    DWORD vs = 0, as = 0;
    LONGLONG offset = 0;
    size_t cursor = 0;
    constexpr size_t CHUNK = 4800 * 2;
    // Interleave: sound is always written slightly ahead of the picture.
    auto audioUntil = [&](LONGLONG t) {
        while (sound && cursor < sound->pcm.size()) {
            LONGLONG at = (LONGLONG)(cursor / 2) * 10000000LL / sound->rate;
            if (at > t) break;
            size_t n = (std::min)(CHUNK, sound->pcm.size() - cursor);
            auto s = makeSample(sound->pcm.data() + cursor, (DWORD)(n * 2), at, (LONGLONG)(n / 2) * 10000000LL / sound->rate);
            if (!check(sink->WriteSample(as, s.Get()), "write sound")) return false;
            cursor += n;
        }
        return true;
    };
    for (size_t i = 0; i < segments.size(); i++) {
        ComPtr<IMFSourceReader> rd;
        if (!check(MFCreateSourceReaderFromURL(wide(segments[i]).c_str(), nullptr, &rd), segments[i].c_str())) return false;
        ComPtr<IMFMediaType> native;
        const DWORD V = (DWORD)MF_SOURCE_READER_FIRST_VIDEO_STREAM;
        if (!check(rd->GetNativeMediaType(V, 0, &native), "segment type")) return false;
        rd->SetCurrentMediaType(V, nullptr, native.Get());
        if (i == 0) {
            if (!check(sink->AddStream(native.Get(), &vs), "film video") || !check(sink->SetInputMediaType(vs, native.Get(), nullptr), "film passthrough")) return false;
            if (sound) {
                ComPtr<IMFMediaType> aac, pcm;
                MFCreateMediaType(&aac);
                aac->SetGUID(MF_MT_MAJOR_TYPE, MFMediaType_Audio);
                aac->SetGUID(MF_MT_SUBTYPE, MFAudioFormat_AAC);
                aac->SetUINT32(MF_MT_AUDIO_BITS_PER_SAMPLE, 16);
                aac->SetUINT32(MF_MT_AUDIO_SAMPLES_PER_SECOND, sound->rate);
                aac->SetUINT32(MF_MT_AUDIO_NUM_CHANNELS, 2);
                aac->SetUINT32(MF_MT_AUDIO_AVG_BYTES_PER_SECOND, 24000);
                MFCreateMediaType(&pcm);
                pcm->SetGUID(MF_MT_MAJOR_TYPE, MFMediaType_Audio);
                pcm->SetGUID(MF_MT_SUBTYPE, MFAudioFormat_PCM);
                pcm->SetUINT32(MF_MT_AUDIO_BITS_PER_SAMPLE, 16);
                pcm->SetUINT32(MF_MT_AUDIO_SAMPLES_PER_SECOND, sound->rate);
                pcm->SetUINT32(MF_MT_AUDIO_NUM_CHANNELS, 2);
                pcm->SetUINT32(MF_MT_AUDIO_BLOCK_ALIGNMENT, 4);
                pcm->SetUINT32(MF_MT_AUDIO_AVG_BYTES_PER_SECOND, sound->rate * 4);
                if (!check(sink->AddStream(aac.Get(), &as), "film sound") || !check(sink->SetInputMediaType(as, pcm.Get(), nullptr), "sound input")) return false;
            }
            if (!check(sink->BeginWriting(), "begin film")) return false;
        }
        LONGLONG end = offset;
        for (;;) {
            DWORD flags = 0;
            LONGLONG ts = 0;
            ComPtr<IMFSample> s;
            if (!check(rd->ReadSample(V, 0, nullptr, &flags, &ts, &s), "read segment")) return false;
            if (s) {
                LONGLONG dur = 0;
                s->GetSampleDuration(&dur);
                s->SetSampleTime(ts + offset);
                // B-pictures: the decode time stamp moves along with the presentation time
                UINT64 dts = 0;
                if (SUCCEEDED(s->GetUINT64(MFSampleExtension_DecodeTimestamp, &dts)))
                    s->SetUINT64(MFSampleExtension_DecodeTimestamp, dts + offset);
                end = (std::max)(end, ts + offset + dur);
                if (!audioUntil(ts + offset + 2000000) || !check(sink->WriteSample(vs, s.Get()), "write picture")) return false;
            }
            if (flags & MF_SOURCE_READERF_ENDOFSTREAM) break;
        }
        offset = end;
    }
    audioUntil(offset);
    return check(sink->Finalize(), "finalize film");
}

}  // namespace vy

#else
namespace vy {
struct VideoWriter::Impl {};
VideoWriter::VideoWriter(const std::string&, int, int, int, int) {}
VideoWriter::~VideoWriter() = default;
bool VideoWriter::ok() const { return false; }
bool VideoWriter::frame(const std::uint8_t*) { return false; }
bool VideoWriter::finish() { return false; }
bool assemble(const std::vector<std::string>&, const Track*, const std::string&) { return false; }
}  // namespace vy
#endif

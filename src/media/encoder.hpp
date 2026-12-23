#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace vy {

/// Stereo, interleaved 16-bit audio.
struct Track {
    int rate = 48000;
    std::vector<std::int16_t> pcm;
};

/// H.264 (High profile, BT.709) in an MP4 container, through Windows Media Foundation.
class VideoWriter {
public:
    VideoWriter(const std::string& path, int w, int h, int fps, int megabits);
    ~VideoWriter();
    bool ok() const;
    /// w*h*3/2 bytes of NV12.
    bool frame(const std::uint8_t* nv12);
    bool finish();

private:
    struct Impl;
    std::unique_ptr<Impl> p_;
};

/// Joins already encoded segments without touching their pictures and adds the soundtrack as AAC.
bool assemble(const std::vector<std::string>& segments, const Track* sound, const std::string& path);

}  // namespace vy

// A dependency-free PNG writer (stored deflate blocks, "up" filter not needed).
#include "media/image.hpp"

#include <cstdio>
#include <vector>

namespace vy {
namespace {

struct Crc {
    std::uint32_t t[256];
    Crc() {
        for (std::uint32_t i = 0; i < 256; i++) {
            std::uint32_t c = i;
            for (int k = 0; k < 8; k++) c = (c & 1) ? 0xedb88320u ^ (c >> 1) : c >> 1;
            t[i] = c;
        }
    }
    std::uint32_t run(const std::uint8_t* d, size_t n) const {
        std::uint32_t c = 0xffffffffu;
        for (size_t i = 0; i < n; i++) c = t[(c ^ d[i]) & 255] ^ (c >> 8);
        return ~c;
    }
};

void be32(std::vector<std::uint8_t>& v, std::uint32_t x) {
    for (int s = 24; s >= 0; s -= 8) v.push_back((std::uint8_t)(x >> s));
}

void chunk(std::FILE* f, const Crc& crc, const char* tag, const std::vector<std::uint8_t>& data) {
    std::vector<std::uint8_t> b(tag, tag + 4), head;
    b.insert(b.end(), data.begin(), data.end());
    be32(head, (std::uint32_t)data.size());
    std::fwrite(head.data(), 1, 4, f);
    std::fwrite(b.data(), 1, b.size(), f);
    head.clear();
    be32(head, crc.run(b.data(), b.size()));
    std::fwrite(head.data(), 1, 4, f);
}

}  // namespace

bool writePng(const std::string& path, int w, int h, const std::uint8_t* rgb) {
    std::FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) return false;
    static const Crc crc;
    const std::uint8_t sig[8] = {137, 80, 78, 71, 13, 10, 26, 10};
    std::fwrite(sig, 1, 8, f);
    std::vector<std::uint8_t> ihdr;
    be32(ihdr, (std::uint32_t)w);
    be32(ihdr, (std::uint32_t)h);
    ihdr.insert(ihdr.end(), {8, 2, 0, 0, 0});
    chunk(f, crc, "IHDR", ihdr);

    const size_t row = (size_t)w * 3 + 1;
    std::vector<std::uint8_t> raw(row * h);
    for (int y = 0; y < h; y++) {
        raw[row * y] = 0;
        std::copy(rgb + (size_t)y * w * 3, rgb + (size_t)(y + 1) * w * 3, raw.begin() + row * y + 1);
    }
    std::vector<std::uint8_t> z{0x78, 0x01};
    std::uint32_t a = 1, b = 0;
    for (std::uint8_t c : raw) { a = (a + c) % 65521; b = (b + a) % 65521; }
    for (size_t i = 0; i < raw.size(); i += 65535) {
        size_t n = raw.size() - i < 65535 ? raw.size() - i : 65535;
        z.push_back(i + n == raw.size());
        z.push_back((std::uint8_t)n); z.push_back((std::uint8_t)(n >> 8));
        z.push_back((std::uint8_t)~n); z.push_back((std::uint8_t)(~n >> 8));
        z.insert(z.end(), raw.begin() + i, raw.begin() + i + n);
    }
    be32(z, (b << 16) | a);
    chunk(f, crc, "IDAT", z);
    chunk(f, crc, "IEND", {});
    std::fclose(f);
    return true;
}

}  // namespace vy

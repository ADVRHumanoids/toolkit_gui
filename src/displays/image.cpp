#include "displays/image.hpp"

#include <stb_image.h>

#include <cstring>

namespace toolkit_gui {

namespace {

Frame failed(std::string why)
{
    Frame f;
    f.description = std::move(why);
    return f;
}

} // namespace

Frame fromRaw(const sensor_msgs::msg::Image& img)
{
    const std::string& e = img.encoding;
    const int channels = e == "rgb8" || e == "bgr8" || e == "8UC3"    ? 3
                         : e == "rgba8" || e == "bgra8" || e == "8UC4" ? 4
                         : e == "mono8" || e == "8UC1"                 ? 1
                         : e == "mono16" || e == "16UC1"               ? 2
                         : e == "32FC1"                                ? -4
                                                                       : 0;
    if (channels == 0) {
        return failed("unsupported encoding '" + e + "'");
    }
    const std::size_t w = img.width, h = img.height, bytes = static_cast<std::size_t>(std::abs(channels));
    if (w == 0 || h == 0 || img.step < w * bytes || img.data.size() < std::size_t{ img.step } * h) {
        return failed("malformed: " + std::to_string(w) + " x " + std::to_string(h) + ", step " +
                      std::to_string(img.step) + ", " + std::to_string(img.data.size()) + " bytes");
    }
    Frame f;
    f.width = static_cast<int>(w), f.height = static_cast<int>(h), f.ok = true;
    f.description = std::to_string(w) + " x " + std::to_string(h) + " " + e;
    if (channels == 2 || channels == -4) {
        const bool swap = img.is_bigendian != 0;
        f.values.resize(w * h);
        for (std::size_t y = 0; y < h; ++y) {
            const std::uint8_t* row = img.data.data() + y * img.step;
            for (std::size_t x = 0; x < w; ++x) {
                std::uint8_t b[4];
                std::memcpy(b, row + x * bytes, bytes);
                if (swap) {
                    std::reverse(b, b + bytes);
                }
                if (channels == 2) {
                    std::uint16_t u;
                    std::memcpy(&u, b, 2);
                    f.values[y * w + x] = u;
                } else {
                    std::memcpy(&f.values[y * w + x], b, 4);
                }
            }
        }
        return f;
    }
    const bool bgr = e == "bgr8" || e == "8UC3" || e == "bgra8" || e == "8UC4";
    f.rgba.assign(w * h * 4, 255);
    for (std::size_t y = 0; y < h; ++y) {
        const std::uint8_t* row = img.data.data() + y * img.step;
        for (std::size_t x = 0; x < w; ++x) {
            const std::uint8_t* p = row + x * bytes;
            std::uint8_t* q = f.rgba.data() + (y * w + x) * 4;
            if (channels == 1) {
                q[0] = q[1] = q[2] = p[0];
            } else {
                q[0] = p[bgr ? 2 : 0], q[1] = p[1], q[2] = p[bgr ? 0 : 2];
            }
        }
    }
    return f;
}

Frame fromCompressed(const sensor_msgs::msg::CompressedImage& img)
{
    const std::string& format = img.format;
    const auto* data = img.data.data();
    int size = static_cast<int>(img.data.size());
    // compressedDepth: header {int32 format, float depthQuantA, float depthQuantB}, then a PNG.
    const bool depth = format.find("compressedDepth") != std::string::npos;
    float quant[2] = { 0.0f, 0.0f };
    if (depth) {
        if (format.find("rvl") != std::string::npos) {
            return failed("unsupported format '" + format + "' (RVL)");
        }
        if (size <= 12) {
            return failed("malformed compressedDepth: " + std::to_string(size) + " bytes");
        }
        std::memcpy(quant, data + 4, 8);
        data += 12, size -= 12;
    }
    int w = 0, h = 0, n = 0;
    Frame f;
    if (stbi_is_16_bit_from_memory(data, size)) {
        std::uint16_t* p = stbi_load_16_from_memory(data, size, &w, &h, &n, 1);
        if (!p) {
            return failed("cannot decode '" + format + "': " + stbi_failure_reason());
        }
        f.values.assign(p, p + std::size_t(w) * h);
        stbi_image_free(p);
        // 32FC1 compressedDepth: inverse depth, 0 for none.
        if (depth && format.rfind("32FC1", 0) == 0) {
            for (float& v : f.values) {
                v = v == 0.0f ? std::numeric_limits<float>::quiet_NaN() : quant[0] / (v - quant[1]);
            }
        }
    } else {
        std::uint8_t* p = stbi_load_from_memory(data, size, &w, &h, &n, 4);
        if (!p) {
            return failed("cannot decode '" + format + "': " + stbi_failure_reason());
        }
        f.rgba.assign(p, p + std::size_t(w) * h * 4);
        stbi_image_free(p);
    }
    f.width = w, f.height = h, f.ok = true;
    f.description = std::to_string(w) + " x " + std::to_string(h) + " " + format;
    return f;
}

std::unique_ptr<Display> makeImage(const YAML::Node& cfg, bool compressed)
{
    return std::make_unique<ImageDisplay>(cfg, compressed);
}

} // namespace toolkit_gui

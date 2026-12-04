#include "Texture.h"

#define STB_IMAGE_IMPLEMENTATION
#include "../../third_party/stb_image.h"

#include <algorithm>
#include <cmath>
#include <iostream>

bool Texture::loadFromFile(const std::string& filepath) {
    int w = 0, h = 0, c = 0;
    unsigned char* img = stbi_load(filepath.c_str(), &w, &h, &c, 3);
    if (!img) {
        return false;
    }
    width = w;
    height = h;
    channels = 3;
    data.assign(img, img + (w * h * 3));
    stbi_image_free(img);
    return true;
}

Vec3 Texture::sample(const Vec2& uv) const {
    if (!isValid()) {
        return Vec3(0.0f, 0.0f, 0.0f);
    }

    // Wrap UVs outside [0, 1] (tiling); keep exact 0 and 1 so edges don't sample the opposite side
    float u = (uv.u < 0.0f || uv.u > 1.0f) ? uv.u - std::floor(uv.u) : uv.u;
    float v = (uv.v < 0.0f || uv.v > 1.0f) ? uv.v - std::floor(uv.v) : uv.v;
    u = std::clamp(u, 0.0f, 1.0f);
    v = std::clamp(v, 0.0f, 1.0f);

    // Bilinear interpolation for smooth texture sampling
    float fx = u * static_cast<float>(width - 1);
    float fy = (1.0f - v) * static_cast<float>(height - 1);

    int x0 = std::clamp(static_cast<int>(fx), 0, width - 1);
    int y0 = std::clamp(static_cast<int>(fy), 0, height - 1);
    int x1 = std::min(x0 + 1, width - 1);
    int y1 = std::min(y0 + 1, height - 1);

    float dx = fx - static_cast<float>(x0);
    float dy = fy - static_cast<float>(y0);

    auto fetch = [this](int x, int y) -> Vec3 {
        size_t idx = (static_cast<size_t>(y) * width + x) * 3;
        return Vec3(
            static_cast<float>(data[idx + 0]),
            static_cast<float>(data[idx + 1]),
            static_cast<float>(data[idx + 2])
        );
    };

    Vec3 c00 = fetch(x0, y0);
    Vec3 c10 = fetch(x1, y0);
    Vec3 c01 = fetch(x0, y1);
    Vec3 c11 = fetch(x1, y1);

    Vec3 c0 = c00 * (1.0f - dx) + c10 * dx;
    Vec3 c1 = c01 * (1.0f - dx) + c11 * dx;
    return c0 * (1.0f - dy) + c1 * dy;
}

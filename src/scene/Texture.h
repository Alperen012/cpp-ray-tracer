#pragma once

#include "../math/Vec3.h"
#include <string>
#include <vector>

class Texture {
public:
    int width = 0;
    int height = 0;
    int channels = 0;
    std::vector<unsigned char> data;

    Texture() = default;

    bool loadFromFile(const std::string& filepath);
    bool isValid() const { return !data.empty() && width > 0 && height > 0; }

    // Returns texture RGB color in range [0, 255] at (u, v) in [0, 1]
    Vec3 sample(const Vec2& uv) const;
};

#pragma once

#include "../math/Vec3.h"

struct Material {
    int id = 1;
    Vec3 ambient = Vec3(0.1f, 0.1f, 0.1f);          // ka in [0, 1]^3
    Vec3 diffuse = Vec3(0.7f, 0.7f, 0.7f);          // kd in [0, 1]^3
    Vec3 specular = Vec3(0.0f, 0.0f, 0.0f);         // ks in [0, 1]^3
    float phongExponent = 1.0f;                     // p >= 1
    Vec3 mirrorReflectance = Vec3(0.0f, 0.0f, 0.0f);// km in [0, 1]^3
    float textureFactor = 0.0f;                     // t in [0, 1]
};

#pragma once

#include "../math/Vec3.h"

struct PointLight {
    int id = 1;
    Vec3 position;
    Vec3 intensity; // (Ir, Ig, Ib)

    // Inverse-square law: E = I / d^2
    Vec3 irradianceAt(float distanceSquared) const {
        if (distanceSquared < 1e-8f) return intensity;
        return intensity / distanceSquared;
    }
};

struct TriangularLight {
    int id = 1;
    Vec3 v1, v2, v3;
    Vec3 intensity;
    Vec3 direction; // Emission direction d_light = normalize((v1 - v2) x (v1 - v3))

    void computeDirection() {
        direction = cross(v1 - v2, v1 - v3).normalized();
    }
};

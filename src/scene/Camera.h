#pragma once

#include "../math/Vec3.h"
#include "../math/Ray.h"

struct Camera {
    Vec3 position = Vec3(0.0f, 0.0f, 0.0f);
    Vec3 gaze = Vec3(0.0f, 0.0f, -1.0f);
    Vec3 up = Vec3(0.0f, 1.0f, 0.0f);
    float left = -1.0f;
    float right = 1.0f;
    float bottom = -1.0f;
    float top = 1.0f;
    float nearDistance = 1.0f;
    int imageWidth = 800;
    int imageHeight = 800;

    // Precomputed camera coordinate basis (u, v, w) and image plane top-left corner
    Vec3 u, v, w;
    Vec3 topLeftCorner;
    float pixelWidth = 0.0f;
    float pixelHeight = 0.0f;

    void initialize() {
        // w points opposite to gaze direction
        w = (-gaze).normalized();
        // u points to the right
        u = cross(up, w).normalized();
        // v points orthogonal up
        v = cross(w, u).normalized();

        Vec3 planeCenter = position - nearDistance * w;
        topLeftCorner = planeCenter + left * u + top * v;
        pixelWidth = (right - left) / static_cast<float>(imageWidth);
        pixelHeight = (top - bottom) / static_cast<float>(imageHeight);
    }

    // Generate primary ray through center of pixel (x, y) where x in [0, width-1], y in [0, height-1]
    Ray generateRay(int x, int y) const {
        float su = (static_cast<float>(x) + 0.5f) * pixelWidth;
        float sv = (static_cast<float>(y) + 0.5f) * pixelHeight;
        Vec3 pixelSample = topLeftCorner + su * u - sv * v;
        Vec3 dir = (pixelSample - position).normalized();
        return Ray(position, dir);
    }
};

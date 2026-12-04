#pragma once

#include "../math/Vec3.h"
#include "../math/Ray.h"
#include <limits>
#include <algorithm>
#include <cmath>

struct AABB {
    Vec3 min;
    Vec3 max;

    AABB()
        : min(std::numeric_limits<float>::infinity()),
          max(-std::numeric_limits<float>::infinity()) {}

    AABB(const Vec3& min_, const Vec3& max_) : min(min_), max(max_) {}

    void expand(const Vec3& p) {
        min = minVec3(min, p);
        max = maxVec3(max, p);
    }

    void expand(const AABB& box) {
        min = minVec3(min, box.min);
        max = maxVec3(max, box.max);
    }

    Vec3 centroid() const {
        return (min + max) * 0.5f;
    }

    Vec3 extent() const {
        return max - min;
    }

    int longestAxis() const {
        Vec3 ext = extent();
        if (ext.x >= ext.y && ext.x >= ext.z) return 0;
        if (ext.y >= ext.x && ext.y >= ext.z) return 1;
        return 2;
    }

    // Safe reciprocal direction helper: prevents 1/0 = inf and 0 * inf = NaN on grazing axis-aligned rays
    static Vec3 safeInvDirection(const Vec3& dir) {
        const float eps = 1e-20f;
        float dx = (std::fabs(dir.x) < eps) ? (dir.x < 0.0f ? -eps : eps) : dir.x;
        float dy = (std::fabs(dir.y) < eps) ? (dir.y < 0.0f ? -eps : eps) : dir.y;
        float dz = (std::fabs(dir.z) < eps) ? (dir.z < 0.0f ? -eps : eps) : dir.z;
        return Vec3(1.0f / dx, 1.0f / dy, 1.0f / dz);
    }

    // Kay-Kajiya Slab Method for Ray-AABB intersection (NaN-free)
    bool intersect(const Ray& ray, const Vec3& invDir, float tMin, float tMax, float& tNearOut) const {
        float t0 = tMin;
        float t1 = tMax;

        for (int a = 0; a < 3; ++a) {
            float invD = invDir[a];
            float tNear = (min[a] - ray.origin[a]) * invD;
            float tFar  = (max[a] - ray.origin[a]) * invD;

            if (invD < 0.0f) {
                std::swap(tNear, tFar);
            }

            t0 = (tNear > t0) ? tNear : t0;
            t1 = (tFar  < t1) ? tFar  : t1;

            if (t1 < t0) {
                return false;
            }
        }

        tNearOut = t0;
        return true;
    }
};

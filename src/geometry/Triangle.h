#pragma once

#include "../math/Vec3.h"
#include "../math/Ray.h"
#include "AABB.h"
#include <cmath>

struct HitRecord {
    float t = std::numeric_limits<float>::infinity();
    Vec3 point;
    Vec3 normal;
    Vec2 uv;
    int materialId = -1;
    bool hit = false;
};

struct Triangle {
    Vec3 v0, v1, v2;
    Vec2 uv0, uv1, uv2;
    Vec3 n0, n1, n2;

    Triangle() = default;

    Triangle(const Vec3& v0_, const Vec3& v1_, const Vec3& v2_,
             const Vec2& uv0_, const Vec2& uv1_, const Vec2& uv2_,
             const Vec3& n0_, const Vec3& n1_, const Vec3& n2_)
        : v0(v0_), v1(v1_), v2(v2_),
          uv0(uv0_), uv1(uv1_), uv2(uv2_),
          n0(n0_), n1(n1_), n2(n2_) {}

    AABB boundingBox() const {
        const float eps = 1e-5f;
        Vec3 bmin = minVec3(v0, minVec3(v1, v2)) - Vec3(eps);
        Vec3 bmax = maxVec3(v0, maxVec3(v1, v2)) + Vec3(eps);
        return AABB(bmin, bmax);
    }

    Vec3 centroid() const {
        return (v0 + v1 + v2) * (1.0f / 3.0f);
    }

    // Moller-Trumbore ray-triangle intersection algorithm
    bool intersect(const Ray& ray, float tMin, float tMax,
                   float& tOut, Vec3& localNormalOut, Vec2& uvOut) const {
        // The solve runs in double: in float, the rounding error of u, v grows with
        // |origin - v0| / |edge| (~1e3 for small triangles seen from a few units away), so a
        // ray through an edge shared by two triangles could miss both and leave a one-pixel
        // hole in a closed mesh. Double brings that error down to ~1e-13.
        struct D3 { double x, y, z; };
        auto sub = [](const Vec3& a, const Vec3& b) {
            return D3{double(a.x) - b.x, double(a.y) - b.y, double(a.z) - b.z};
        };
        auto crs = [](const D3& a, const D3& b) {
            return D3{a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
        };
        auto dt = [](const D3& a, const D3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; };

        const double EPSILON = 1e-8;
        D3 edge1 = sub(v1, v0);
        D3 edge2 = sub(v2, v0);
        D3 dir{ray.direction.x, ray.direction.y, ray.direction.z};

        D3 pvec = crs(dir, edge2);
        double det = dt(edge1, pvec);

        if (std::fabs(det) < EPSILON) {
            return false; // Ray is parallel to triangle plane
        }

        double invDet = 1.0 / det;
        D3 tvec = sub(ray.origin, v0);
        double u = dt(tvec, pvec) * invDet;
        if (u < 0.0 || u > 1.0) {
            return false;
        }

        D3 qvec = crs(tvec, edge1);
        double v = dt(dir, qvec) * invDet;
        if (v < 0.0 || (u + v) > 1.0) {
            return false;
        }

        double t = dt(edge2, qvec) * invDet;
        if (t < tMin || t >= tMax) {
            return false;
        }

        tOut = float(t);
        float w = float(1.0 - u - v);

        // Barycentric interpolation of UV coordinates and vertex normals
        float uf = float(u), vf = float(v);
        uvOut = w * uv0 + uf * uv1 + vf * uv2;
        Vec3 interpNormal = w * n0 + uf * n1 + vf * n2;
        if (interpNormal.isNonZero()) {
            localNormalOut = interpNormal.normalized();
        } else {
            localNormalOut = cross(v1 - v0, v2 - v0).normalized();
        }

        return true;
    } 
};

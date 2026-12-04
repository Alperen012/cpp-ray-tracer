#pragma once

#include <cmath>
#include <algorithm>
#include <iostream>

struct Vec2 {
    float u, v;

    Vec2() : u(0.0f), v(0.0f) {}
    Vec2(float u_, float v_) : u(u_), v(v_) {}

    Vec2 operator+(const Vec2& o) const { return Vec2(u + o.u, v + o.v); }
    Vec2 operator-(const Vec2& o) const { return Vec2(u - o.u, v - o.v); }
    Vec2 operator*(float s) const { return Vec2(u * s, v * s); }
};

inline Vec2 operator*(float s, const Vec2& v) {
    return Vec2(v.u * s, v.v * s);
}

struct Vec3 {
    float x, y, z;

    Vec3() : x(0.0f), y(0.0f), z(0.0f) {}
    explicit Vec3(float s) : x(s), y(s), z(s) {}
    Vec3(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}

    float operator[](int i) const {
        return (i == 0) ? x : ((i == 1) ? y : z);
    }
    float& operator[](int i) {
        return (i == 0) ? x : ((i == 1) ? y : z);
    }

    Vec3 operator-() const { return Vec3(-x, -y, -z); }

    Vec3 operator+(const Vec3& o) const { return Vec3(x + o.x, y + o.y, z + o.z); }
    Vec3 operator-(const Vec3& o) const { return Vec3(x - o.x, y - o.y, z - o.z); }
    // Component-wise (Hadamard) multiplication, useful for RGB color & reflectance products
    Vec3 operator*(const Vec3& o) const { return Vec3(x * o.x, y * o.y, z * o.z); }
    Vec3 operator*(float s) const { return Vec3(x * s, y * s, z * s); }
    Vec3 operator/(float s) const {
        float inv = 1.0f / s;
        return Vec3(x * inv, y * inv, z * inv);
    }

    Vec3& operator+=(const Vec3& o) {
        x += o.x; y += o.y; z += o.z;
        return *this;
    }
    Vec3& operator*=(float s) {
        x *= s; y *= s; z *= s;
        return *this;
    }

    float lengthSquared() const { return x * x + y * y + z * z; }
    float length() const { return std::sqrt(lengthSquared()); }

    Vec3 normalized() const {
        float len = length();
        if (len > 1e-12f) {
            return (*this) / len;
        }
        return Vec3(0.0f, 0.0f, 0.0f);
    }

    bool isNonZero() const {
        return (std::fabs(x) > 1e-7f) || (std::fabs(y) > 1e-7f) || (std::fabs(z) > 1e-7f);
    }

    Vec3 clamped(float minVal = 0.0f, float maxVal = 255.0f) const {
        return Vec3(
            std::clamp(x, minVal, maxVal),
            std::clamp(y, minVal, maxVal),
            std::clamp(z, minVal, maxVal)
        );
    }
};

inline Vec3 operator*(float s, const Vec3& v) {
    return Vec3(v.x * s, v.y * s, v.z * s);
}

inline float dot(const Vec3& a, const Vec3& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

inline Vec3 cross(const Vec3& a, const Vec3& b) {
    return Vec3(
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    );
}

// Mirror reflection formula: r = d - 2(d . n)n
inline Vec3 reflect(const Vec3& d, const Vec3& n) {
    return d - 2.0f * dot(d, n) * n;
}

inline Vec3 minVec3(const Vec3& a, const Vec3& b) {
    return Vec3(std::min(a.x, b.x), std::min(a.y, b.y), std::min(a.z, b.z));
}

inline Vec3 maxVec3(const Vec3& a, const Vec3& b) {
    return Vec3(std::max(a.x, b.x), std::max(a.y, b.y), std::max(a.z, b.z));
}

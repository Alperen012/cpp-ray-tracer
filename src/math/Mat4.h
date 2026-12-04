#pragma once

#include "Vec3.h"
#include <cmath>
#include <cstring>
#include <stdexcept>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// Row-major 4x4 matrix implemented from scratch (no third-party math library)
struct Mat4 {
    float m[4][4];

    Mat4() {
        for (int r = 0; r < 4; ++r)
            for (int c = 0; c < 4; ++c)
                m[r][c] = (r == c) ? 1.0f : 0.0f;
    }

    static Mat4 identity() {
        return Mat4();
    }

    static Mat4 translate(float tx, float ty, float tz) {
        Mat4 res = identity();
        res.m[0][3] = tx;
        res.m[1][3] = ty;
        res.m[2][3] = tz;
        return res;
    }

    static Mat4 scale(float sx, float sy, float sz) {
        Mat4 res = identity();
        res.m[0][0] = sx;
        res.m[1][1] = sy;
        res.m[2][2] = sz;
        return res;
    }

    // Rotation around arbitrary axis (rx, ry, rz) by angleDeg degrees (Rodrigues' rotation formula)
    static Mat4 rotate(float angleDeg, float rx, float ry, float rz) {
        Vec3 axis = Vec3(rx, ry, rz).normalized();
        float x = axis.x, y = axis.y, z = axis.z;
        float rad = angleDeg * static_cast<float>(M_PI) / 180.0f;
        float c = std::cos(rad);
        float s = std::sin(rad);
        float oneMinusC = 1.0f - c;

        Mat4 res = identity();
        res.m[0][0] = c + x * x * oneMinusC;
        res.m[0][1] = x * y * oneMinusC - z * s;
        res.m[0][2] = x * z * oneMinusC + y * s;

        res.m[1][0] = y * x * oneMinusC + z * s;
        res.m[1][1] = c + y * y * oneMinusC;
        res.m[1][2] = y * z * oneMinusC - x * s;

        res.m[2][0] = z * x * oneMinusC - y * s;
        res.m[2][1] = z * y * oneMinusC + x * s;
        res.m[2][2] = c + z * z * oneMinusC;

        return res;
    }

    Mat4 operator*(const Mat4& o) const {
        Mat4 res;
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 4; ++c) {
                res.m[r][c] =
                    m[r][0] * o.m[0][c] +
                    m[r][1] * o.m[1][c] +
                    m[r][2] * o.m[2][c] +
                    m[r][3] * o.m[3][c];
            }
        }
        return res;
    }

    Mat4 transpose() const {
        Mat4 res;
        for (int r = 0; r < 4; ++r)
            for (int c = 0; c < 4; ++c)
                res.m[r][c] = m[c][r];
        return res;
    }

    // Transform 3D point: [x, y, z, 1]^T
    Vec3 transformPoint(const Vec3& p) const {
        return Vec3(
            m[0][0] * p.x + m[0][1] * p.y + m[0][2] * p.z + m[0][3],
            m[1][0] * p.x + m[1][1] * p.y + m[1][2] * p.z + m[1][3],
            m[2][0] * p.x + m[2][1] * p.y + m[2][2] * p.z + m[2][3]
        );
    }

    // Transform 3D direction vector: [x, y, z, 0]^T
    // Note: Intentionally does NOT normalize the result so ray parameter t stays invariant!
    Vec3 transformVector(const Vec3& v) const {
        return Vec3(
            m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
            m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
            m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z
        );
    }

    // Full 4x4 Gauss-Jordan inversion with partial pivoting (using double precision internally)
    Mat4 inverse() const {
        double aug[4][8];
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 4; ++c) {
                aug[r][c] = static_cast<double>(m[r][c]);
                aug[r][c + 4] = (r == c) ? 1.0 : 0.0;
            }
        }

        for (int col = 0; col < 4; ++col) {
            int pivot = col;
            double maxVal = std::fabs(aug[col][col]);
            for (int row = col + 1; row < 4; ++row) {
                double val = std::fabs(aug[row][col]);
                if (val > maxVal) {
                    maxVal = val;
                    pivot = row;
                }
            }

            if (maxVal < 1e-12) {
                std::cerr << "[Warning] Singular transformation matrix detected (determinant ~ 0); returning identity.\n";
                return Mat4::identity();
            }

            if (pivot != col) {
                for (int c = 0; c < 8; ++c) {
                    std::swap(aug[col][c], aug[pivot][c]);
                }
            }

            double diag = aug[col][col];
            for (int c = 0; c < 8; ++c) {
                aug[col][c] /= diag;
            }

            for (int row = 0; row < 4; ++row) {
                if (row != col) {
                    double factor = aug[row][col];
                    for (int c = 0; c < 8; ++c) {
                        aug[row][c] -= factor * aug[col][c];
                    }
                }
            }
        }

        Mat4 inv;
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 4; ++c) {
                inv.m[r][c] = static_cast<float>(aug[r][c + 4]);
            }
        }
        return inv;
    }
};

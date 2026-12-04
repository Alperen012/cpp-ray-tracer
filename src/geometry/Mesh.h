#pragma once

#include "../math/Mat4.h"
#include "BVH.h"
#include <vector>

struct BaseMesh {
    int id = 0;
    int defaultMaterialId = 1;
    BVH bvh;
};

struct RenderObject {
    const BaseMesh* baseMesh = nullptr;
    int materialId = 1;
    Mat4 modelMatrix;
    Mat4 invModelMatrix;
    Mat4 normalMatrix; // (M^-1)^T
    AABB worldBounds;
    bool isIdentity = true;

    RenderObject() = default;

    RenderObject(const BaseMesh* mesh, int matId, const Mat4& M, bool identityTransform)
        : baseMesh(mesh),
          materialId(matId),
          modelMatrix(M),
          isIdentity(identityTransform) {
        if (isIdentity) {
            invModelMatrix = Mat4::identity();
            normalMatrix = Mat4::identity();
            if (baseMesh) {
                worldBounds = baseMesh->bvh.rootBounds();
            }
        } else {
            invModelMatrix = modelMatrix.inverse();
            normalMatrix = invModelMatrix.transpose();
            if (baseMesh && !baseMesh->bvh.nodes.empty()) {
                AABB localBox = baseMesh->bvh.rootBounds();
                // Compute world-space AABB from the 8 corners of the local AABB
                for (int mask = 0; mask < 8; ++mask) {
                    Vec3 corner(
                        (mask & 1) ? localBox.max.x : localBox.min.x,
                        (mask & 2) ? localBox.max.y : localBox.min.y,
                        (mask & 4) ? localBox.max.z : localBox.min.z
                    );
                    worldBounds.expand(modelMatrix.transformPoint(corner));
                }
            }
        }
    }

    // Ray Transformation Mathematics (Section 2.2 of assignment specification):
    // 1. o_local = M^-1 * [o_world, 1]^T, d_local = M^-1 * [d_world, 0]^T (do NOT normalize d_local!)
    // 2. Intersect base mesh (or its local BVH) using r_local.
    // 3. p_world = o_world + t * d_world
    //    n_world = normalize((M^-1)^T * n_local)
    bool intersect(const Ray& worldRay, float tMin, float tMax, HitRecord& rec, bool useBVH = true) const {
        if (!baseMesh || baseMesh->bvh.triangles.empty()) return false;

        // Fast world-space AABB rejection when BVH is enabled
        if (useBVH && !baseMesh->bvh.nodes.empty()) {
            Vec3 invWorldDir = AABB::safeInvDirection(worldRay.direction);
            float tBoxNear = 0.0f;
            if (!worldBounds.intersect(worldRay, invWorldDir, tMin, tMax, tBoxNear)) {
                return false;
            }
        }

        Ray localRay = isIdentity
            ? worldRay
            : Ray(invModelMatrix.transformPoint(worldRay.origin),
                  invModelMatrix.transformVector(worldRay.direction));

        float tHit = 0.0f;
        Vec3 localNormal;
        Vec2 uvHit;

        if (!baseMesh->bvh.intersect(localRay, tMin, tMax, tHit, localNormal, uvHit, useBVH)) {
            return false;
        }

        rec.t = tHit;
        rec.point = worldRay.at(tHit);
        rec.normal = isIdentity
            ? localNormal
            : normalMatrix.transformVector(localNormal).normalized();
        rec.uv = uvHit;
        rec.materialId = materialId;
        rec.hit = true;
        return true;
    }
};

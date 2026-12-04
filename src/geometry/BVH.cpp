#include "BVH.h"
#include <algorithm>

void BVH::build(const std::vector<Triangle>& inputTriangles) {
    triangles = inputTriangles;
    nodes.clear();
    if (triangles.empty()) {
        return;
    }
    nodes.reserve(triangles.size() * 2);
    buildRecursive(0, static_cast<int>(triangles.size()), 0);
}

int BVH::buildRecursive(int start, int end, int depth) {
    int nodeIdx = static_cast<int>(nodes.size());
    nodes.push_back(BVHNode{});

    AABB bbox;
    AABB centroidBox;
    for (int i = start; i < end; ++i) {
        bbox.expand(triangles[i].boundingBox());
        centroidBox.expand(triangles[i].centroid());
    }
    nodes[nodeIdx].bbox = bbox;

    int count = end - start;
    if (count <= MAX_LEAF_TRIANGLES || depth >= MAX_TREE_DEPTH) {
        nodes[nodeIdx].start = start;
        nodes[nodeIdx].count = count;
        return nodeIdx;
    }

    // Partition along the longest axis of centroid bounding box
    int axis = centroidBox.longestAxis();
    float splitPos = centroidBox.centroid()[axis];

    auto midIter = std::partition(
        triangles.begin() + start,
        triangles.begin() + end,
        [axis, splitPos](const Triangle& tri) {
            return tri.centroid()[axis] < splitPos;
        }
    );

    int mid = static_cast<int>(std::distance(triangles.begin(), midIter));

    // Fallback to median split if midpoint split fails or is overly unbalanced
    if (mid == start || mid == end) {
        mid = start + count / 2;
        std::nth_element(
            triangles.begin() + start,
            triangles.begin() + mid,
            triangles.begin() + end,
            [axis](const Triangle& a, const Triangle& b) {
                return a.centroid()[axis] < b.centroid()[axis];
            }
        );
    }

    int leftChild = buildRecursive(start, mid, depth + 1);
    int rightChild = buildRecursive(mid, end, depth + 1);

    nodes[nodeIdx].left = leftChild;
    nodes[nodeIdx].right = rightChild;
    nodes[nodeIdx].count = 0; // Internal node

    return nodeIdx;
}

bool BVH::intersect(const Ray& ray, float tMin, float tMax,
                    float& tOut, Vec3& localNormalOut, Vec2& uvOut,
                    bool useBVH) const {
    if (triangles.empty()) {
        return false;
    }

    // Brute-force fallback when BVH is disabled (for benchmarking / live demo comparison)
    if (!useBVH || nodes.empty()) {
        bool hitAnything = false;
        float closestSoFar = tMax;

        for (const auto& tri : triangles) {
            float tTemp;
            Vec3 normalTemp;
            Vec2 uvTemp;
            if (tri.intersect(ray, tMin, closestSoFar, tTemp, normalTemp, uvTemp)) {
                hitAnything = true;
                closestSoFar = tTemp;
                tOut = tTemp;
                localNormalOut = normalTemp;
                uvOut = uvTemp;
            }
        }
        return hitAnything;
    }

    Vec3 invDir = AABB::safeInvDirection(ray.direction);

    float rootNear = 0.0f;
    if (!nodes[0].bbox.intersect(ray, invDir, tMin, tMax, rootNear)) {
        return false;
    }

    bool hitAnything = false;
    float closestSoFar = tMax;

    // Fast iterative stack traversal visiting nearer child first (bounds-checked)
    int stack[TRAVERSAL_STACK_SIZE];
    int stackPtr = 0;
    stack[stackPtr++] = 0;

    while (stackPtr > 0) {
        int nodeIdx = stack[--stackPtr];
        const BVHNode& node = nodes[nodeIdx];

        if (node.isLeaf()) {
            for (int i = 0; i < node.count; ++i) {
                float tTemp;
                Vec3 normalTemp;
                Vec2 uvTemp;
                if (triangles[node.start + i].intersect(ray, tMin, closestSoFar, tTemp, normalTemp, uvTemp)) {
                    hitAnything = true;
                    closestSoFar = tTemp;
                    tOut = tTemp;
                    localNormalOut = normalTemp;
                    uvOut = uvTemp;
                }
            }
        } else {
            int leftIdx = node.left;
            int rightIdx = node.right;

            float tNearLeft = 0.0f;
            float tNearRight = 0.0f;
            bool hitLeft = nodes[leftIdx].bbox.intersect(ray, invDir, tMin, closestSoFar, tNearLeft);
            bool hitRight = nodes[rightIdx].bbox.intersect(ray, invDir, tMin, closestSoFar, tNearRight);

            if (hitLeft && hitRight) {
                if (stackPtr + 2 <= TRAVERSAL_STACK_SIZE) {
                    // Push farther child first so nearer child is popped and tested first
                    if (tNearLeft < tNearRight) {
                        stack[stackPtr++] = rightIdx;
                        stack[stackPtr++] = leftIdx;
                    } else {
                        stack[stackPtr++] = leftIdx;
                        stack[stackPtr++] = rightIdx;
                    }
                }
            } else if (hitLeft) {
                if (stackPtr + 1 <= TRAVERSAL_STACK_SIZE) {
                    stack[stackPtr++] = leftIdx;
                }
            } else if (hitRight) {
                if (stackPtr + 1 <= TRAVERSAL_STACK_SIZE) {
                    stack[stackPtr++] = rightIdx;
                }
            }
        }
    }

    return hitAnything;
}

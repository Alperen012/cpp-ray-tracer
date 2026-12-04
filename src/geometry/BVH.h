#pragma once

#include "AABB.h"
#include "Triangle.h"
#include <vector>

struct BVHNode {
    AABB bbox;
    int left = -1;
    int right = -1;
    int start = 0;
    int count = 0; // > 0 indicates leaf node

    bool isLeaf() const { return count > 0; }
};

class BVH {
public:
    static constexpr int MAX_LEAF_TRIANGLES = 4;
    static constexpr int MAX_TREE_DEPTH = 48;
    static constexpr int TRAVERSAL_STACK_SIZE = 128;

    std::vector<Triangle> triangles;
    std::vector<BVHNode> nodes;

    BVH() = default;

    void build(const std::vector<Triangle>& inputTriangles);

    bool intersect(const Ray& ray, float tMin, float tMax,
                   float& tOut, Vec3& localNormalOut, Vec2& uvOut,
                   bool useBVH = true) const;

    AABB rootBounds() const {
        if (nodes.empty()) return AABB();
        return nodes[0].bbox;
    }

private:
    int buildRecursive(int start, int end, int depth);
};

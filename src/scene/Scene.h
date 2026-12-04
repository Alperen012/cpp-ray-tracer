#pragma once

#include "../math/Vec3.h"
#include "../math/Mat4.h"
#include "../geometry/Mesh.h"
#include "Camera.h"
#include "Light.h"
#include "Material.h"
#include "Texture.h"

#include <string>
#include <vector>
#include <unordered_map>

class Scene {
public:
    int maxRayTraceDepth = 0;
    Vec3 background = Vec3(0.0f, 0.0f, 0.0f);
    Camera camera;

    Vec3 ambientLight = Vec3(0.0f, 0.0f, 0.0f);
    std::vector<PointLight> pointLights;
    std::vector<TriangularLight> triangularLights;

    std::unordered_map<int, Material> materials;
    std::unordered_map<int, Mat4> translations;
    std::unordered_map<int, Mat4> scalings;
    std::unordered_map<int, Mat4> rotations;

    std::vector<Vec3> vertices;  // 0-indexed internally (XML 1-indexed)
    std::vector<Vec2> texCoords; // 0-indexed internally (XML 1-indexed)
    std::vector<Vec3> normals;   // 0-indexed internally (XML 1-indexed)

    Texture texture;
    std::string texturePath;

    std::unordered_map<int, BaseMesh> baseMeshes;
    std::vector<RenderObject> renderObjects;

    size_t totalUniqueTriangles = 0;
    size_t totalInstancedTriangles = 0;

    bool loadFromXML(const std::string& xmlFilepath, bool renderBaseMeshes = true);

    // Closest-hit intersection across all scene objects
    bool intersect(const Ray& ray, float tMin, float tMax, HitRecord& closestRec, bool useBVH = true) const;

    // Shadow ray any-hit test in [tMin, tMax)
    bool intersectShadow(const Ray& shadowRay, float tMin, float tMax, bool useBVH = true) const;

    const Material& getMaterial(int id) const;

private:
    Mat4 parseTransformationsString(const std::string& transStr, bool& isIdentityOut) const;
};

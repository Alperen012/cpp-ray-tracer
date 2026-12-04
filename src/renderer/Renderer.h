#pragma once

#include "../scene/Scene.h"
#include <string>
#include <vector>

struct RenderSettings {
    int numThreads = 0; // 0 = auto (std::thread::hardware_concurrency())
    bool useBVH = true;
};

class Renderer {
public:
    static constexpr float SHADOW_EPSILON = 1e-4f;
    static constexpr float RAY_TMIN = 1e-4f;

    Renderer(const Scene& scene, const RenderSettings& settings);

    void render(std::vector<unsigned char>& outPixels) const;
    bool savePNG(const std::string& filename, const std::vector<unsigned char>& pixels) const;

private:
    const Scene& m_scene;
    RenderSettings m_settings;

    Vec3 traceRay(const Ray& ray, int depth) const;
    Vec3 computeShading(const Ray& ray, const HitRecord& rec) const;
};

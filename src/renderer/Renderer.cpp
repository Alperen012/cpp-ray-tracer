#include "Renderer.h"

#if defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#endif
#define STB_IMAGE_WRITE_IMPLEMENTATION
#include "../../third_party/stb_image_write.h"
#if defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic pop
#endif

#include <thread>
#include <atomic>
#include <cmath>
#include <algorithm>
#include <limits>
#include <iostream>

Renderer::Renderer(const Scene& scene, const RenderSettings& settings)
    : m_scene(scene), m_settings(settings) {}

Vec3 Renderer::computeShading(const Ray& ray, const HitRecord& rec) const {
    const Material& mat = m_scene.getMaterial(rec.materialId);
    Vec3 V = (-ray.direction).normalized();
    Vec3 N = rec.normal;
    // Flip back-facing normal so two-sided triangles shade and offset shadow rays on the incident side
    if (dot(N, V) < 0.0f) {
        N = -N;
    }

    // 1. Ambient component: I_a * k_a
    Vec3 shadedColor = mat.ambient * m_scene.ambientLight;

    // Offset origin along surface normal to prevent shadow acne (o' = p + eps * n)
    Vec3 shadowOrigin = rec.point + SHADOW_EPSILON * N;

    // 2. Point Lights: E = I / d^2
    for (const auto& pl : m_scene.pointLights) {
        Vec3 toLight = pl.position - rec.point;
        float distSq = toLight.lengthSquared();
        float dist = std::sqrt(distSq);
        if (dist < 1e-6f) continue;

        Vec3 L = toLight / dist;
        Ray shadowRay(shadowOrigin, L);

        // Check if occluded before reaching the point light
        if (m_scene.intersectShadow(shadowRay, 0.0f, dist - SHADOW_EPSILON, m_settings.useBVH)) {
            continue;
        }

        Vec3 E = pl.irradianceAt(distSq);

        // Diffuse (Lambertian)
        float nDotL = std::max(0.0f, dot(N, L));
        Vec3 diffuse = mat.diffuse * E * nDotL;

        // Specular (Blinn-Phong)
        Vec3 H = (L + V).normalized();
        float nDotH = std::max(0.0f, dot(N, H));
        float specFactor = (nDotL > 0.0f) ? std::pow(nDotH, mat.phongExponent) : 0.0f;
        Vec3 specular = mat.specular * E * specFactor;

        shadedColor += diffuse + specular;
    }

    // 3. Triangular Directional Lights:
    // Emission direction is d_light = normalize((v1 - v2) x (v1 - v3))
    // Light arrives at all surface points along d_light, so shadow rays point in direction
    // -d_light with no distance attenuation; any occluder along that ray casts a shadow.
    for (const auto& tl : m_scene.triangularLights) {
        Vec3 L = (-tl.direction).normalized();
        Ray shadowRay(shadowOrigin, L);

        if (m_scene.intersectShadow(shadowRay, 0.0f, std::numeric_limits<float>::infinity(),
                                    m_settings.useBVH)) {
            continue;
        }

        Vec3 E = tl.intensity; // No distance attenuation

        float nDotL = std::max(0.0f, dot(N, L));
        Vec3 diffuse = mat.diffuse * E * nDotL;

        Vec3 H = (L + V).normalized();
        float nDotH = std::max(0.0f, dot(N, H));
        float specFactor = (nDotL > 0.0f) ? std::pow(nDotH, mat.phongExponent) : 0.0f;
        Vec3 specular = mat.specular * E * specFactor;

        shadedColor += diffuse + specular;
    }

    // 4. Texture Mapping with configurable blend factor t in [0, 1]:
    // C_final = (1 - t) * C_shaded + t * C_texture
    float t = std::clamp(mat.textureFactor, 0.0f, 1.0f);
    if (t > 0.0f && m_scene.texture.isValid()) {
        Vec3 texColor = m_scene.texture.sample(rec.uv);
        shadedColor = (1.0f - t) * shadedColor + t * texColor;
    }

    return shadedColor;
}

Vec3 Renderer::traceRay(const Ray& ray, int depth) const {
    HitRecord rec;
    if (!m_scene.intersect(ray, RAY_TMIN, std::numeric_limits<float>::infinity(), rec, m_settings.useBVH)) {
        return m_scene.background;
    }

    Vec3 finalColor = computeShading(ray, rec);

    // 5. Recursive Mirror Reflection:
    // If mirrorreflectance is non-zero and current ray depth < maxraytracedepth:
    // r = d - 2(d . n)n
    const Material& mat = m_scene.getMaterial(rec.materialId);
    if (depth < m_scene.maxRayTraceDepth && mat.mirrorReflectance.isNonZero()) {
        Vec3 inDir = ray.direction.normalized();
        Vec3 N = rec.normal;
        if (dot(N, -inDir) < 0.0f) {
            N = -N;
        }
        Vec3 reflDir = reflect(inDir, N).normalized();
        Vec3 reflOrigin = rec.point + SHADOW_EPSILON * N;
        Ray reflectedRay(reflOrigin, reflDir);

        Vec3 reflectedColor = traceRay(reflectedRay, depth + 1);
        finalColor += mat.mirrorReflectance * reflectedColor;
    }

    return finalColor;
}

void Renderer::render(std::vector<unsigned char>& outPixels) const {
    const int width = m_scene.camera.imageWidth;
    const int height = m_scene.camera.imageHeight;
    outPixels.resize(static_cast<size_t>(width) * height * 3);

    int threadCount = m_settings.numThreads;
    if (threadCount <= 0) {
        threadCount = static_cast<int>(std::thread::hardware_concurrency());
        if (threadCount <= 0) threadCount = 4;
    }

    std::atomic<int> nextScanline{0};

    auto worker = [&]() {
        while (true) {
            int y = nextScanline.fetch_add(1, std::memory_order_relaxed);
            if (y >= height) break;

            for (int x = 0; x < width; ++x) {
                Ray primaryRay = m_scene.camera.generateRay(x, y);
                Vec3 color = traceRay(primaryRay, 0).clamped(0.0f, 255.0f);

                size_t pixelIdx = (static_cast<size_t>(y) * width + x) * 3;
                outPixels[pixelIdx + 0] = static_cast<unsigned char>(color.x + 0.5f);
                outPixels[pixelIdx + 1] = static_cast<unsigned char>(color.y + 0.5f);
                outPixels[pixelIdx + 2] = static_cast<unsigned char>(color.z + 0.5f);
            }
        }
    };

    std::vector<std::thread> threads;
    threads.reserve(threadCount);
    for (int t = 0; t < threadCount; ++t) {
        threads.emplace_back(worker);
    }
    for (auto& th : threads) {
        th.join();
    }
}

bool Renderer::savePNG(const std::string& filename, const std::vector<unsigned char>& pixels) const {
    const int width = m_scene.camera.imageWidth;
    const int height = m_scene.camera.imageHeight;
    int ok = stbi_write_png(filename.c_str(), width, height, 3, pixels.data(), width * 3);
    return ok != 0;
}

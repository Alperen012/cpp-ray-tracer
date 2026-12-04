#include "scene/Scene.h"
#include "renderer/Renderer.h"

#include <iostream>
#include <chrono>
#include <string>
#include <thread>
#include <cstdlib>

static void printUsage(const char* progName) {
    std::cout << "Usage: " << progName << " <scene.xml> [output.png] [options]\n"
              << "Options:\n"
              << "  --threads <N>      Number of CPU worker threads (default: hardware concurrency)\n"
              << "  --no-bvh           Disable BVH acceleration (use brute-force linear triangle search)\n"
              << "  --instances-only   Only render <instance> objects (treat <mesh> purely as local template)\n";
}

int main(int argc, char* argv[]) {
    if (argc < 2) {
        printUsage(argv[0]);
        return 1;
    }

    std::string scenePath;
    std::string outputPath = "output.png";
    RenderSettings settings;
    settings.numThreads = static_cast<int>(std::thread::hardware_concurrency());
    if (settings.numThreads <= 0) settings.numThreads = 4;
    settings.useBVH = true;
    bool renderBaseMeshes = true;

    int positionalArg = 0;
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--no-bvh") {
            settings.useBVH = false;
        } else if (arg == "--instances-only") {
            renderBaseMeshes = false;
        } else if (arg == "--threads" && i + 1 < argc) {
            int n = std::atoi(argv[++i]);
            settings.numThreads = std::max(1, n);
        } else if (arg == "--help" || arg == "-h") {
            printUsage(argv[0]);
            return 0;
        } else {
            if (positionalArg == 0) {
                scenePath = arg;
            } else if (positionalArg == 1) {
                outputPath = arg;
            }
            positionalArg++;
        }
    }

    if (scenePath.empty()) {
        printUsage(argv[0]);
        return 1;
    }

    auto tLoadStart = std::chrono::high_resolution_clock::now();
    Scene scene;
    if (!scene.loadFromXML(scenePath, renderBaseMeshes)) {
        return 1;
    }
    auto tLoadEnd = std::chrono::high_resolution_clock::now();
    double loadMs = std::chrono::duration<double, std::milli>(tLoadEnd - tLoadStart).count();

    std::cout << "========================================================\n";
    std::cout << "CSE 461 Recursive Ray Tracer\n";
    std::cout << "--------------------------------------------------------\n";
    std::cout << "Scene File              : " << scenePath << "\n";
    std::cout << "Output Image            : " << outputPath << " ("
              << scene.camera.imageWidth << "x" << scene.camera.imageHeight << ")\n";
    std::cout << "Max Ray Trace Depth     : " << scene.maxRayTraceDepth << "\n";
    std::cout << "Base Meshes             : " << scene.baseMeshes.size() << "\n";
    std::cout << "Renderable Objects      : " << scene.renderObjects.size() << "\n";
    std::cout << "Unique Triangles        : " << scene.totalUniqueTriangles << "\n";
    std::cout << "Total Instanced Tris    : " << scene.totalInstancedTriangles << "\n";
    std::cout << "BVH Acceleration        : " << (settings.useBVH ? "ENABLED" : "DISABLED (Brute-Force)") << "\n";
    std::cout << "Worker Threads          : " << settings.numThreads << "\n";
    std::cout << "Scene & BVH Build Time  : " << loadMs << " ms\n";
    std::cout << "--------------------------------------------------------\n";

    Renderer renderer(scene, settings);
    std::vector<unsigned char> pixels;

    auto tRenderStart = std::chrono::high_resolution_clock::now();
    renderer.render(pixels);
    auto tRenderEnd = std::chrono::high_resolution_clock::now();
    double renderMs = std::chrono::duration<double, std::milli>(tRenderEnd - tRenderStart).count();

    std::cout << "Render Time             : " << renderMs << " ms (" << (renderMs / 1000.0) << " s)\n";

    if (renderer.savePNG(outputPath, pixels)) {
        std::cout << "Saved output image to   : " << outputPath << "\n";
    } else {
        std::cerr << "[Error] Failed to save output image to " << outputPath << "\n";
        return 1;
    }
    std::cout << "========================================================\n";

    return 0;
}

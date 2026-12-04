# Recursive Ray Tracer (C++17)

**English** | [Türkçe](README.tr.md)

[![build](https://github.com/Alperen012/cpp-ray-tracer/actions/workflows/build.yml/badge.svg)](https://github.com/Alperen012/cpp-ray-tracer/actions/workflows/build.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

An efficient, multithreaded, recursive C++17 Ray Tracer supporting pure triangle meshes, mesh instancing with arbitrary transformations, a flattened Bounding Volume Hierarchy (BVH), Blinn-Phong shading with point and triangular directional lights, recursive mirror reflections, and bilinear UV texture mapping.

![Chess endgame, 214k triangles](scenes/chess.png)

---

## 1. How to Build and Run

### Option A: Using `Makefile` / `g++` (Linux, macOS, MSYS2/MinGW)
```bash
make 
# Or directly with g++:
g++ -std=c++17 -O3 -Wall -Wextra -pthread -Isrc -Ithird_party \
    src/main.cpp src/geometry/BVH.cpp src/scene/Texture.cpp \
    src/scene/Scene.cpp src/renderer/Renderer.cpp third_party/tinyxml2.cpp \
    -o raytracer
```

### Option B: Using `CMake`
```bash
mkdir build && cd build
cmake -DCMAKE_BUILD_TYPE=Release ..
cmake --build .
```

### Running the Ray Tracer
```bash
./raytracer scenes/example_scene.xml scenes/example_output.png
./raytracer scenes/benchmark_scene.xml scenes/benchmark_output.png

# Optional flags for benchmarking and live demonstration:
./raytracer scenes/benchmark_scene.xml output.png --threads 1
./raytracer scenes/benchmark_scene.xml output.png --threads 16 --no-bvh
./raytracer scenes/example_scene.xml output.png --instances-only
```

---

## 2. Architecture & Mathematical Implementation

All vector, matrix, ray-triangle intersection, and BVH acceleration routines are implemented from scratch without any external math or graphics libraries:

- **`src/math/Vec3.h` & `src/math/Mat4.h`:**
  - 2D/3D vector arithmetic, dot/cross products, component-wise reflectance products, and mirror reflection $`\mathbf{r} = \mathbf{d} - 2(\mathbf{d}\cdot\mathbf{n})\mathbf{n}`$.
  - Row-major $`4\times 4`$ matrix with translation $`\mathbf{T}`$, scaling $`\mathbf{S}`$, Rodrigues' rotation $`\mathbf{R}(\theta, r_x, r_y, r_z)`$, transpose, and double-precision Gauss-Jordan matrix inversion with partial pivoting ($`\mathbf{M}^{-1}`$).
- **`src/geometry/Triangle.h`:**
  - **Möller-Trumbore** ray-triangle intersection algorithm with barycentric interpolation $`(1-u-v, u, v)`$ of vertex normals and $`(u,v)`$ texture coordinates.
  - The intersection solve runs in `double`. In `float`, the rounding error of $`u, v`$ grows with $`|\mathbf{o} - \mathbf{v}_0| / |\text{edge}|`$ (~$`10^3`$ for small triangles seen from a few units away), so a ray through an edge shared by two triangles could miss both and show up as a single dark pixel on a closed, finely tessellated mesh. A barycentric tolerance was rejected: it makes triangles overlap, so at sharp edges the result depends on which triangle is tested first and BVH and brute-force images differ.
- **`src/geometry/Mesh.h` (Instancing & Ray Transformation):**
  - Transformations in `<transformations>` are multiplied left-to-right ($`\mathbf{M} = \mathbf{T}_1 \cdot \mathbf{R}_1 \cdot \mathbf{S}_1`$) so they act right-to-left on points.
  - Instead of duplicating vertex buffers, world rays are transformed into the base mesh's local coordinate system:
    ```math
    \mathbf{o}_{local} = \mathbf{M}^{-1} \begin{bmatrix} \mathbf{o}_{world} \\ 1 \end{bmatrix}, \quad \mathbf{d}_{local} = \mathbf{M}^{-1} \begin{bmatrix} \mathbf{d}_{world} \\ 0 \end{bmatrix}
    ```
    where $`\mathbf{d}_{local}`$ is intentionally **not normalized** so the intersection parameter $`t`$ remains invariant between local and world space.
  - World-space hit point and normal are computed via:
    ```math
    \mathbf{p}_{world} = \mathbf{o}_{world} + t\mathbf{d}_{world}, \quad \mathbf{n}_{world} = \text{normalize}\big((\mathbf{M}^{-1})^T \mathbf{n}_{local}\big)
    ```
- **Two-Sided Normal Orientation (`src/renderer/Renderer.cpp`):**
  - If a ray strikes the back face of a triangle ($`\mathbf{n} \cdot \mathbf{v} < 0`$), the surface normal is flipped ($`\mathbf{n} \leftarrow -\mathbf{n}`$) so shading and shadow/reflection ray origin offsets ($`\mathbf{o}' = \mathbf{p} + \epsilon \mathbf{n}`$) always point toward the incident hemisphere.
- **Triangular Directional Lights (`src/renderer/Renderer.cpp`):**
  - Emission direction $`\mathbf{d}_{light} = \text{normalize}\big((\mathbf{v}_1-\mathbf{v}_2)\times(\mathbf{v}_1-\mathbf{v}_3)\big)`$, so the vertex order decides which way the light shines. Shading uses $`\mathbf{L} = -\mathbf{d}_{light}`$ with no distance attenuation.
  - As the specification states, the light arrives at **all** surface points along $`\mathbf{d}_{light}`$: the triangle's vertices only define the direction, not a lit region. A point is in shadow if the shadow ray $`\mathbf{p} + t\mathbf{L}`$ ($`t \in (0, \infty)`$) hits any geometry.
- **Scene format extension (`src/scene/Scene.cpp`):** a `<mesh>` may optionally carry its own `<transformations>` (same syntax as `<instance>`). Specification scenes never use it, so they are unaffected.

---

## 3. Bounding Volume Hierarchy (BVH) Structure & Traversal Algorithm

### Construction (`src/geometry/BVH.cpp`)
1. **Local-Space Construction per Base Mesh:** Each `<mesh>` builds its own BVH once in local space. All `<instance>` objects referencing that `<basemeshid>` reuse the exact same BVH without duplicating geometry. Each `RenderObject` also precomputes a world-space AABB (`worldBounds`) from the 8 transformed corners of the local root AABB for fast world-space rejection.
2. **Contiguous Array Representation:** Nodes (`BVHNode`) are stored in a flat `std::vector<BVHNode>` for cache locality.
3. **Top-Down Recursive Partitioning:**
   - For a range of triangles `[start, end)`, the enclosing Axis-Aligned Bounding Box (`bbox`) and centroid bounding box (`centroidBox`) are computed.
   - If the triangle count is $`\le 4`$ (or tree depth reaches `MAX_TREE_DEPTH = 48`), a leaf node is created.
   - Otherwise, the longest axis ($`x, y`$, or $`z`$) of `centroidBox` is chosen. Triangles are partitioned around the spatial midpoint (`std::partition`); if all centroids fall on one side, it falls back to a median split (`std::nth_element`).

### Traversal (`BVH::intersect`)
1. **NaN-Safe Kay-Kajiya Slab Method (`AABB::intersect`):** Precomputes $`\mathbf{d}_{inv}`$ using `AABB::safeInvDirection` (clamping near-zero direction components to $`\pm 10^{-20}`$ to prevent IEEE-754 `0 * inf = NaN` on grazing axis-aligned rays) and computes $`[t_{enter}, t_{exit}]`$ across the three slabs.
2. **Iterative Stack Traversal with Front-to-Back Ordering:**
   - Uses a bounds-checked fixed-size stack (`int stack[128]`) to avoid recursion overhead.
   - When an internal node's both children are intersected by the ray, their entry distances `tNearLeft` and `tNearRight` are compared. The **farther** child is pushed onto the stack first so that the **nearer** child is popped and tested first.
   - Whenever a closer triangle hit is found, `closestSoFar` shrinks immediately, pruning distant subtrees early.

---

## 4. Running Time Measurements & Performance Comparisons

### Controlled Benchmark Across Varying Triangle Counts
To isolate the impact of **BVH Acceleration** and **Multithreading**, all three benchmark scenes use the **exact same camera, lights, materials, resolution (`800×600`), and maximum reflection depth (`depth = 4`)**, varying only the tessellation density of the base mesh, a twisted five-lobed "star gem" ($`\rho = R\,(1 + 0.25\sin\phi\cos 5(\theta + 1.2\cos\phi))`$ on a sphere, generated by `python tools/gen_bench_scenes.py`). All BVH timings below are the **median of 3 consecutive runs** on the same release binary (16-core machine); scene load is the median over all 6 BVH runs; brute-force cells are single runs (each takes seconds to minutes). The brute-force (`--no-bvh`) images are byte-identical to the BVH images:

- **`scenes/bench_1k.xml`**: 402 unique triangles / **1,202 instanced triangles**
- **`scenes/bench_10k.xml`**: 3,602 unique triangles / **10,802 instanced triangles**
- **`scenes/benchmark_scene.xml`**: 12,802 unique triangles / **38,402 instanced triangles**

| Scene | Unique / Instanced Tris | Scene Load + BVH Build (Median) | Brute-Force (1 Thread) | Brute-Force (16 Threads) | BVH (1 Thread, Median) | BVH (16 Threads, Median) | Pure BVH Speedup (16T vs 16T) | Pure Thread Speedup (BVH 1T vs 16T) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `bench_1k.xml` | 402 / **1,202** | 7.0 ms | 15,725.0 ms (15.73 s) | 2,227.3 ms (2.23 s) | 436.0 ms (0.436 s) | **39.2 ms (0.039 s)** | **56.8×** | **11.11×** |
| `bench_10k.xml` | 3,602 / **10,802** | 42.4 ms | 163,641.0 ms (163.64 s) | 24,803.6 ms (24.80 s) | 469.1 ms (0.469 s) | **56.3 ms (0.056 s)** | **440.8×** | **8.34×** |
| `benchmark_scene.xml` | 12,802 / **38,402** | 146.5 ms | 508,766.0 ms (8.48 min) | 89,582.3 ms (89.58 s) | 464.4 ms (0.464 s) | **55.6 ms (0.056 s)** | **1,610.1×** | **8.35×** |

All cells are directly measured.

**Key Observations:**
1. **BVH Scaling vs. Linear $`O(N)`$ Scaling of Brute-Force:** Increasing the instanced triangle count by **$`32\times`$** (from 1,202 to 38,402 triangles) increases 16-thread Brute-Force time by **$`40.2\times`$** (`2.23 s` $`\rightarrow`$ `89.58 s`), i.e. roughly linearly, whereas 16-thread BVH render time increases by only **$`1.42\times`$** (`39.2 ms` $`\rightarrow`$ `55.6 ms`), consistent with logarithmic BVH traversal cost (per-pixel shading and shadow rays dominate the remaining time).
2. **Pure BVH Speedup (at fixed thread count):** On `bench_10k.xml`, BVH accelerates single-threaded rendering by **$`348.8\times`$** (`163,641 ms` $`\rightarrow`$ `469.1 ms`) and 16-threaded rendering by **$`440.8\times`$** (`24,803.6 ms` $`\rightarrow`$ `56.3 ms`). On `benchmark_scene.xml` (38,402 triangles), BVH achieves **$`1,095.4\times`$** single-threaded (`508,766 ms` $`\rightarrow`$ `464.4 ms`) and **$`1,610.1\times`$** 16-threaded (`89,582 ms` $`\rightarrow`$ `55.6 ms`).
3. **Pure Multithreading Speedup (at fixed BVH setting):** Scaling from 1 thread to 16 threads with BVH enabled yields a **$`8.34\times`$ to $`11.11\times`$** speedup via dynamic atomic scanline scheduling (`std::atomic<int>`). Brute-force scales less well (**$`5.68\times`$ to $`7.06\times`$**).

### Large Scenes: 20-Million-Triangle Seashell Instancing Stress Test and Chess Endgame
Generated by `python tools/gen_instanced_scene.py scenes/instanced_20m.xml` (~93 MB XML, ~10 s). One base mesh, a ribbed spiral seashell (a circle swept along a logarithmic helico-spiral, every length growing by the same factor per turn) with **1,000,000 triangles**, is stored once; the `<mesh>` itself plus **19 `<instance>`s** (each with its own translation, arbitrary-axis rotation and non-uniform scaling) reference it, giving **20,000,002 rendered triangles** (incl. a 2-triangle floor) while only **one 1M-triangle BVH** is built and kept in memory.

All values are medians of 3 runs:

| Scene | Rendered Tris | Resolution / Depth | Scene Load + BVH Build | BVH (1 Thread) | BVH (16 Threads) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| `instanced_20m.xml` | **20,000,002** | 1280×720 / 3 | 9.7 s | 1,898 ms | **196 ms** |
| `chess.xml` | 214,066 | 1280×720 / 4 | 1.3 s | 1,609 ms | **178 ms** |

Scene load is dominated by XML parsing (the 20M scene's file is 93 MB), not by BVH construction.

### Specification Example Scene (`scenes/example_scene.xml`)
- **Resolution:** `800×800`, **Max Depth:** `6`, **Triangles:** 12 unique / 24 instanced
- The XML is the specification's Section 4 example verbatim (including the small light triangle at $`y = 5`$, which only defines the direction $`\mathbf{d}_{light} = (0,-1,0)`$).
- **Scene Load + BVH Build (Median):** `1.1 ms` | **Render Time (Median of 3):** `39.6 ms` (1 thread), `5.8 ms` (16 threads)

---

## 5. Rendered Test Scenes

`chess.xml` and `instanced_20m.xml` are large (8 MB / 93 MB) and are not included in this repository; regenerate them with `python tools/gen_chess_scene.py scenes/chess.xml` and `python tools/gen_instanced_scene.py scenes/instanced_20m.xml`.

**`scenes/example_output.png`**: the specification's Section 4 example scene.

![Specification example scene](scenes/example_output.png)

**`scenes/benchmark_output.png`**: 38,402-triangle instanced benchmark scene (a twisted five-lobed "star gem" base mesh plus two rotated, scaled instances) with point lights, a triangular directional light, hard shadows, recursive mirror reflections and bilinear texture blending.

![Benchmark scene](scenes/benchmark_output.png)

**`scenes/chess.png`**: chess endgame, 214,066 rendered triangles. Pawn, rook, bishop and king are surfaces of revolution (a 2D profile swept around the y axis, with normals from the profile and split normals at sharp rims); each type is one `<mesh>` and the other pieces are translated `<instance>`s with the other colour's material. Ivory, glossy ebony (mirror 0.3) and gold materials, 2 point lights + triangular directional light, 8×8 checkerboard texture on a mirrored board (timings in Section 4).

![Chess endgame](scenes/chess.png)

**`scenes/instanced_20m.png`**: 20M-triangle instanced seashell scene (low triangular directional light, non-uniformly scaled and tilted instances, textured mirror floor).

![20M-triangle instancing scene](scenes/instanced_20m.png)

## License

MIT, see [LICENSE](LICENSE). `third_party/` keeps its own licenses: stb_image / stb_image_write (public domain / MIT) and tinyxml2 (zlib).

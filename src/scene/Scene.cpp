#include "Scene.h"
#include "../../third_party/tinyxml2.h"

#include <sstream>
#include <iostream>
#include <filesystem>
#include <cstdlib>

using namespace tinyxml2;

static bool safeParseInt(const std::string& str, int& outVal) {
    if (str.empty()) return false;
    char* endPtr = nullptr;
    long val = std::strtol(str.c_str(), &endPtr, 10);
    if (endPtr == str.c_str() || *endPtr != '\0') {
        return false;
    }
    outVal = static_cast<int>(val);
    return true;
}

static Vec3 parseVec3Text(const char* text, const Vec3& defaultVal = Vec3(0.0f)) {
    if (!text) return defaultVal;
    std::stringstream ss(text);
    Vec3 v = defaultVal;
    ss >> v.x >> v.y >> v.z;
    return v;
}

static float parseFloatText(const char* text, float defaultVal = 0.0f) {
    if (!text) return defaultVal;
    std::stringstream ss(text);
    float val = defaultVal;
    ss >> val;
    return val;
}

static int parseIntText(const char* text, int defaultVal = 0) {
    if (!text) return defaultVal;
    std::stringstream ss(text);
    int val = defaultVal;
    ss >> val;
    return val;
}

static void parseLightContainer(const XMLElement* parent,
                                Vec3& ambientLight,
                                std::vector<PointLight>& pointLights,
                                std::vector<TriangularLight>& triangularLights) {
    if (!parent) return;

    if (const XMLElement* ambElem = parent->FirstChildElement("ambientlight")) {
        ambientLight = parseVec3Text(ambElem->GetText(), ambientLight);
    }

    for (const XMLElement* plElem = parent->FirstChildElement("pointlight");
         plElem != nullptr;
         plElem = plElem->NextSiblingElement("pointlight")) {
        PointLight pl;
        pl.id = plElem->IntAttribute("id", static_cast<int>(pointLights.size() + 1));
        if (const XMLElement* pos = plElem->FirstChildElement("position"))
            pl.position = parseVec3Text(pos->GetText());
        if (const XMLElement* inten = plElem->FirstChildElement("intensity"))
            pl.intensity = parseVec3Text(inten->GetText());
        pointLights.push_back(pl);
    }

    for (const XMLElement* tlElem = parent->FirstChildElement("triangularlight");
         tlElem != nullptr;
         tlElem = tlElem->NextSiblingElement("triangularlight")) {
        TriangularLight tl;
        tl.id = tlElem->IntAttribute("id", static_cast<int>(triangularLights.size() + 1));
        if (const XMLElement* v1 = tlElem->FirstChildElement("vertex1"))
            tl.v1 = parseVec3Text(v1->GetText());
        if (const XMLElement* v2 = tlElem->FirstChildElement("vertex2"))
            tl.v2 = parseVec3Text(v2->GetText());
        if (const XMLElement* v3 = tlElem->FirstChildElement("vertex3"))
            tl.v3 = parseVec3Text(v3->GetText());
        if (const XMLElement* inten = tlElem->FirstChildElement("intensity"))
            tl.intensity = parseVec3Text(inten->GetText());
        tl.computeDirection();
        triangularLights.push_back(tl);
    }
}

static void parseMaterialElement(const XMLElement* matElem, std::unordered_map<int, Material>& materials) {
    if (!matElem) return;
    Material mat;
    mat.id = matElem->IntAttribute("id", static_cast<int>(materials.size() + 1));
    if (const XMLElement* e = matElem->FirstChildElement("ambient"))
        mat.ambient = parseVec3Text(e->GetText(), mat.ambient);
    if (const XMLElement* e = matElem->FirstChildElement("diffuse"))
        mat.diffuse = parseVec3Text(e->GetText(), mat.diffuse);
    if (const XMLElement* e = matElem->FirstChildElement("specular"))
        mat.specular = parseVec3Text(e->GetText(), mat.specular);
    if (const XMLElement* e = matElem->FirstChildElement("phongexponent"))
        mat.phongExponent = parseFloatText(e->GetText(), mat.phongExponent);
    if (const XMLElement* e = matElem->FirstChildElement("mirrorreflectance"))
        mat.mirrorReflectance = parseVec3Text(e->GetText(), mat.mirrorReflectance);
    if (const XMLElement* e = matElem->FirstChildElement("texturefactor"))
        mat.textureFactor = parseFloatText(e->GetText(), mat.textureFactor);
    materials[mat.id] = mat;
}

bool Scene::loadFromXML(const std::string& xmlFilepath, bool renderBaseMeshes) {
    XMLDocument doc;
    if (doc.LoadFile(xmlFilepath.c_str()) != XML_SUCCESS) {
        std::cerr << "[Error] Failed to load XML scene file: " << xmlFilepath << "\n";
        return false;
    }

    const XMLElement* root = doc.FirstChildElement("scene");
    if (!root) {
        root = doc.RootElement();
    }
    if (!root) {
        std::cerr << "[Error] Missing <scene> root element in " << xmlFilepath << "\n";
        return false;
    }

    if (const XMLElement* depthElem = root->FirstChildElement("maxraytracedepth")) {
        maxRayTraceDepth = parseIntText(depthElem->GetText(), 0);
    }
    if (const XMLElement* bgElem = root->FirstChildElement("background")) {
        background = parseVec3Text(bgElem->GetText(), Vec3(0.0f));
    }

    // Parse Camera
    if (const XMLElement* camElem = root->FirstChildElement("camera")) {
        if (const XMLElement* e = camElem->FirstChildElement("position"))
            camera.position = parseVec3Text(e->GetText(), camera.position);
        if (const XMLElement* e = camElem->FirstChildElement("gaze"))
            camera.gaze = parseVec3Text(e->GetText(), camera.gaze);
        if (const XMLElement* e = camElem->FirstChildElement("up"))
            camera.up = parseVec3Text(e->GetText(), camera.up);
        if (const XMLElement* e = camElem->FirstChildElement("nearplane")) {
            if (e->GetText()) {
                std::stringstream ss(e->GetText());
                ss >> camera.left >> camera.right >> camera.bottom >> camera.top;
            }
        }
        if (const XMLElement* e = camElem->FirstChildElement("neardistance"))
            camera.nearDistance = parseFloatText(e->GetText(), camera.nearDistance);
        if (const XMLElement* e = camElem->FirstChildElement("imageresolution")) {
            if (e->GetText()) {
                std::stringstream ss(e->GetText());
                ss >> camera.imageWidth >> camera.imageHeight;
            }
        }
        camera.initialize();
    }

    // Parse Lights (both directly under <scene> and inside <lights>)
    parseLightContainer(root, ambientLight, pointLights, triangularLights);
    if (const XMLElement* lightsElem = root->FirstChildElement("lights")) {
        parseLightContainer(lightsElem, ambientLight, pointLights, triangularLights);
    }

    // Parse Materials (both directly under <scene> and inside <materials>)
    for (const XMLElement* matElem = root->FirstChildElement("material");
         matElem != nullptr;
         matElem = matElem->NextSiblingElement("material")) {
        parseMaterialElement(matElem, materials);
    }
    if (const XMLElement* matsElem = root->FirstChildElement("materials")) {
        for (const XMLElement* matElem = matsElem->FirstChildElement("material");
             matElem != nullptr;
             matElem = matElem->NextSiblingElement("material")) {
            parseMaterialElement(matElem, materials);
        }
    }

    // Parse Transformations
    if (const XMLElement* transElem = root->FirstChildElement("transformations")) {
        for (const XMLElement* tElem = transElem->FirstChildElement("translation");
             tElem != nullptr;
             tElem = tElem->NextSiblingElement("translation")) {
            int id = tElem->IntAttribute("id", 1);
            Vec3 t = parseVec3Text(tElem->GetText());
            translations[id] = Mat4::translate(t.x, t.y, t.z);
        }
        for (const XMLElement* sElem = transElem->FirstChildElement("scaling");
             sElem != nullptr;
             sElem = sElem->NextSiblingElement("scaling")) {
            int id = sElem->IntAttribute("id", 1);
            Vec3 s = parseVec3Text(sElem->GetText(), Vec3(1.0f));
            scalings[id] = Mat4::scale(s.x, s.y, s.z);
        }
        for (const XMLElement* rElem = transElem->FirstChildElement("rotation");
             rElem != nullptr;
             rElem = rElem->NextSiblingElement("rotation")) {
            int id = rElem->IntAttribute("id", 1);
            if (rElem->GetText()) {
                std::stringstream ss(rElem->GetText());
                float angle = 0.0f, rx = 0.0f, ry = 1.0f, rz = 0.0f;
                ss >> angle >> rx >> ry >> rz;
                rotations[id] = Mat4::rotate(angle, rx, ry, rz);
            }
        }
    }

    // Parse Vertex, Texture, and Normal data
    if (const XMLElement* vElem = root->FirstChildElement("vertexdata")) {
        if (vElem->GetText()) {
            std::stringstream ss(vElem->GetText());
            float x, y, z;
            while (ss >> x >> y >> z) {
                vertices.emplace_back(x, y, z);
            }
        }
    }

    if (const XMLElement* tElem = root->FirstChildElement("texturedata")) {
        if (tElem->GetText()) {
            std::stringstream ss(tElem->GetText());
            float u, v;
            while (ss >> u >> v) {
                texCoords.emplace_back(u, v);
            }
        }
    }

    if (const XMLElement* nElem = root->FirstChildElement("normaldata")) {
        if (nElem->GetText()) {
            std::stringstream ss(nElem->GetText());
            float nx, ny, nz;
            while (ss >> nx >> ny >> nz) {
                normals.emplace_back(nx, ny, nz);
            }
        }
    }

    // Parse Texture Image
    if (const XMLElement* texImgElem = root->FirstChildElement("textureimage")) {
        if (texImgElem->GetText()) {
            // Keep the whole path (it may contain spaces); only trim surrounding whitespace
            texturePath = texImgElem->GetText();
            texturePath.erase(texturePath.find_last_not_of(" \t\r\n") + 1);
            texturePath.erase(0, texturePath.find_first_not_of(" \t\r\n"));
            if (!texturePath.empty()) {
                std::filesystem::path sceneDir = std::filesystem::path(xmlFilepath).parent_path();
                std::filesystem::path candidate = sceneDir / texturePath;
                if (!texture.loadFromFile(candidate.string())) {
                    if (!texture.loadFromFile(texturePath)) {
                        std::cerr << "[Warning] Could not load texture image: " << texturePath << "\n";
                    }
                }
            }
        }
    }

    // Parse Objects (<mesh> and <instance>)
    if (const XMLElement* objsElem = root->FirstChildElement("objects")) {
        bool warnedOutOfBounds = false;

        // Helper for 1-based and negative (relative) Wavefront OBJ indices
        auto resolveIndex = [&warnedOutOfBounds](int rawIdx, size_t arraySize, const char* label) -> int {
            if (rawIdx == 0 || arraySize == 0) return -1;
            int resolved = (rawIdx > 0) ? (rawIdx - 1) : (static_cast<int>(arraySize) + rawIdx);
            if (resolved < 0 || resolved >= static_cast<int>(arraySize)) {
                if (!warnedOutOfBounds) {
                    std::cerr << "[Warning] Out-of-bounds " << label << " index " << rawIdx
                              << " (array size: " << arraySize << ")\n";
                    warnedOutOfBounds = true;
                }
                return -1;
            }
            return resolved;
        };

        // 1. Parse all base meshes first so instances can reference them
        int meshOrdinal = 0;
        for (const XMLElement* meshElem = objsElem->FirstChildElement("mesh");
             meshElem != nullptr;
             meshElem = meshElem->NextSiblingElement("mesh")) {
            BaseMesh baseMesh;
            baseMesh.id = meshElem->IntAttribute("id", ++meshOrdinal);
            if (const XMLElement* matIdElem = meshElem->FirstChildElement("materialid")) {
                baseMesh.defaultMaterialId = parseIntText(matIdElem->GetText(), 1);
            }

            std::vector<Triangle> meshTriangles;
            if (const XMLElement* facesElem = meshElem->FirstChildElement("faces")) {
                if (facesElem->GetText()) {
                    std::stringstream ss(facesElem->GetText());
                    std::string tok0, tok1, tok2;

                    auto parseFaceToken = [](const std::string& token, int& vi, int& ti, int& ni) -> bool {
                        vi = 0; ti = 0; ni = 0;
                        size_t s1 = token.find('/');
                        if (s1 == std::string::npos) {
                            return safeParseInt(token, vi);
                        }
                        if (!safeParseInt(token.substr(0, s1), vi)) {
                            return false;
                        }
                        size_t s2 = token.find('/', s1 + 1);
                        if (s2 == std::string::npos) {
                            if (s1 + 1 < token.size()) {
                                safeParseInt(token.substr(s1 + 1), ti);
                            }
                            return true;
                        }
                        if (s2 > s1 + 1) {
                            safeParseInt(token.substr(s1 + 1, s2 - s1 - 1), ti);
                        }
                        if (s2 + 1 < token.size()) {
                            safeParseInt(token.substr(s2 + 1), ni);
                        }
                        return true;
                    };

                    while (ss >> tok0 >> tok1 >> tok2) {
                        int vIdx[3], tIdx[3], nIdx[3];
                        if (!parseFaceToken(tok0, vIdx[0], tIdx[0], nIdx[0]) ||
                            !parseFaceToken(tok1, vIdx[1], tIdx[1], nIdx[1]) ||
                            !parseFaceToken(tok2, vIdx[2], tIdx[2], nIdx[2])) {
                            std::cerr << "[Warning] Skipping malformed face token triplet: "
                                      << tok0 << " " << tok1 << " " << tok2 << "\n";
                            continue;
                        }

                        int rv0 = resolveIndex(vIdx[0], vertices.size(), "vertex");
                        int rv1 = resolveIndex(vIdx[1], vertices.size(), "vertex");
                        int rv2 = resolveIndex(vIdx[2], vertices.size(), "vertex");
                        if (rv0 < 0 || rv1 < 0 || rv2 < 0) {
                            std::cerr << "[Warning] Skipping face with out-of-bounds vertex index: "
                                      << tok0 << " " << tok1 << " " << tok2 << "\n";
                            continue;
                        }

                        auto getUV = [&](int idx) -> Vec2 {
                            if (idx == 0) return Vec2(0.0f, 0.0f);
                            int r = resolveIndex(idx, texCoords.size(), "texture");
                            return (r >= 0) ? texCoords[r] : Vec2(0.0f, 0.0f);
                        };
                        auto getN = [&](int idx) -> Vec3 {
                            if (idx == 0) return Vec3(0.0f);
                            int r = resolveIndex(idx, normals.size(), "normal");
                            return (r >= 0) ? normals[r] : Vec3(0.0f);
                        };

                        Vec3 v0 = vertices[rv0], v1 = vertices[rv1], v2 = vertices[rv2];
                        Vec2 uv0 = getUV(tIdx[0]), uv1 = getUV(tIdx[1]), uv2 = getUV(tIdx[2]);
                        Vec3 n0 = getN(nIdx[0]), n1 = getN(nIdx[1]), n2 = getN(nIdx[2]);

                        meshTriangles.emplace_back(v0, v1, v2, uv0, uv1, uv2, n0, n1, n2);
                    }
                }
            }

            totalUniqueTriangles += meshTriangles.size();
            baseMesh.bvh.build(meshTriangles);
            baseMeshes[baseMesh.id] = std::move(baseMesh);
        }

        // 2. Register base meshes as renderable objects in world space (unless --instances-only is set)
        if (renderBaseMeshes) {
            int meshOrdinal = 0;
            for (const XMLElement* meshElem = objsElem->FirstChildElement("mesh");
                 meshElem != nullptr;
                 meshElem = meshElem->NextSiblingElement("mesh")) {
                // Same default id as the parsing loop above: position among <mesh> elements (1-based)
                int id = meshElem->IntAttribute("id", ++meshOrdinal);
                auto it = baseMeshes.find(id);
                if (it != baseMeshes.end()) {
                    const BaseMesh* bm = &(it->second);
                    bool isIdentity = true;
                    Mat4 M = Mat4::identity();
                    if (const XMLElement* trElem = meshElem->FirstChildElement("transformations")) {
                        if (trElem->GetText()) {
                            M = parseTransformationsString(trElem->GetText(), isIdentity);
                        }
                    }
                    renderObjects.emplace_back(bm, bm->defaultMaterialId, M, isIdentity);
                    totalInstancedTriangles += bm->bvh.triangles.size();
                }
            }
        }

        // 3. Parse and register <instance> elements
        for (const XMLElement* instElem = objsElem->FirstChildElement("instance");
             instElem != nullptr;
             instElem = instElem->NextSiblingElement("instance")) {
            int baseMeshId = 1;
            if (const XMLElement* bmElem = instElem->FirstChildElement("basemeshid")) {
                baseMeshId = parseIntText(bmElem->GetText(), 1);
            }
            auto it = baseMeshes.find(baseMeshId);
            if (it == baseMeshes.end()) {
                std::cerr << "[Warning] Instance references non-existent basemeshid=" << baseMeshId << "\n";
                continue;
            }
            const BaseMesh* bm = &(it->second);

            int matId = bm->defaultMaterialId;
            if (const XMLElement* matElem = instElem->FirstChildElement("materialid")) {
                matId = parseIntText(matElem->GetText(), matId);
            }

            bool isIdentity = true;
            Mat4 M = Mat4::identity();
            if (const XMLElement* trElem = instElem->FirstChildElement("transformations")) {
                if (trElem->GetText()) {
                    M = parseTransformationsString(trElem->GetText(), isIdentity);
                }
            }

            renderObjects.emplace_back(bm, matId, M, isIdentity);
            totalInstancedTriangles += bm->bvh.triangles.size();
        }
    }

    return true;
}

// Transformation Convention:
// The transformations listed in <transformations> (e.g., "t1 r1 s1") are applied from right to left to points:
// M = T1 * R1 * S1
Mat4 Scene::parseTransformationsString(const std::string& transStr, bool& isIdentityOut) const {
    std::stringstream ss(transStr);
    std::string token;
    Mat4 M = Mat4::identity();
    isIdentityOut = true;

    while (ss >> token) {
        if (token.size() < 2) continue;
        char type = token[0];
        int id = 0;
        if (!safeParseInt(token.substr(1), id)) {
            std::cerr << "[Warning] Ignoring invalid transformation token: " << token << "\n";
            continue;
        }

        if (type == 't' || type == 'T') {
            auto it = translations.find(id);
            if (it != translations.end()) {
                M = M * it->second;
                isIdentityOut = false;
            } else {
                std::cerr << "[Warning] Unknown translation id in token: " << token << "\n";
            }
        } else if (type == 'r' || type == 'R') {
            auto it = rotations.find(id);
            if (it != rotations.end()) {
                M = M * it->second;
                isIdentityOut = false;
            } else {
                std::cerr << "[Warning] Unknown rotation id in token: " << token << "\n";
            }
        } else if (type == 's' || type == 'S') {
            auto it = scalings.find(id);
            if (it != scalings.end()) {
                M = M * it->second;
                isIdentityOut = false;
            } else {
                std::cerr << "[Warning] Unknown scaling id in token: " << token << "\n";
            }
        }
    }

    return M;
}

bool Scene::intersect(const Ray& ray, float tMin, float tMax, HitRecord& closestRec, bool useBVH) const {
    bool hitAny = false;
    float currentMax = tMax;

    for (const auto& obj : renderObjects) {
        HitRecord tempRec;
        if (obj.intersect(ray, tMin, currentMax, tempRec, useBVH)) {
            hitAny = true;
            currentMax = tempRec.t;
            closestRec = tempRec;
        }
    }

    return hitAny;
}

bool Scene::intersectShadow(const Ray& shadowRay, float tMin, float tMax, bool useBVH) const {
    for (const auto& obj : renderObjects) {
        HitRecord tempRec;
        if (obj.intersect(shadowRay, tMin, tMax, tempRec, useBVH)) {
            return true;
        }
    }
    return false;
}

const Material& Scene::getMaterial(int id) const {
    static const Material defaultMat;
    auto it = materials.find(id);
    if (it != materials.end()) {
        return it->second;
    }
    return defaultMat;
}

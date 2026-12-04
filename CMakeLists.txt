cmake_minimum_required(VERSION 3.14)
project(CSE461_RayTracer LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

find_package(Threads REQUIRED)

add_executable(raytracer
    src/main.cpp
    src/geometry/BVH.cpp
    src/scene/Texture.cpp
    src/scene/Scene.cpp
    src/renderer/Renderer.cpp
    third_party/tinyxml2.cpp
)

target_include_directories(raytracer PRIVATE src third_party)
target_link_libraries(raytracer PRIVATE Threads::Threads)

if(MSVC)
    target_compile_options(raytracer PRIVATE /O2 /W3)
else()
    target_compile_options(raytracer PRIVATE -O3 -Wall -Wextra)
endif()

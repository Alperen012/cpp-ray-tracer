CXX      := g++
CXXFLAGS := -std=c++17 -O3 -Wall -Wextra -pthread -Isrc -Ithird_party
TARGET   := raytracer

SRCS := \
    src/main.cpp \
    src/geometry/BVH.cpp \
    src/scene/Texture.cpp \
    src/scene/Scene.cpp \
    src/renderer/Renderer.cpp \
    third_party/tinyxml2.cpp

all: $(TARGET)

$(TARGET): $(SRCS)
	$(CXX) $(CXXFLAGS) $(SRCS) -o $(TARGET)

clean:
	rm -f $(TARGET) $(TARGET).exe *.png

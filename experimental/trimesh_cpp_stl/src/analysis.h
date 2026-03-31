#pragma once

#include <cstddef>
#include <optional>
#include <utility>
#include <vector>

#include "mesh.h"

namespace trimesh_cpp_stl {

struct PickResult {
    std::size_t id = 0;
    double distance = 0.0;
};

struct SegmentationResult {
    std::vector<int> faceRegion;
    int regionCount = 0;
    std::vector<std::pair<std::size_t, std::size_t>> angleBoundaryEdges;
};

struct BoundaryLoop {
    std::vector<std::size_t> vertices;
    double signedArea2D = 0.0;
    bool isOuter = false;
};

struct ContourResult {
    std::vector<std::pair<std::size_t, std::size_t>> boundaryEdges;
    std::vector<BoundaryLoop> loops;
    std::vector<BoundaryLoop> outerLoops;
    std::vector<BoundaryLoop> innerLoops;
};

struct PocketResult {
    std::vector<BoundaryLoop> pocketLoops;
};

class MeshAnalysis {
public:
    static std::optional<PickResult> pickVertex(const Mesh& mesh, const Vec3& query);
    static std::optional<PickResult> pickEdge(const Mesh& mesh, const Vec3& query);
    static std::optional<PickResult> pickFace(const Mesh& mesh, const Vec3& query);

    static std::vector<std::size_t> geodesicPath(const Mesh& mesh, std::size_t startVertex, std::size_t endVertex);

    static SegmentationResult segmentByAngle(const Mesh& mesh, double degreesThreshold);
    static ContourResult extractContoursAndHoles(const Mesh& mesh);
    static PocketResult detectPockets(const Mesh& mesh, double concavityDegrees = 20.0);
};

} // namespace trimesh_cpp_stl

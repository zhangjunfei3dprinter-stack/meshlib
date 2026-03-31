#include <exception>
#include <iomanip>
#include <iostream>
#include <string>

#include "analysis.h"
#include "stl_io.h"

using trimesh_cpp_stl::Mesh;
using trimesh_cpp_stl::MeshAnalysis;
using trimesh_cpp_stl::StlIO;
using trimesh_cpp_stl::Vec3;

namespace {

bool parseVec3(char** argv, int start, Vec3& out) {
    try {
        out.x = std::stod(argv[start]);
        out.y = std::stod(argv[start + 1]);
        out.z = std::stod(argv[start + 2]);
        return true;
    } catch (...) {
        return false;
    }
}

void printUsage() {
    std::cout
        << "Usage:\n"
        << "  trimesh_cpp_stl clean <input.stl> [output.stl]\n"
        << "  trimesh_cpp_stl pick <input.stl> <x> <y> <z>\n"
        << "  trimesh_cpp_stl geodesic <input.stl> <start_vid> <end_vid>\n"
        << "  trimesh_cpp_stl segment-angle <input.stl> <deg_threshold>\n"
        << "  trimesh_cpp_stl contours <input.stl>\n"
        << "  trimesh_cpp_stl pockets <input.stl> [concavity_deg]\n\n"
        << "Commands:\n"
        << "  clean          去重+去退化面+统计（可选导出）\n"
        << "  pick           顶点/边/面拾取（最近元素）\n"
        << "  geodesic       顶点图 Dijkstra 测地线路径\n"
        << "  segment-angle  按面法向夹角进行区域分割并提取角度边界线\n"
        << "  contours       提取外轮廓/内轮廓（孔洞边界）\n"
        << "  pockets        基于凹二面角闭环的 pocket 识别（启发式）\n";
}

Mesh loadAndPrepare(const std::string& input) {
    Mesh mesh = StlIO::load(input);
    mesh.mergeDuplicateVertices();
    mesh.removeDegenerateTriangles();
    return mesh;
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 3) {
        printUsage();
        return 1;
    }

    const std::string command = argv[1];
    const std::string input = argv[2];

    try {
        Mesh mesh = loadAndPrepare(input);

        if (command == "clean") {
            std::cout << "Input: " << input << "\n";
            std::cout << mesh.summary() << "\n";
            if (argc == 4) {
                StlIO::saveAscii(mesh, argv[3], "cleaned");
                std::cout << "Wrote cleaned mesh: " << argv[3] << "\n";
            }
            return 0;
        }

        if (command == "pick") {
            if (argc != 6) {
                printUsage();
                return 1;
            }
            Vec3 q;
            if (!parseVec3(argv, 3, q)) {
                throw std::runtime_error("Invalid pick query point");
            }

            const auto v = MeshAnalysis::pickVertex(mesh, q);
            const auto e = MeshAnalysis::pickEdge(mesh, q);
            const auto f = MeshAnalysis::pickFace(mesh, q);

            std::cout << std::fixed << std::setprecision(6);
            if (v) std::cout << "Nearest Vertex: id=" << v->id << ", dist=" << v->distance << "\n";
            if (e) std::cout << "Nearest Edge: id=" << e->id << ", dist=" << e->distance << "\n";
            if (f) std::cout << "Nearest Face: id=" << f->id << ", dist=" << f->distance << "\n";
            return 0;
        }

        if (command == "geodesic") {
            if (argc != 5) {
                printUsage();
                return 1;
            }
            const std::size_t start = static_cast<std::size_t>(std::stoul(argv[3]));
            const std::size_t end = static_cast<std::size_t>(std::stoul(argv[4]));
            const auto path = MeshAnalysis::geodesicPath(mesh, start, end);
            if (path.empty()) {
                std::cout << "No path found\n";
                return 0;
            }
            std::cout << "Geodesic Path Vertex Count: " << path.size() << "\n";
            std::cout << "Path: ";
            for (std::size_t i = 0; i < path.size(); ++i) {
                std::cout << path[i] << (i + 1 == path.size() ? "\n" : " -> ");
            }
            return 0;
        }

        if (command == "segment-angle") {
            if (argc != 4) {
                printUsage();
                return 1;
            }
            const double deg = std::stod(argv[3]);
            const auto seg = MeshAnalysis::segmentByAngle(mesh, deg);
            std::cout << "Region Count: " << seg.regionCount << "\n";
            std::cout << "Angle Boundary Edges: " << seg.angleBoundaryEdges.size() << "\n";
            return 0;
        }

        if (command == "contours") {
            const auto contours = MeshAnalysis::extractContoursAndHoles(mesh);
            std::cout << "Boundary Edges: " << contours.boundaryEdges.size() << "\n";
            std::cout << "Boundary Loops: " << contours.loops.size() << "\n";
            std::cout << "Outer Loops: " << contours.outerLoops.size() << "\n";
            std::cout << "Inner Loops (Holes): " << contours.innerLoops.size() << "\n";
            return 0;
        }

        if (command == "pockets") {
            const double concavity = (argc >= 4) ? std::stod(argv[3]) : 20.0;
            const auto pockets = MeshAnalysis::detectPockets(mesh, concavity);
            std::cout << "Pocket Loops: " << pockets.pocketLoops.size() << "\n";
            return 0;
        }

        printUsage();
        return 1;
    } catch (const std::exception& ex) {
        std::cerr << "Error: " << ex.what() << "\n";
        return 2;
    }
}

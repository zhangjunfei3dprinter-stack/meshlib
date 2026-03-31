#include "stl_io.h"

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace trimesh_cpp_stl {

namespace {

bool isLikelyAscii(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        throw std::runtime_error("Cannot open STL file: " + path);
    }

    std::string header(80, '\0');
    in.read(header.data(), static_cast<std::streamsize>(header.size()));
    const std::streamsize readBytes = in.gcount();
    if (readBytes < 5) {
        return false;
    }

    const std::string prefix = header.substr(0, 5);
    std::string lowered;
    lowered.resize(prefix.size());
    std::transform(prefix.begin(), prefix.end(), lowered.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });

    if (lowered != "solid") {
        return false;
    }

    // Disambiguation: binary STL can also start with "solid".
    // Check whether file size matches binary layout.
    in.seekg(0, std::ios::end);
    const auto fileSize = static_cast<std::uint64_t>(in.tellg());
    if (fileSize < 84) {
        return true;
    }

    in.seekg(80, std::ios::beg);
    std::uint32_t triCount = 0;
    in.read(reinterpret_cast<char*>(&triCount), sizeof(triCount));
    const std::uint64_t expected = 84ULL + static_cast<std::uint64_t>(triCount) * 50ULL;

    return expected != fileSize;
}

float readFloat(std::istream& in) {
    float value = 0.0F;
    in.read(reinterpret_cast<char*>(&value), sizeof(value));
    if (!in) {
        throw std::runtime_error("Unexpected EOF while reading binary STL");
    }
    return value;
}

Mesh loadBinaryStl(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        throw std::runtime_error("Cannot open STL file: " + path);
    }

    char header[80];
    in.read(header, sizeof(header));

    std::uint32_t triCount = 0;
    in.read(reinterpret_cast<char*>(&triCount), sizeof(triCount));

    Mesh mesh;
    mesh.vertices.reserve(static_cast<std::size_t>(triCount) * 3U);
    mesh.triangles.reserve(static_cast<std::size_t>(triCount));

    for (std::uint32_t i = 0; i < triCount; ++i) {
        (void)readFloat(in);
        (void)readFloat(in);
        (void)readFloat(in);

        Triangle tri;
        for (int k = 0; k < 3; ++k) {
            const float x = readFloat(in);
            const float y = readFloat(in);
            const float z = readFloat(in);
            tri.idx[k] = mesh.vertices.size();
            mesh.vertices.emplace_back(x, y, z);
        }

        std::uint16_t attr = 0;
        in.read(reinterpret_cast<char*>(&attr), sizeof(attr));
        if (!in) {
            throw std::runtime_error("Unexpected EOF while reading STL attributes");
        }

        mesh.triangles.push_back(tri);
    }

    return mesh;
}

Mesh loadAsciiStl(const std::string& path) {
    std::ifstream in(path);
    if (!in) {
        throw std::runtime_error("Cannot open STL file: " + path);
    }

    Mesh mesh;
    std::string line;

    while (std::getline(in, line)) {
        std::istringstream iss(line);
        std::string token;
        iss >> token;

        std::string lowered = token;
        std::transform(lowered.begin(), lowered.end(), lowered.begin(), [](unsigned char c) {
            return static_cast<char>(std::tolower(c));
        });

        if (lowered == "facet") {
            std::getline(in, line); // outer loop
            Triangle tri;
            for (int k = 0; k < 3; ++k) {
                std::getline(in, line);
                std::istringstream vss(line);
                std::string vertexToken;
                double x = 0.0;
                double y = 0.0;
                double z = 0.0;
                vss >> vertexToken >> x >> y >> z;
                tri.idx[k] = mesh.vertices.size();
                mesh.vertices.emplace_back(x, y, z);
            }
            std::getline(in, line); // endloop
            std::getline(in, line); // endfacet
            mesh.triangles.push_back(tri);
        }
    }

    return mesh;
}

} // namespace

Mesh StlIO::load(const std::string& path) {
    if (isLikelyAscii(path)) {
        return loadAsciiStl(path);
    }
    return loadBinaryStl(path);
}

void StlIO::saveAscii(const Mesh& mesh, const std::string& path, const std::string& solidName) {
    std::ofstream out(path);
    if (!out) {
        throw std::runtime_error("Cannot open output STL file: " + path);
    }

    out << "solid " << solidName << "\n";
    for (const auto& tri : mesh.triangles) {
        const Vec3& a = mesh.vertices[tri.idx[0]];
        const Vec3& b = mesh.vertices[tri.idx[1]];
        const Vec3& c = mesh.vertices[tri.idx[2]];
        const Vec3 n = cross(b - a, c - a);
        const double norm = length(n);
        const Vec3 normal = norm > 0.0 ? n * (1.0 / norm) : Vec3{0.0, 0.0, 0.0};

        out << "  facet normal " << normal.x << " " << normal.y << " " << normal.z << "\n";
        out << "    outer loop\n";
        out << "      vertex " << a.x << " " << a.y << " " << a.z << "\n";
        out << "      vertex " << b.x << " " << b.y << " " << b.z << "\n";
        out << "      vertex " << c.x << " " << c.y << " " << c.z << "\n";
        out << "    endloop\n";
        out << "  endfacet\n";
    }
    out << "endsolid " << solidName << "\n";
}

} // namespace trimesh_cpp_stl

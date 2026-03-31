#include "mesh.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <unordered_map>

namespace trimesh_cpp_stl {

Vec3 Vec3::operator+(const Vec3& rhs) const {
    return {x + rhs.x, y + rhs.y, z + rhs.z};
}

Vec3 Vec3::operator-(const Vec3& rhs) const {
    return {x - rhs.x, y - rhs.y, z - rhs.z};
}

Vec3 Vec3::operator*(double s) const {
    return {x * s, y * s, z * s};
}

double dot(const Vec3& a, const Vec3& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

Vec3 cross(const Vec3& a, const Vec3& b) {
    return {
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x,
    };
}

double length(const Vec3& v) {
    return std::sqrt(dot(v, v));
}

bool Mesh::empty() const {
    return triangles.empty() || vertices.empty();
}

BoundingBox Mesh::bbox() const {
    BoundingBox box;
    if (vertices.empty()) {
        return box;
    }

    box.min = vertices.front();
    box.max = vertices.front();
    box.valid = true;

    for (const auto& v : vertices) {
        box.min.x = std::min(box.min.x, v.x);
        box.min.y = std::min(box.min.y, v.y);
        box.min.z = std::min(box.min.z, v.z);

        box.max.x = std::max(box.max.x, v.x);
        box.max.y = std::max(box.max.y, v.y);
        box.max.z = std::max(box.max.z, v.z);
    }

    return box;
}

double Mesh::surfaceArea() const {
    double area = 0.0;
    for (const auto& tri : triangles) {
        const Vec3& a = vertices[tri.idx[0]];
        const Vec3& b = vertices[tri.idx[1]];
        const Vec3& c = vertices[tri.idx[2]];
        area += 0.5 * length(cross(b - a, c - a));
    }
    return area;
}

double Mesh::signedVolume() const {
    double vol = 0.0;
    for (const auto& tri : triangles) {
        const Vec3& a = vertices[tri.idx[0]];
        const Vec3& b = vertices[tri.idx[1]];
        const Vec3& c = vertices[tri.idx[2]];
        vol += dot(a, cross(b, c));
    }
    return vol / 6.0;
}

void Mesh::removeDegenerateTriangles(double eps) {
    std::vector<Triangle> cleaned;
    cleaned.reserve(triangles.size());

    for (const auto& tri : triangles) {
        if (tri.idx[0] == tri.idx[1] || tri.idx[1] == tri.idx[2] || tri.idx[0] == tri.idx[2]) {
            continue;
        }
        const Vec3& a = vertices[tri.idx[0]];
        const Vec3& b = vertices[tri.idx[1]];
        const Vec3& c = vertices[tri.idx[2]];
        const double area2 = length(cross(b - a, c - a));
        if (area2 > eps) {
            cleaned.push_back(tri);
        }
    }

    triangles.swap(cleaned);
}

namespace {

struct QuantKey {
    long long x = 0;
    long long y = 0;
    long long z = 0;

    bool operator==(const QuantKey& rhs) const {
        return x == rhs.x && y == rhs.y && z == rhs.z;
    }
};

struct QuantKeyHash {
    std::size_t operator()(const QuantKey& key) const {
        std::size_t h = std::hash<long long>{}(key.x);
        h ^= std::hash<long long>{}(key.y + 0x9e3779b97f4a7c15ULL + (h << 6U) + (h >> 2U));
        h ^= std::hash<long long>{}(key.z + 0x9e3779b97f4a7c15ULL + (h << 6U) + (h >> 2U));
        return h;
    }
};

QuantKey quantize(const Vec3& p, double eps) {
    return {
        static_cast<long long>(std::llround(p.x / eps)),
        static_cast<long long>(std::llround(p.y / eps)),
        static_cast<long long>(std::llround(p.z / eps)),
    };
}

} // namespace

void Mesh::mergeDuplicateVertices(double eps) {
    if (vertices.empty()) {
        return;
    }

    std::unordered_map<QuantKey, std::size_t, QuantKeyHash> map;
    map.reserve(vertices.size());

    std::vector<Vec3> newVerts;
    newVerts.reserve(vertices.size());

    std::vector<std::size_t> remap(vertices.size(), 0);

    for (std::size_t i = 0; i < vertices.size(); ++i) {
        QuantKey key = quantize(vertices[i], eps);
        auto it = map.find(key);
        if (it == map.end()) {
            const std::size_t newId = newVerts.size();
            map.emplace(key, newId);
            newVerts.push_back(vertices[i]);
            remap[i] = newId;
        } else {
            remap[i] = it->second;
        }
    }

    for (auto& tri : triangles) {
        tri.idx[0] = remap[tri.idx[0]];
        tri.idx[1] = remap[tri.idx[1]];
        tri.idx[2] = remap[tri.idx[2]];
    }

    vertices.swap(newVerts);
}

std::string Mesh::summary() const {
    std::ostringstream oss;
    const auto box = bbox();

    oss << std::fixed << std::setprecision(6);
    oss << "Vertices: " << vertices.size() << "\n";
    oss << "Triangles: " << triangles.size() << "\n";
    oss << "Surface Area: " << surfaceArea() << "\n";
    oss << "Signed Volume: " << signedVolume() << "\n";

    if (box.valid) {
        oss << "BBox Min: [" << box.min.x << ", " << box.min.y << ", " << box.min.z << "]\n";
        oss << "BBox Max: [" << box.max.x << ", " << box.max.y << ", " << box.max.z << "]\n";
    }

    return oss.str();
}

} // namespace trimesh_cpp_stl

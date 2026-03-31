#pragma once

#include <array>
#include <cstddef>
#include <string>
#include <vector>

namespace trimesh_cpp_stl {

struct Vec3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    Vec3() = default;
    Vec3(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}

    Vec3 operator+(const Vec3& rhs) const;
    Vec3 operator-(const Vec3& rhs) const;
    Vec3 operator*(double s) const;
};

double dot(const Vec3& a, const Vec3& b);
Vec3 cross(const Vec3& a, const Vec3& b);
double length(const Vec3& v);

struct Triangle {
    std::array<std::size_t, 3> idx{};
};

struct BoundingBox {
    Vec3 min;
    Vec3 max;
    bool valid = false;
};

class Mesh {
public:
    std::vector<Vec3> vertices;
    std::vector<Triangle> triangles;

    [[nodiscard]] bool empty() const;
    [[nodiscard]] BoundingBox bbox() const;
    [[nodiscard]] double surfaceArea() const;
    [[nodiscard]] double signedVolume() const;

    void removeDegenerateTriangles(double eps = 1e-12);
    void mergeDuplicateVertices(double eps = 1e-9);

    [[nodiscard]] std::string summary() const;
};

} // namespace trimesh_cpp_stl

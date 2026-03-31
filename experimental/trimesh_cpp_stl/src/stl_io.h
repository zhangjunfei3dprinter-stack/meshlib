#pragma once

#include <string>

#include "mesh.h"

namespace trimesh_cpp_stl {

class StlIO {
public:
    static Mesh load(const std::string& path);
    static void saveAscii(const Mesh& mesh, const std::string& path, const std::string& solidName = "mesh");
};

} // namespace trimesh_cpp_stl

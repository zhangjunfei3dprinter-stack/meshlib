cmake_minimum_required(VERSION 3.16)
project(trimesh_cpp_stl LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_executable(trimesh_cpp_stl
    src/main.cpp
    src/mesh.cpp
    src/stl_io.cpp
    src/analysis.cpp
)

target_include_directories(trimesh_cpp_stl PRIVATE src)

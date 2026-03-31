# trimesh_cpp_stl

这是一个“trimesh 全量 C++ 迁移”的阶段化实现，当前重点是 STL 模型处理 + 几何分析能力。

> 说明：该模块不是 trimesh 全量等价重写，而是可运行的 C++ 基础系统，便于迭代扩展。

## 已支持能力

- STL 读写：ASCII/Binary STL 加载 + ASCII 导出
- 网格清理：顶点去重、退化三角形移除
- 基础统计：面积、体积、包围盒
- 拾取：顶点/边/面最近元素拾取
- 测地线：基于顶点图最短路径（Dijkstra）
- 按角度分割：按面法向夹角阈值做区域分割
- 角度边界线提取：提取跨分割区域边
- 轮廓线提取：边界边、边界环提取
- 内外轮廓（孔洞）识别：外环/内环分类（启发式）
- pocket 识别：基于凹二面角闭环（启发式）

## 构建

```bash
cmake -S experimental/trimesh_cpp_stl -B build/trimesh_cpp_stl
cmake --build build/trimesh_cpp_stl -j
```

## CLI 用法

```bash
# 清理和统计（可选导出）
./build/trimesh_cpp_stl/trimesh_cpp_stl clean input.stl [cleaned.stl]

# 顶点/边/面拾取
./build/trimesh_cpp_stl/trimesh_cpp_stl pick input.stl x y z

# 测地线路径（顶点ID）
./build/trimesh_cpp_stl/trimesh_cpp_stl geodesic input.stl start_vid end_vid

# 按角度分割 + 边界线统计
./build/trimesh_cpp_stl/trimesh_cpp_stl segment-angle input.stl 30

# 内外轮廓 + 孔洞统计
./build/trimesh_cpp_stl/trimesh_cpp_stl contours input.stl

# pocket 闭环统计（默认凹角阈值20°）
./build/trimesh_cpp_stl/trimesh_cpp_stl pockets input.stl [20]
```

## 说明与限制

- 轮廓/孔洞/ pocket 的闭环分类是启发式方法，适合作为工程起点。
- 测地线当前基于顶点图最短路径，不是连续曲面精确测地线。
- 复杂非流形网格建议先进行修复再运行高级分析。

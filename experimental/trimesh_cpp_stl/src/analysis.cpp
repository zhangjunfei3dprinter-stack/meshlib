#include "analysis.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <queue>
#include <stdexcept>
#include <unordered_map>

namespace trimesh_cpp_stl {

namespace {

constexpr double kPi = 3.14159265358979323846;

struct EdgeKey {
    std::size_t a = 0;
    std::size_t b = 0;

    EdgeKey(std::size_t x, std::size_t y) : a(std::min(x, y)), b(std::max(x, y)) {}

    bool operator==(const EdgeKey& rhs) const {
        return a == rhs.a && b == rhs.b;
    }
};

struct EdgeKeyHash {
    std::size_t operator()(const EdgeKey& key) const {
        return std::hash<std::size_t>{}(key.a) ^ (std::hash<std::size_t>{}(key.b) << 1U);
    }
};

struct EdgeRecord {
    std::size_t v0 = 0;
    std::size_t v1 = 0;
    std::vector<std::size_t> faces;
};

struct Topology {
    std::vector<EdgeRecord> edges;
    std::vector<std::vector<std::size_t>> faceNeighbors;
    std::vector<Vec3> faceNormals;
    std::vector<std::vector<std::size_t>> vertexGraph;
};

double clamp01(double v) {
    return std::max(0.0, std::min(1.0, v));
}

Vec3 normalize(const Vec3& v) {
    const double len = length(v);
    if (len == 0.0) {
        return {0.0, 0.0, 0.0};
    }
    return v * (1.0 / len);
}

double angleDeg(const Vec3& a, const Vec3& b) {
    const double denom = length(a) * length(b);
    if (denom == 0.0) {
        return 0.0;
    }
    const double c = std::max(-1.0, std::min(1.0, dot(a, b) / denom));
    return std::acos(c) * 180.0 / kPi;
}

Vec3 triangleNormal(const Mesh& mesh, const Triangle& tri) {
    const Vec3& a = mesh.vertices[tri.idx[0]];
    const Vec3& b = mesh.vertices[tri.idx[1]];
    const Vec3& c = mesh.vertices[tri.idx[2]];
    return normalize(cross(b - a, c - a));
}

Topology buildTopology(const Mesh& mesh) {
    Topology t;
    t.faceNeighbors.resize(mesh.triangles.size());
    t.faceNormals.resize(mesh.triangles.size());
    t.vertexGraph.resize(mesh.vertices.size());

    std::unordered_map<EdgeKey, std::size_t, EdgeKeyHash> edgeMap;

    for (std::size_t fi = 0; fi < mesh.triangles.size(); ++fi) {
        const auto& tri = mesh.triangles[fi];
        t.faceNormals[fi] = triangleNormal(mesh, tri);
        for (int e = 0; e < 3; ++e) {
            const std::size_t a = tri.idx[e];
            const std::size_t b = tri.idx[(e + 1) % 3];

            t.vertexGraph[a].push_back(b);
            t.vertexGraph[b].push_back(a);

            EdgeKey key(a, b);
            auto it = edgeMap.find(key);
            if (it == edgeMap.end()) {
                EdgeRecord rec;
                rec.v0 = key.a;
                rec.v1 = key.b;
                rec.faces.push_back(fi);
                edgeMap.emplace(key, t.edges.size());
                t.edges.push_back(rec);
            } else {
                t.edges[it->second].faces.push_back(fi);
            }
        }
    }

    for (auto& nbrs : t.vertexGraph) {
        std::sort(nbrs.begin(), nbrs.end());
        nbrs.erase(std::unique(nbrs.begin(), nbrs.end()), nbrs.end());
    }

    for (const auto& edge : t.edges) {
        if (edge.faces.size() == 2) {
            const std::size_t f0 = edge.faces[0];
            const std::size_t f1 = edge.faces[1];
            t.faceNeighbors[f0].push_back(f1);
            t.faceNeighbors[f1].push_back(f0);
        }
    }

    return t;
}

Vec3 closestPointOnSegment(const Vec3& p, const Vec3& a, const Vec3& b) {
    const Vec3 ab = b - a;
    const double denom = dot(ab, ab);
    if (denom == 0.0) {
        return a;
    }
    const double t = clamp01(dot(p - a, ab) / denom);
    return a + ab * t;
}

Vec3 closestPointOnTriangle(const Vec3& p, const Vec3& a, const Vec3& b, const Vec3& c) {
    const Vec3 ab = b - a;
    const Vec3 ac = c - a;
    const Vec3 ap = p - a;
    const double d1 = dot(ab, ap);
    const double d2 = dot(ac, ap);
    if (d1 <= 0.0 && d2 <= 0.0) return a;

    const Vec3 bp = p - b;
    const double d3 = dot(ab, bp);
    const double d4 = dot(ac, bp);
    if (d3 >= 0.0 && d4 <= d3) return b;

    const double vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
        const double v = d1 / (d1 - d3);
        return a + ab * v;
    }

    const Vec3 cp = p - c;
    const double d5 = dot(ab, cp);
    const double d6 = dot(ac, cp);
    if (d6 >= 0.0 && d5 <= d6) return c;

    const double vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
        const double w = d2 / (d2 - d6);
        return a + ac * w;
    }

    const double va = d3 * d6 - d5 * d4;
    if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
        const Vec3 bc = c - b;
        const double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return b + bc * w;
    }

    const double denom = 1.0 / (va + vb + vc);
    const double v = vb * denom;
    const double w = vc * denom;
    return a + ab * v + ac * w;
}

std::vector<BoundaryLoop> buildBoundaryLoops(const Mesh& mesh, const std::vector<std::pair<std::size_t, std::size_t>>& edges) {
    std::unordered_map<std::size_t, std::vector<std::size_t>> graph;
    for (const auto& e : edges) {
        graph[e.first].push_back(e.second);
        graph[e.second].push_back(e.first);
    }

    std::vector<BoundaryLoop> loops;
    std::unordered_map<std::size_t, bool> visitedHalfEdge;

    auto key = [](std::size_t a, std::size_t b) {
        return (a << 32U) ^ b;
    };

    for (const auto& e : edges) {
        const std::size_t start = e.first;
        const std::size_t next = e.second;
        const std::size_t startKey = key(start, next);
        if (visitedHalfEdge[startKey]) {
            continue;
        }

        BoundaryLoop loop;
        loop.vertices.push_back(start);

        std::size_t prev = start;
        std::size_t curr = next;
        visitedHalfEdge[startKey] = true;

        while (true) {
            loop.vertices.push_back(curr);
            const auto& nbrs = graph[curr];
            if (nbrs.empty()) {
                break;
            }

            std::size_t candidate = nbrs.front();
            if (candidate == prev && nbrs.size() > 1) {
                candidate = nbrs[1];
            }

            const std::size_t k = key(curr, candidate);
            if (visitedHalfEdge[k]) {
                break;
            }
            visitedHalfEdge[k] = true;
            prev = curr;
            curr = candidate;
            if (curr == start) {
                break;
            }
        }

        if (loop.vertices.size() > 2) {
            loops.push_back(loop);
        }
    }

    // classify by projected area on dominant plane
    for (auto& loop : loops) {
        Vec3 mn = mesh.vertices[loop.vertices[0]];
        Vec3 mx = mn;
        for (auto vid : loop.vertices) {
            const Vec3& v = mesh.vertices[vid];
            mn.x = std::min(mn.x, v.x); mn.y = std::min(mn.y, v.y); mn.z = std::min(mn.z, v.z);
            mx.x = std::max(mx.x, v.x); mx.y = std::max(mx.y, v.y); mx.z = std::max(mx.z, v.z);
        }
        const Vec3 ext = mx - mn;
        int dropAxis = 2;
        if (ext.x <= ext.y && ext.x <= ext.z) dropAxis = 0;
        else if (ext.y <= ext.x && ext.y <= ext.z) dropAxis = 1;

        double area2 = 0.0;
        for (std::size_t i = 0; i + 1 < loop.vertices.size(); ++i) {
            const Vec3& a = mesh.vertices[loop.vertices[i]];
            const Vec3& b = mesh.vertices[loop.vertices[i + 1]];
            if (dropAxis == 0) area2 += a.y * b.z - a.z * b.y;
            else if (dropAxis == 1) area2 += a.x * b.z - a.z * b.x;
            else area2 += a.x * b.y - a.y * b.x;
        }
        loop.signedArea2D = 0.5 * area2;
    }

    if (!loops.empty()) {
        std::size_t outerIdx = 0;
        double maxAbsArea = std::abs(loops[0].signedArea2D);
        for (std::size_t i = 1; i < loops.size(); ++i) {
            const double a = std::abs(loops[i].signedArea2D);
            if (a > maxAbsArea) {
                maxAbsArea = a;
                outerIdx = i;
            }
        }
        loops[outerIdx].isOuter = true;
    }

    return loops;
}

double signedDihedralDeg(const Mesh& mesh, const EdgeRecord& edge, const std::vector<Vec3>& normals) {
    if (edge.faces.size() != 2) {
        return 0.0;
    }
    const Vec3& n0 = normals[edge.faces[0]];
    const Vec3& n1 = normals[edge.faces[1]];
    const Vec3 e = normalize(mesh.vertices[edge.v1] - mesh.vertices[edge.v0]);
    const double a = angleDeg(n0, n1);
    const double sign = dot(cross(n0, n1), e) >= 0.0 ? 1.0 : -1.0;
    return a * sign;
}

} // namespace

std::optional<PickResult> MeshAnalysis::pickVertex(const Mesh& mesh, const Vec3& query) {
    if (mesh.vertices.empty()) {
        return std::nullopt;
    }

    PickResult out{0, std::numeric_limits<double>::max()};
    for (std::size_t i = 0; i < mesh.vertices.size(); ++i) {
        const double d = length(mesh.vertices[i] - query);
        if (d < out.distance) {
            out = {i, d};
        }
    }
    return out;
}

std::optional<PickResult> MeshAnalysis::pickEdge(const Mesh& mesh, const Vec3& query) {
    if (mesh.triangles.empty()) {
        return std::nullopt;
    }

    const auto topo = buildTopology(mesh);
    PickResult out{0, std::numeric_limits<double>::max()};

    for (std::size_t i = 0; i < topo.edges.size(); ++i) {
        const auto& e = topo.edges[i];
        const Vec3 p = closestPointOnSegment(query, mesh.vertices[e.v0], mesh.vertices[e.v1]);
        const double d = length(p - query);
        if (d < out.distance) {
            out = {i, d};
        }
    }
    return out;
}

std::optional<PickResult> MeshAnalysis::pickFace(const Mesh& mesh, const Vec3& query) {
    if (mesh.triangles.empty()) {
        return std::nullopt;
    }

    PickResult out{0, std::numeric_limits<double>::max()};
    for (std::size_t i = 0; i < mesh.triangles.size(); ++i) {
        const auto& tri = mesh.triangles[i];
        const Vec3& a = mesh.vertices[tri.idx[0]];
        const Vec3& b = mesh.vertices[tri.idx[1]];
        const Vec3& c = mesh.vertices[tri.idx[2]];
        const Vec3 p = closestPointOnTriangle(query, a, b, c);
        const double d = length(p - query);
        if (d < out.distance) {
            out = {i, d};
        }
    }
    return out;
}

std::vector<std::size_t> MeshAnalysis::geodesicPath(const Mesh& mesh, std::size_t startVertex, std::size_t endVertex) {
    if (startVertex >= mesh.vertices.size() || endVertex >= mesh.vertices.size()) {
        throw std::runtime_error("Invalid vertex id for geodesic path");
    }

    const auto topo = buildTopology(mesh);
    const std::size_t n = mesh.vertices.size();

    std::vector<double> dist(n, std::numeric_limits<double>::infinity());
    std::vector<std::size_t> prev(n, n);

    using Node = std::pair<double, std::size_t>;
    std::priority_queue<Node, std::vector<Node>, std::greater<>> pq;

    dist[startVertex] = 0.0;
    pq.emplace(0.0, startVertex);

    while (!pq.empty()) {
        auto [d, u] = pq.top();
        pq.pop();
        if (d > dist[u]) continue;
        if (u == endVertex) break;

        for (auto v : topo.vertexGraph[u]) {
            const double w = length(mesh.vertices[v] - mesh.vertices[u]);
            if (dist[u] + w < dist[v]) {
                dist[v] = dist[u] + w;
                prev[v] = u;
                pq.emplace(dist[v], v);
            }
        }
    }

    if (!std::isfinite(dist[endVertex])) {
        return {};
    }

    std::vector<std::size_t> path;
    for (std::size_t cur = endVertex; cur != n; cur = prev[cur]) {
        path.push_back(cur);
        if (cur == startVertex) break;
    }
    std::reverse(path.begin(), path.end());
    return path;
}

SegmentationResult MeshAnalysis::segmentByAngle(const Mesh& mesh, double degreesThreshold) {
    const auto topo = buildTopology(mesh);
    SegmentationResult out;
    out.faceRegion.assign(mesh.triangles.size(), -1);

    std::unordered_map<EdgeKey, std::size_t, EdgeKeyHash> eidx;
    for (std::size_t i = 0; i < topo.edges.size(); ++i) {
        eidx.emplace(EdgeKey(topo.edges[i].v0, topo.edges[i].v1), i);
    }

    int rid = 0;
    for (std::size_t f = 0; f < mesh.triangles.size(); ++f) {
        if (out.faceRegion[f] != -1) continue;

        std::queue<std::size_t> q;
        q.push(f);
        out.faceRegion[f] = rid;

        while (!q.empty()) {
            const auto cur = q.front();
            q.pop();

            const auto& tri = mesh.triangles[cur];
            for (int e = 0; e < 3; ++e) {
                EdgeKey key(tri.idx[e], tri.idx[(e + 1) % 3]);
                const auto it = eidx.find(key);
                if (it == eidx.end()) continue;
                const auto& erec = topo.edges[it->second];
                if (erec.faces.size() != 2) continue;

                const std::size_t nb = (erec.faces[0] == cur) ? erec.faces[1] : erec.faces[0];
                const double a = angleDeg(topo.faceNormals[cur], topo.faceNormals[nb]);
                if (a <= degreesThreshold && out.faceRegion[nb] == -1) {
                    out.faceRegion[nb] = rid;
                    q.push(nb);
                }
            }
        }
        ++rid;
    }
    out.regionCount = rid;

    for (const auto& e : topo.edges) {
        if (e.faces.size() != 2) continue;
        if (out.faceRegion[e.faces[0]] != out.faceRegion[e.faces[1]]) {
            out.angleBoundaryEdges.emplace_back(e.v0, e.v1);
        }
    }

    return out;
}

ContourResult MeshAnalysis::extractContoursAndHoles(const Mesh& mesh) {
    const auto topo = buildTopology(mesh);

    ContourResult out;
    for (const auto& e : topo.edges) {
        if (e.faces.size() == 1) {
            out.boundaryEdges.emplace_back(e.v0, e.v1);
        }
    }

    out.loops = buildBoundaryLoops(mesh, out.boundaryEdges);
    for (const auto& l : out.loops) {
        if (l.isOuter) out.outerLoops.push_back(l);
        else out.innerLoops.push_back(l);
    }
    return out;
}

PocketResult MeshAnalysis::detectPockets(const Mesh& mesh, double concavityDegrees) {
    const auto topo = buildTopology(mesh);

    std::vector<std::pair<std::size_t, std::size_t>> concaveEdges;
    for (const auto& e : topo.edges) {
        if (e.faces.size() != 2) continue;
        const double d = signedDihedralDeg(mesh, e, topo.faceNormals);
        if (d < -concavityDegrees) {
            concaveEdges.emplace_back(e.v0, e.v1);
        }
    }

    PocketResult out;
    auto loops = buildBoundaryLoops(mesh, concaveEdges);
    for (auto& loop : loops) {
        if (loop.vertices.size() >= 4) {
            out.pocketLoops.push_back(std::move(loop));
        }
    }
    return out;
}

} // namespace trimesh_cpp_stl

#include "map/geometry/MapSurfaceGeometry.h"

#include "map/geometry/MapWaterGeometry.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <unordered_map>

namespace openbus::map {

MapTerrainMesh prepareMapTerrainMesh(const TerrainGrid& grid, double tileSize,
                                     std::size_t sampleStride) {
    if (grid.intervals == 0 || grid.intervals > 1024 || !std::isfinite(tileSize) ||
        tileSize <= 0.0 || tileSize > std::numeric_limits<float>::max() || sampleStride == 0 ||
        sampleStride > grid.intervals) {
        throw std::invalid_argument("Invalid terrain grid intervals or tile size");
    }
    const std::size_t side = grid.intervals + 1;
    if (grid.heights.size() != side * side ||
        !std::all_of(grid.heights.begin(), grid.heights.end(),
                     [](float height) { return std::isfinite(height); })) {
        throw std::invalid_argument("Terrain heights do not match the grid or are non-finite");
    }
    MapTerrainMesh mesh;
    const double step = tileSize / grid.intervals;
    std::vector<std::size_t> samples;
    for (std::size_t coordinate = 0; coordinate < grid.intervals; coordinate += sampleStride) {
        samples.push_back(coordinate);
    }
    if (samples.back() != grid.intervals) {
        samples.push_back(grid.intervals);
    }
    const std::size_t meshSide = samples.size();
    mesh.vertices.reserve(meshSide * meshSide + 4 * grid.intervals);
    std::unordered_map<std::size_t, std::uint32_t> sourceVertexIndices;
    sourceVertexIndices.reserve(meshSide * meshSide + 4 * grid.intervals);
    const auto appendSourceVertex = [&](std::size_t row, std::size_t column) {
        const std::size_t sourceIndex = row * side + column;
        const auto found = sourceVertexIndices.find(sourceIndex);
        if (found != sourceVertexIndices.end()) {
            return found->second;
        }
        if (mesh.vertices.size() >= std::numeric_limits<std::uint32_t>::max()) {
            throw std::length_error("Terrain mesh exceeds the indexed geometry limit");
        }
        const auto meshIndex = static_cast<std::uint32_t>(mesh.vertices.size());
        mesh.vertices.push_back({static_cast<float>(column * step), static_cast<float>(row * step),
                                 grid.heights[sourceIndex], static_cast<float>(column),
                                 static_cast<float>(row), 0.0F, 0.0F, 0.0F, 1.0F});
        sourceVertexIndices.emplace(sourceIndex, meshIndex);
        return meshIndex;
    };
    for (const std::size_t row : samples) {
        for (const std::size_t column : samples) {
            appendSourceVertex(row, column);
        }
    }
    if (sampleStride > 1) {
        for (std::size_t coordinate = 0; coordinate <= grid.intervals; ++coordinate) {
            appendSourceVertex(0, coordinate);
            appendSourceVertex(grid.intervals, coordinate);
        }
        for (std::size_t coordinate = 1; coordinate < grid.intervals; ++coordinate) {
            appendSourceVertex(coordinate, 0);
            appendSourceVertex(coordinate, grid.intervals);
        }
    }
    mesh.indices.reserve((meshSide - 1) * (meshSide - 1) * 6 + 12 * grid.intervals + 12 * meshSide);
    for (std::size_t row = 0; row + 1 < meshSide; ++row) {
        for (std::size_t column = 0; column + 1 < meshSide; ++column) {
            const std::size_t rowStart = samples[row];
            const std::size_t rowEnd = samples[row + 1];
            const std::size_t columnStart = samples[column];
            const std::size_t columnEnd = samples[column + 1];
            const bool touchesBoundary = rowStart == 0 || rowEnd == grid.intervals ||
                                         columnStart == 0 || columnEnd == grid.intervals;
            if (sampleStride == 1 || !touchesBoundary) {
                const auto topLeft = sourceVertexIndices.at(rowStart * side + columnStart);
                const auto topRight = sourceVertexIndices.at(rowStart * side + columnEnd);
                const auto bottomRight = sourceVertexIndices.at(rowEnd * side + columnEnd);
                const auto bottomLeft = sourceVertexIndices.at(rowEnd * side + columnStart);
                mesh.indices.insert(mesh.indices.end(), {topLeft, bottomRight, topRight, topLeft,
                                                         bottomLeft, bottomRight});
                continue;
            }

            std::vector<std::uint32_t> boundary;
            boundary.reserve(4 + 2 * sampleStride);
            const auto addBoundaryVertex = [&](std::size_t sourceRow, std::size_t sourceColumn) {
                boundary.push_back(sourceVertexIndices.at(sourceRow * side + sourceColumn));
            };
            if (columnStart == 0) {
                for (std::size_t sourceRow = rowStart; sourceRow < rowEnd; ++sourceRow) {
                    addBoundaryVertex(sourceRow, columnStart);
                }
            } else {
                addBoundaryVertex(rowStart, columnStart);
            }
            if (rowEnd == grid.intervals) {
                for (std::size_t sourceColumn = columnStart; sourceColumn < columnEnd;
                     ++sourceColumn) {
                    addBoundaryVertex(rowEnd, sourceColumn);
                }
            } else {
                addBoundaryVertex(rowEnd, columnStart);
            }
            if (columnEnd == grid.intervals) {
                for (std::size_t sourceRow = rowEnd; sourceRow > rowStart; --sourceRow) {
                    addBoundaryVertex(sourceRow, columnEnd);
                }
            } else {
                addBoundaryVertex(rowEnd, columnEnd);
            }
            if (rowStart == 0) {
                for (std::size_t sourceColumn = columnEnd; sourceColumn > columnStart;
                     --sourceColumn) {
                    addBoundaryVertex(rowStart, sourceColumn);
                }
            } else {
                addBoundaryVertex(rowStart, columnEnd);
            }

            if (mesh.vertices.size() >= std::numeric_limits<std::uint32_t>::max()) {
                throw std::length_error("Terrain mesh exceeds the indexed geometry limit");
            }
            const auto center = static_cast<std::uint32_t>(mesh.vertices.size());
            const double centerHeight =
                (static_cast<double>(grid.heights[rowStart * side + columnStart]) +
                 grid.heights[rowStart * side + columnEnd] +
                 grid.heights[rowEnd * side + columnStart] +
                 grid.heights[rowEnd * side + columnEnd]) *
                0.25;
            mesh.vertices.push_back({static_cast<float>((columnStart + columnEnd) * step * 0.5),
                                     static_cast<float>((rowStart + rowEnd) * step * 0.5),
                                     static_cast<float>(centerHeight),
                                     static_cast<float>(columnStart + columnEnd) * 0.5F,
                                     static_cast<float>(rowStart + rowEnd) * 0.5F, 0.0F, 0.0F, 0.0F,
                                     1.0F});
            for (std::size_t index = 0; index < boundary.size(); ++index) {
                mesh.indices.insert(mesh.indices.end(), {center, boundary[index],
                                                         boundary[(index + 1) % boundary.size()]});
            }
        }
    }
    const auto [minimum, maximum] = std::minmax_element(grid.heights.begin(), grid.heights.end());
    mesh.minimumHeight = *minimum;
    mesh.maximumHeight = *maximum;
    return mesh;
}

MapWaterMesh prepareMapWaterMesh(const WaterData& water, int tileX, int tileY, double tileSize) {
    if (!std::isfinite(tileSize) || tileSize <= 0.0 ||
        tileSize > std::numeric_limits<float>::max()) {
        throw std::invalid_argument("Water tile size must be finite and positive");
    }
    if (water.surfaces.size() > std::numeric_limits<std::uint32_t>::max() / 4 ||
        water.surfaces.size() > std::numeric_limits<std::size_t>::max() / 6) {
        throw std::length_error("Water mesh exceeds the indexed geometry limit");
    }
    MapWaterMesh mesh;
    mesh.vertices.reserve(water.surfaces.size() * 4);
    mesh.indices.reserve(water.surfaces.size() * 6);
    double minimumHeight = std::numeric_limits<double>::infinity();
    double maximumHeight = -std::numeric_limits<double>::infinity();
    double heightSum = 0.0;
    const double originX = static_cast<double>(tileX) * tileSize;
    const double originY = static_cast<double>(tileY) * tileSize;
    for (const WaterSurface& surface : water.surfaces) {
        if (!std::all_of(surface.heights.begin(), surface.heights.end(),
                         [](float height) { return std::isfinite(height); })) {
            throw std::invalid_argument("Water heights must be finite");
        }
        const auto corners = buildMapWaterSurfaceVertices(tileX, tileY, surface, tileSize);
        const auto base = static_cast<std::uint32_t>(mesh.vertices.size());
        for (std::size_t corner = 0; corner < corners.size(); ++corner) {
            const MapWaterVertex& vertex = corners[corner];
            mesh.vertices.push_back(
                {static_cast<float>(vertex.x - originX), static_cast<float>(vertex.y - originY),
                 static_cast<float>(vertex.z), corner == 1 || corner == 2 ? 1.0F : 0.0F,
                 corner >= 2 ? 1.0F : 0.0F, 0.0F, 0.0F, 0.0F, 1.0F});
            minimumHeight = std::min(minimumHeight, vertex.z);
            maximumHeight = std::max(maximumHeight, vertex.z);
            heightSum += vertex.z;
        }
        mesh.indices.insert(mesh.indices.end(),
                            {base, base + 1, base + 2, base, base + 2, base + 3});
    }
    if (!mesh.vertices.empty()) {
        mesh.minimumHeight = minimumHeight;
        mesh.maximumHeight = maximumHeight;
        mesh.meanHeight = heightSum / static_cast<double>(mesh.vertices.size());
    }
    return mesh;
}

} // namespace openbus::map

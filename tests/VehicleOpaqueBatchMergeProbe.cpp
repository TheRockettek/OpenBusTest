#include "app/vehicle/VehicleOpaqueBatchMerge.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <utility>
#include <vector>

namespace {
using Batch = Vehicle::Batch;
using openbus::app::vehicle::canMergeOpaqueBatches;

void appendLinear(std::vector<Batch>& batches, Batch batch) {
    const auto found = std::find_if(batches.begin(), batches.end(), [&](const Batch& existing) {
        return canMergeOpaqueBatches(existing, batch);
    });
    if (found != batches.end()) {
        found->vertices.insert(found->vertices.end(), batch.vertices.begin(), batch.vertices.end());
        found->vertexCount = found->vertices.size();
    } else {
        batches.push_back(std::move(batch));
    }
}

Batch makeBatch(int index) {
    Batch batch;
    batch.textureName = "body";
    batch.textureRoot = "model";
    batch.color = {static_cast<double>(index % 113), 0.0, 0.5};
    batch.specularColor = {0.0, 0.0, 0.0};
    batch.lightmap.name = index % 7 == 0 ? "night" : "";
    if (index % 19 == 0) {
        batch.alphaMode = 2;
    }
    if (index % 23 == 0) {
        batch.noZwrite = true;
    }
    if (index % 29 == 0) {
        batch.noZcheck = true;
    }
    if (index % 31 == 0) {
        batch.textureChanges.emplace_back();
    }
    Vehicle::Vertex vertex{};
    vertex.x = static_cast<float>(index);
    batch.vertices = std::vector<Vehicle::Vertex>{vertex};
    batch.vertexCount = 1;
    return batch;
}

bool sameBatch(const Batch& first, const Batch& second) {
    if (first.alphaMode != second.alphaMode || first.noZwrite != second.noZwrite ||
        first.noZcheck != second.noZcheck || first.textureName != second.textureName ||
        first.textureRoot != second.textureRoot || first.color != second.color ||
        first.lightmap.name != second.lightmap.name ||
        first.textureChanges.size() != second.textureChanges.size() ||
        first.vertexCount != second.vertexCount ||
        first.vertices.size() != second.vertices.size()) {
        return false;
    }
    for (std::size_t i = 0; i < first.vertices.size(); ++i) {
        if (first.vertices[i].x != second.vertices[i].x) {
            return false;
        }
    }
    return true;
}

bool checkKnownOrder() {
    const auto simple = [](int id) {
        Batch batch = makeBatch(id);
        batch.color = {0.0, 0.0, 0.5};
        batch.alphaMode = 0;
        batch.noZwrite = false;
        batch.noZcheck = false;
        batch.lightmap.name.clear();
        batch.textureChanges.clear();
        return batch;
    };
    std::vector<Batch> batches;
    batches.push_back(simple(1));
    openbus::app::vehicle::VehicleOpaqueBatchIndex index(batches);
    auto transparent = simple(2);
    transparent.alphaMode = 2;
    index.append(std::move(transparent));
    index.append(simple(3));
    auto differentLight = simple(4);
    differentLight.lightmap.name = "different";
    index.append(std::move(differentLight));
    differentLight = simple(5);
    differentLight.lightmap.name = "different";
    index.append(std::move(differentLight));
    auto noDepth = simple(6);
    noDepth.noZcheck = true;
    index.append(std::move(noDepth));
    auto switched = simple(7);
    switched.textureChanges.emplace_back();
    index.append(std::move(switched));
    auto negativeZero = simple(8);
    negativeZero.color[0] = -0.0;
    index.append(std::move(negativeZero));
    auto differentPath = simple(9);
    differentPath.texturePath = "different.png";
    index.append(std::move(differentPath));
    auto notFinite = simple(10);
    notFinite.color[0] = std::numeric_limits<double>::quiet_NaN();
    index.append(std::move(notFinite));
    notFinite = simple(11);
    notFinite.color[0] = std::numeric_limits<double>::quiet_NaN();
    index.append(std::move(notFinite));

    return batches.size() == 8 && batches[0].vertices.size() == 3 &&
           batches[0].vertices[0].x == 1 && batches[0].vertices[1].x == 3 &&
           batches[0].vertices[2].x == 8 && batches[0].vertexCount == 3 &&
           batches[1].alphaMode == 2 && batches[1].vertices[0].x == 2 &&
           batches[2].lightmap.name == "different" && batches[2].vertices.size() == 2 &&
           batches[2].vertices[0].x == 4 && batches[2].vertices[1].x == 5 && batches[3].noZcheck &&
           batches[3].vertices[0].x == 6 && batches[4].textureChanges.size() == 1 &&
           batches[4].vertices[0].x == 7 && batches[5].texturePath == "different.png" &&
           batches[5].vertices[0].x == 9 && std::isnan(batches[6].color[0]) &&
           batches[6].vertices[0].x == 10 && std::isnan(batches[7].color[0]) &&
           batches[7].vertices[0].x == 11;
}
} // namespace

int main() {
    if (!checkKnownOrder()) {
        std::cerr << "known vehicle batch compatibility or ordering changed\n";
        return 1;
    }
    std::vector<Batch> linear;
    std::vector<Batch> indexed;
    openbus::app::vehicle::VehicleOpaqueBatchIndex index(indexed);
    for (int i = 0; i < 2500; ++i) {
        Batch first = makeBatch(i);
        Batch second = makeBatch(i);
        if (i % 5 == 0) {
            first.color[1] = -0.0;
            second.color[1] = -0.0;
        }
        appendLinear(linear, std::move(first));
        index.append(std::move(second));
    }
    if (linear.size() != indexed.size() ||
        !std::equal(linear.begin(), linear.end(), indexed.begin(), sameBatch)) {
        std::cerr << "indexed vehicle batch merge changed ordering or contents\n";
        return 1;
    }
    return 0;
}

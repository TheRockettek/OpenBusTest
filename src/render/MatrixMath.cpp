#include "render/MatrixMath.h"

#include "config/ModelConfigTypes.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace openbus::rendering {

namespace {

std::array<double, 3> applyMeshAxis(const std::array<double, 3>& renderAxis,
                                    const std::array<double, 9>& meshRotation) {
    const std::array<double, 3> sourceAxis = {-renderAxis[1], renderAxis[0], renderAxis[2]};
    const std::array<double, 3> rotatedSourceAxis = {
        meshRotation[0] * sourceAxis[0] + meshRotation[3] * sourceAxis[1] +
            meshRotation[6] * sourceAxis[2],
        meshRotation[1] * sourceAxis[0] + meshRotation[4] * sourceAxis[1] +
            meshRotation[7] * sourceAxis[2],
        meshRotation[2] * sourceAxis[0] + meshRotation[5] * sourceAxis[1] +
            meshRotation[8] * sourceAxis[2]};
    return {rotatedSourceAxis[1], -rotatedSourceAxis[0], rotatedSourceAxis[2]};
}

} // namespace

Matrix4 identityMatrix() {
    return {1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0};
}

Matrix4 multiplyMatrix4(const Matrix4& left, const Matrix4& right) {
    Matrix4 result = {};
    for (int column = 0; column < 4; ++column) {
        for (int row = 0; row < 4; ++row) {
            for (int inner = 0; inner < 4; ++inner) {
                result[row + column * 4] += left[row + inner * 4] * right[inner + column * 4];
            }
        }
    }
    return result;
}

Matrix4 deviceNdcDepthTransform(const Matrix4& clipFromWorld, double minimumNdcZ) {
    if (!std::isfinite(minimumNdcZ)) {
        throw std::invalid_argument("Device NDC minimum depth must be finite");
    }

    Matrix4 result = clipFromWorld;
    const double zScale = (1.0 - minimumNdcZ) * 0.5;
    const double zBias = (1.0 + minimumNdcZ) * 0.5;
    for (std::size_t column = 0; column < 4; ++column) {
        const std::size_t zIndex = column * 4 + 2;
        const std::size_t wIndex = column * 4 + 3;
        result[zIndex] =
            clipFromWorld[zIndex] * zScale + clipFromWorld[wIndex] * zBias;
        if (!std::isfinite(result[zIndex])) {
            throw std::invalid_argument("Device NDC depth transform overflowed");
        }
    }
    return result;
}

std::array<double, 4> transformPoint(const Matrix4& matrix, const std::array<double, 4>& point) {
    std::array<double, 4> result = {};
    for (int row = 0; row < 4; ++row) {
        for (int column = 0; column < 4; ++column) {
            result[row] += matrix[row + column * 4] * point[column];
        }
    }
    return result;
}

double maximumLinearTransformScale(const Matrix4& matrix) {
    const std::array<std::array<double, 3>, 3> columns = {{
        {matrix[0], matrix[1], matrix[2]},
        {matrix[4], matrix[5], matrix[6]},
        {matrix[8], matrix[9], matrix[10]},
    }};
    double maximumGramRowSum = 0.0;
    for (const auto& column : columns) {
        double rowSum = 0.0;
        for (const auto& otherColumn : columns) {
            const double dot = column[0] * otherColumn[0] + column[1] * otherColumn[1] +
                               column[2] * otherColumn[2];
            rowSum += std::abs(dot);
        }
        maximumGramRowSum = (std::max)(maximumGramRowSum, rowSum);
    }
    return std::sqrt(maximumGramRowSum);
}

namespace {

ViewFrustum extractViewFrustum(const Matrix4& projection,
                               const std::array<std::array<double, 4>, 6>& planeSigns) {
    ViewFrustum frustum;
    for (std::size_t plane = 0; plane < planeSigns.size(); ++plane) {
        double lengthSquared = 0.0;
        for (int column = 0; column < 4; ++column) {
            double coefficient = 0.0;
            for (int row = 0; row < 4; ++row) {
                coefficient += planeSigns[plane][row] * projection[row + column * 4];
            }
            frustum.planes[plane][column] = coefficient;
            if (column < 3) {
                lengthSquared += coefficient * coefficient;
            }
        }
        frustum.planeLengths[plane] = std::sqrt(lengthSquared);
    }
    return frustum;
}

} // namespace

ViewFrustum buildViewFrustum(const Matrix4& projection) {
    constexpr std::array<std::array<double, 4>, 6> planeSigns = {{{1.0, 0.0, 0.0, 1.0},
                                                                  {-1.0, 0.0, 0.0, 1.0},
                                                                  {0.0, 1.0, 0.0, 1.0},
                                                                  {0.0, -1.0, 0.0, 1.0},
                                                                  {0.0, 0.0, 1.0, 1.0},
                                                                  {0.0, 0.0, -1.0, 1.0}}};
    return extractViewFrustum(projection, planeSigns);
}

ViewFrustum buildReversedZViewFrustum(const Matrix4& projection) {
    constexpr std::array<std::array<double, 4>, 6> planeSigns = {{{1.0, 0.0, 0.0, 1.0},
                                                                  {-1.0, 0.0, 0.0, 1.0},
                                                                  {0.0, 1.0, 0.0, 1.0},
                                                                  {0.0, -1.0, 0.0, 1.0},
                                                                  {0.0, 0.0, -1.0, 1.0},
                                                                  {0.0, 0.0, 1.0, 0.0}}};
    return extractViewFrustum(projection, planeSigns);
}

bool sphereOutsideFrustum(const ViewFrustum& frustum, const std::array<double, 4>& eye,
                          double radius) {
    for (std::size_t plane = 0; plane < frustum.planes.size(); ++plane) {
        const double planeDistance = frustum.planes[plane][0] * eye[0] +
                                     frustum.planes[plane][1] * eye[1] +
                                     frustum.planes[plane][2] * eye[2] + frustum.planes[plane][3];
        if (planeDistance < -radius * frustum.planeLengths[plane]) {
            return true;
        }
    }
    return false;
}

bool sphereBelowMinimumViewportFraction(const Matrix4& modelView, const Matrix4& projection,
                                        const std::array<double, 3>& center, double radius,
                                        double minimumFraction) {
    if (!std::isfinite(minimumFraction) || minimumFraction <= 0.0 || !std::isfinite(radius) ||
        radius <= 0.0) {
        return false;
    }

    const double eyeDepth = -(modelView[2] * center[0] + modelView[6] * center[1] +
                              modelView[10] * center[2] + modelView[14]);
    const double verticalProjectionScale = std::abs(projection[5]);
    if (!std::isfinite(eyeDepth) || !std::isfinite(verticalProjectionScale) ||
        verticalProjectionScale <= 0.0 || eyeDepth <= radius) {
        return false;
    }

    const double projectedFraction = verticalProjectionScale * radius / (eyeDepth - radius);
    return std::isfinite(projectedFraction) && projectedFraction < minimumFraction;
}

double projectedSizeFadeStart(double minimumFraction) {
    return std::isfinite(minimumFraction) && minimumFraction > 0.0 ? minimumFraction * 0.5
                                                                   : minimumFraction;
}

double projectedSizeFadeAlpha(const Matrix4& modelView, const Matrix4& projection,
                              const std::array<double, 3>& center, double radius,
                              double minimumFraction) {
    if (!std::isfinite(minimumFraction) || minimumFraction <= 0.0 || !std::isfinite(radius) ||
        radius <= 0.0) {
        return 1.0;
    }

    const double eyeDepth = -(modelView[2] * center[0] + modelView[6] * center[1] +
                              modelView[10] * center[2] + modelView[14]);
    const double verticalProjectionScale = std::abs(projection[5]);
    if (!std::isfinite(eyeDepth) || !std::isfinite(verticalProjectionScale) ||
        verticalProjectionScale <= 0.0 || eyeDepth <= radius) {
        return 1.0;
    }
    const double projectedFraction = verticalProjectionScale * radius / (eyeDepth - radius);
    if (!std::isfinite(projectedFraction)) {
        return 1.0;
    }

    const double fadeStart = projectedSizeFadeStart(minimumFraction);
    const double progress =
        std::clamp((projectedFraction - fadeStart) / (minimumFraction - fadeStart), 0.0, 1.0);
    return progress * progress * (3.0 - 2.0 * progress);
}

bool boxFullyBeyondNearPlane(const ViewFrustum& frustum, const Matrix4& modelView,
                             const std::array<double, 3>& center, double halfExtent) {
    if (!std::isfinite(halfExtent) || halfExtent <= 0.0) {
        return false;
    }
    const auto eye = transformPoint(modelView, {center[0], center[1], center[2], 1.0});
    const auto& plane = frustum.planes[4];
    const double distance = plane[0] * eye[0] + plane[1] * eye[1] + plane[2] * eye[2] + plane[3];
    double support = 0.0;
    for (std::size_t column = 0; column < 3; ++column) {
        support +=
            std::abs(plane[0] * modelView[column * 4] + plane[1] * modelView[column * 4 + 1] +
                     plane[2] * modelView[column * 4 + 2]);
    }
    support *= halfExtent;
    return std::isfinite(distance) && std::isfinite(support) && frustum.planeLengths[4] > 0.0 &&
           distance > support;
}

Matrix4 translationMatrix(const std::array<double, 3>& value) {
    Matrix4 result = identityMatrix();
    result[12] = value[0];
    result[13] = value[1];
    result[14] = value[2];
    return result;
}

Matrix4 poseMatrix(const BodyPose& pose) {
    return {pose.rotation[0], pose.rotation[3], pose.rotation[6], 0.0,
            pose.rotation[1], pose.rotation[4], pose.rotation[7], 0.0,
            pose.rotation[2], pose.rotation[5], pose.rotation[8], 0.0,
            pose.position[0], pose.position[1], pose.position[2], 1.0};
}

Matrix4 makeOdeWheelAnimationTransform(const BodyPose& chassis, const BodyPose& wheel,
                                       const std::array<double, 3>& modelCenter,
                                       double modelOffsetZ) {
    Matrix4 relative = identityMatrix();
    const std::array<double, 3> delta = {wheel.position[0] - chassis.position[0],
                                         wheel.position[1] - chassis.position[1],
                                         wheel.position[2] - chassis.position[2]};
    for (int row = 0; row < 3; ++row) {
        const double odeLocalPosition = chassis.rotation[row] * delta[0] +
                                        chassis.rotation[3 + row] * delta[1] +
                                        chassis.rotation[6 + row] * delta[2];
        const double modelLocalPosition = modelCenter[row] + (row == 2 ? modelOffsetZ : 0.0);
        relative[12 + row] = odeLocalPosition - modelLocalPosition;
        for (int column = 0; column < 3; ++column) {
            relative[column * 4 + row] = chassis.rotation[row] * wheel.rotation[column] +
                                         chassis.rotation[3 + row] * wheel.rotation[3 + column] +
                                         chassis.rotation[6 + row] * wheel.rotation[6 + column];
        }
    }
    Matrix4 base = identityMatrix();
    base[5] = 0.0;
    base[6] = -1.0;
    base[9] = 1.0;
    base[10] = 0.0;
    Matrix4 inverseBase = identityMatrix();
    static_cast<void>(invertAffineMatrix(base, inverseBase));
    relative = multiplyMatrix4(relative, inverseBase);
    const Matrix4 toOrigin = translationMatrix({-modelCenter[0], -modelCenter[1], -modelCenter[2]});
    const Matrix4 fromOrigin = translationMatrix({modelCenter[0], modelCenter[1], modelCenter[2]});
    return multiplyMatrix4(fromOrigin, multiplyMatrix4(relative, toOrigin));
}

Matrix4 rotationMatrix(double angleDegrees, double x, double y, double z) {
    const double length = std::sqrt(x * x + y * y + z * z);
    if (length <= 1.0e-12) {
        return identityMatrix();
    }
    x /= length;
    y /= length;
    z /= length;
    const double angle = angleDegrees * 3.141592653589793 / 180.0;
    const double cosine = std::cos(angle);
    const double sine = std::sin(angle);
    const double inverseCosine = 1.0 - cosine;
    return {cosine + x * x * inverseCosine,
            y * x * inverseCosine + z * sine,
            z * x * inverseCosine - y * sine,
            0.0,
            x * y * inverseCosine - z * sine,
            cosine + y * y * inverseCosine,
            z * y * inverseCosine + x * sine,
            0.0,
            x * z * inverseCosine + y * sine,
            y * z * inverseCosine - x * sine,
            cosine + z * z * inverseCosine,
            0.0,
            0.0,
            0.0,
            0.0,
            1.0};
}

bool invertAffineMatrix(const Matrix4& matrix, Matrix4& inverse) {
    const double a = matrix[0];
    const double b = matrix[4];
    const double c = matrix[8];
    const double d = matrix[1];
    const double e = matrix[5];
    const double f = matrix[9];
    const double g = matrix[2];
    const double h = matrix[6];
    const double i = matrix[10];
    const double determinant = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
    if (std::abs(determinant) <= 1.0e-12) {
        inverse = identityMatrix();
        return false;
    }
    const double scale = 1.0 / determinant;
    inverse = identityMatrix();
    inverse[0] = (e * i - f * h) * scale;
    inverse[4] = (c * h - b * i) * scale;
    inverse[8] = (b * f - c * e) * scale;
    inverse[1] = (f * g - d * i) * scale;
    inverse[5] = (a * i - c * g) * scale;
    inverse[9] = (c * d - a * f) * scale;
    inverse[2] = (d * h - e * g) * scale;
    inverse[6] = (b * g - a * h) * scale;
    inverse[10] = (a * e - b * d) * scale;
    inverse[12] = -(inverse[0] * matrix[12] + inverse[4] * matrix[13] + inverse[8] * matrix[14]);
    inverse[13] = -(inverse[1] * matrix[12] + inverse[5] * matrix[13] + inverse[9] * matrix[14]);
    inverse[14] = -(inverse[2] * matrix[12] + inverse[6] * matrix[13] + inverse[10] * matrix[14]);
    return true;
}

Matrix4 makeMeshTransform(const std::array<double, 9>& meshRotation,
                          const std::array<double, 3>& origin) {
    Matrix4 result = identityMatrix();
    const std::array<std::array<double, 3>, 3> axes = {std::array<double, 3>{1.0, 0.0, 0.0},
                                                       std::array<double, 3>{0.0, 1.0, 0.0},
                                                       std::array<double, 3>{0.0, 0.0, 1.0}};
    for (int column = 0; column < 3; ++column) {
        const std::array<double, 3> transformed = applyMeshAxis(axes[column], meshRotation);
        result[column * 4] = transformed[0];
        result[column * 4 + 1] = transformed[1];
        result[column * 4 + 2] = transformed[2];
    }
    result[12] = origin[0];
    result[13] = origin[1];
    result[14] = origin[2];
    return result;
}

Matrix4 modelAnimationOriginMatrix(const ModelAnimation& animation) {
    Matrix4 origin = identityMatrix();
    for (const ModelAnimationOrigin& operation : animation.originOperations) {
        Matrix4 operationMatrix = identityMatrix();
        switch (operation.type) {
        case ModelAnimationOriginType::Translation:
            operationMatrix = translationMatrix(operation.value);
            break;
        case ModelAnimationOriginType::RotationX:
            // Model X maps to render -Y; OpenOMSI's negative rotation becomes positive about +Y.
            operationMatrix = rotationMatrix(operation.value[0], 0.0, 1.0, 0.0);
            break;
        case ModelAnimationOriginType::RotationY:
            // Model Y maps to render +X.
            operationMatrix = rotationMatrix(-operation.value[0], 1.0, 0.0, 0.0);
            break;
        case ModelAnimationOriginType::RotationZ:
            // Model Z maps directly to render +Z.
            operationMatrix = rotationMatrix(-operation.value[0], 0.0, 0.0, 1.0);
            break;
        case ModelAnimationOriginType::FromMesh:
            if (animation.hasMeshTransform) {
                operationMatrix = animation.meshTransform;
            }
            break;
        }
        origin = multiplyMatrix4(origin, operationMatrix);
    }
    if (animation.originOperations.empty() && animation.hasOrigin) {
        origin = translationMatrix(animation.origin);
    }
    return origin;
}

Matrix4 modelAnimationTransform(const ModelAnimation& animation, double amount) {
    const Matrix4 origin = modelAnimationOriginMatrix(animation);
    Matrix4 inverseOrigin = identityMatrix();
    static_cast<void>(invertAffineMatrix(origin, inverseOrigin));
    // Both animation types use model X, which maps to render -Y.
    const Matrix4 local = animation.type == "anim_rot"     ? rotationMatrix(amount, 0.0, 1.0, 0.0)
                          : animation.type == "anim_trans" ? translationMatrix({0.0, -amount, 0.0})
                                                           : identityMatrix();
    return multiplyMatrix4(multiplyMatrix4(origin, local), inverseOrigin);
}

ModelAnimationTransformBuilder::ModelAnimationTransformBuilder() : matrix_(identityMatrix()) {}

void ModelAnimationTransformBuilder::append(const ModelAnimation& animation, double amount) {
    matrix_ = multiplyMatrix4(modelAnimationTransform(animation, amount), matrix_);
}

const Matrix4& ModelAnimationTransformBuilder::matrix() const noexcept {
    return matrix_;
}

} // namespace openbus::rendering

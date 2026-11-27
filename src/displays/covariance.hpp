#pragma once

// Covariance ellipsoids: a 3x3 covariance's principal axes, for Scene::ellipsoid.

#include "scene.hpp"

#include <Eigen/Eigenvalues>

namespace toolkit_gui {

struct Ellipsoid
{
    Eigen::Matrix3f axes = Eigen::Matrix3f::Identity(); // columns: principal directions
    Vec3 diameter = Vec3::Zero(); // 2 k σ along them
};

// None for a covariance that is not finite or not positive semi-definite.
inline std::optional<Ellipsoid> ellipsoid(const Eigen::Matrix3d& covariance, double sigmas)
{
    if (!covariance.allFinite()) {
        return std::nullopt;
    }
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(0.5 * (covariance + covariance.transpose()));
    if (eig.info() != Eigen::Success || eig.eigenvalues().minCoeff() < 0.0) {
        return std::nullopt;
    }
    Ellipsoid e;
    e.axes = eig.eigenvectors().cast<float>();
    if (e.axes.determinant() < 0.0f) {
        e.axes.col(2) *= -1.0f; // a rotation
    }
    e.diameter = (2.0 * sigmas * eig.eigenvalues().cwiseSqrt()).cast<float>();
    return e;
}

} // namespace toolkit_gui

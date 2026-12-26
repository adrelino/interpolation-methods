/**
 * This file is part of https://github.com/adrelino/interpolation-methods
 *
 * Copyright (c) 2018 Adrian Haarbach <mail@adrian-haarbach.de>
 *
 * For the full copyright and license information, please view the LICENSE
 * file that was distributed with this source code.
 */
#ifndef INTERPOL_B_SPLINE_HPP
#define INTERPOL_B_SPLINE_HPP

#include <Eigen/Dense>

namespace interpol {

namespace b_spline {

//important: do not use c++11 auto with Eigen expressions: https://eigen.tuxfamily.org/dox/TopicPitfalls.html

/**
 * Basis form
 */
const Eigen::Matrix4d C_basis = (Eigen::Matrix4d() << \
        -1/6.0,  3/6.0, -3/6.0, 1/6.0,
        3/6.0, -6/6.0,  3/6.0, 0/6.0,
        -3/6.0,  0/6.0,  3/6.0, 0/6.0,
        1/6.0,  4/6.0,  1/6.0, 0/6.0).finished();

template<typename T>
inline Eigen::Matrix<T, 1, 4> spline_B_basis(double u) {
    alignas(32) static constexpr double k0[4] = {-1.0 / 6.0,  3.0 / 6.0, -3.0 / 6.0, 1.0 / 6.0};
    alignas(32) static constexpr double k1[4] = { 3.0 / 6.0, -6.0 / 6.0,  3.0 / 6.0, 0.0};
    alignas(32) static constexpr double k2[4] = {-3.0 / 6.0,  0.0,        3.0 / 6.0, 0.0};
    alignas(32) static constexpr double k3[4] = { 1.0 / 6.0,  4.0 / 6.0,  1.0 / 6.0, 0.0};
    const Eigen::Map<const Eigen::RowVector4d, Eigen::Aligned32> r0(k0), r1(k1), r2(k2), r3(k3);
    const double u2 = u * u;
    return ((r3 + u * r2) + u2 * (r1 + u * r0)).cast<T>();
}

template<typename T>
inline Eigen::Matrix<T, 1, 4> spline_B_basis_dot(double u) {
    alignas(32) static constexpr double k0[4] = {-3.0 / 6.0,  9.0 / 6.0, -9.0 / 6.0, 3.0 / 6.0};
    alignas(32) static constexpr double k1[4] = { 6.0 / 6.0, -12.0 / 6.0, 6.0 / 6.0, 0.0};
    alignas(32) static constexpr double k2[4] = {-3.0 / 6.0,  0.0,        3.0 / 6.0, 0.0};
    const Eigen::Map<const Eigen::RowVector4d, Eigen::Aligned32> d0(k0), d1(k1), d2(k2);
    return (d2 + u * (d1 + u * d0)).cast<T>();
}

template<typename T>
inline Eigen::Matrix<T, 1, 4> spline_B_basis_dotdot(double u) {
    alignas(32) static constexpr double k0[4] = {-1.0,  3.0, -3.0, 1.0};
    alignas(32) static constexpr double k1[4] = { 1.0, -2.0,  1.0, 0.0};
    const Eigen::Map<const Eigen::RowVector4d, Eigen::Aligned32> dd0(k0), dd1(k1);
    return (dd1 + u * dd0).cast<T>();
}


/**
 * Cumulative form
 */
const Eigen::Matrix4d C_cumul = (Eigen::Matrix4d() << \
        6.0 / 6.0 , 0.0       , 0.0        , 0.0        ,
        5.0 / 6.0 , 3.0 / 6.0 , -3.0 / 6.0 , 1.0 / 6.0  ,
        1.0 / 6.0 , 3.0 / 6.0 , 3.0 / 6.0  , -2.0 / 6.0 ,
        0.0       , 0.0       , 0.0        ,  1.0 / 6.0).finished();

template<typename T>
inline Eigen::Matrix<T, 4, 1> spline_B(double u) {
    alignas(32) static constexpr double k0[4] = {1.0, 5.0 / 6.0,  1.0 / 6.0, 0.0};
    alignas(32) static constexpr double k1[4] = {0.0, 3.0 / 6.0,  3.0 / 6.0, 0.0};
    alignas(32) static constexpr double k2[4] = {0.0, -3.0 / 6.0, 3.0 / 6.0, 0.0};
    alignas(32) static constexpr double k3[4] = {0.0, 1.0 / 6.0, -2.0 / 6.0, 1.0 / 6.0};
    const Eigen::Map<const Eigen::Vector4d, Eigen::Aligned32> c0(k0), c1(k1), c2(k2), c3(k3);
    const double u2 = u * u;
    return ((c0 + u * c1) + u2 * (c2 + u * c3)).cast<T>();
}

template<typename T>
inline Eigen::Matrix<T, 4, 1> spline_B_dot(double u, double dt) {
    alignas(32) static constexpr double k1[4] = {0.0,  3.0 / 6.0,  3.0 / 6.0, 0.0};
    alignas(32) static constexpr double k2[4] = {0.0, -6.0 / 6.0,  6.0 / 6.0, 0.0};
    alignas(32) static constexpr double k3[4] = {0.0,  3.0 / 6.0, -6.0 / 6.0, 3.0 / 6.0};
    const Eigen::Map<const Eigen::Vector4d, Eigen::Aligned32> cd1(k1), cd2(k2), cd3(k3);
    const double inv_dt = 1.0 / dt;
    return ((cd1 + u * (cd2 + u * cd3)) * inv_dt).cast<T>();
}

template<typename T>
inline Eigen::Matrix<T, 4, 1> spline_B_dotdot(double u, double dt) {
    alignas(32) static constexpr double k2[4] = {0.0, -1.0,  1.0, 0.0};
    alignas(32) static constexpr double k3[4] = {0.0,  1.0, -2.0, 1.0};
    const Eigen::Map<const Eigen::Vector4d, Eigen::Aligned32> cdd2(k2), cdd3(k3);
    const double inv_dt2 = 1.0 / (dt * dt);
    return ((cdd2 + u * cdd3) * inv_dt2).cast<T>();
}

} // ns b_spline

} // ns interpol

#endif //INTERPOL_B_SPLINE_HPP
/*
 * Copyright 2018 Simbe Robotics
 * Author: Steve Macenski
 */

// Ceres Solver를 위한 유틸리티 함수 및 클래스
// 포즈 그래프 최적화에 필요한 수학적 연산과 cost function을 정의합니다

#ifndef SOLVERS__CERES_UTILS_H_
#define SOLVERS__CERES_UTILS_H_

#include <ceres/ceres.h>
#include <ceres/local_parameterization.h>
#include <cmath>
#include <utility>

/*****************************************************************************/
// 해시 함수: 두 노드 ID를 조합하여 고유한 해시 값을 생성합니다
// 이는 제약 조건(constraint)을 빠르게 검색하기 위해 사용됩니다
// x, y: 두 노드의 ID
// 반환값: 두 ID를 조합한 해시 값
/*****************************************************************************/
inline std::size_t GetHash(const int & x, const int & y)
{
  return (std::hash<double>()(x) ^ (std::hash<double>()(y) << 1)) >> 1;
}

/*****************************************************************************/
// 각도 정규화 함수
// 라디안 각도를 [-π, π) 범위로 정규화합니다
// 이는 각도 값이 여러 회전을 거쳐도 올바르게 비교되도록 합니다
//
// angle_radians: 정규화할 각도 (라디안)
// 반환값: [-π, π) 범위로 정규화된 각도
/*****************************************************************************/
template<typename T>
inline T NormalizeAngle(const T & angle_radians)
{
  T two_pi(2.0 * M_PI);
  return angle_radians - two_pi * ceres::floor((angle_radians + T(M_PI)) / two_pi);
}

/*****************************************************************************/
// 각도 로컬 파라미터화 클래스
//
// Ceres Solver에서 각도를 최적화할 때 사용하는 특수한 파라미터화입니다.
// 각도는 주기적(periodic) 특성을 가지므로 (예: 0도 = 360도),
// 일반적인 유클리드 공간의 파라미터화와 다르게 처리해야 합니다.
//
// 이 클래스는 각도 업데이트 시 자동으로 정규화를 수행하여
// 각도가 항상 [-π, π) 범위 내에 있도록 보장합니다.
/*****************************************************************************/
class AngleLocalParameterization
{
public:
  // 각도 업데이트 연산자
  // theta_radians: 현재 각도
  // delta_theta_radians: 각도 변화량
  // theta_radians_plus_delta: 업데이트된 각도 (정규화됨)
  template<typename T>
  bool operator()(
    const T * theta_radians, const T * delta_theta_radians,
    T * theta_radians_plus_delta) const
  {
    *theta_radians_plus_delta = NormalizeAngle(*theta_radians + *delta_theta_radians);
    return true;
  }

  // AngleLocalParameterization 객체를 생성합니다
  // Ceres의 AutoDiff를 사용하여 자동으로 미분을 계산합니다
  static ceres::LocalParameterization * Create()
  {
    return new ceres::AutoDiffLocalParameterization<AngleLocalParameterization, 1, 1>;
  }
};

/*****************************************************************************/
// 2D 회전 행렬 생성 함수
//
// 주어진 yaw 각도로 2D 회전 행렬을 생성합니다
// 이 행렬은 벡터를 반시계방향으로 yaw_radians만큼 회전시킵니다
//
// yaw_radians: 회전 각도 (라디안)
// 반환값: 2x2 회전 행렬 R = [cos θ, -sin θ]
//                            [sin θ,  cos θ]
/*****************************************************************************/
template<typename T>
Eigen::Matrix<T, 2, 2> RotationMatrix2D(T yaw_radians)
{
  const T cos_yaw = ceres::cos(yaw_radians);
  const T sin_yaw = ceres::sin(yaw_radians);
  Eigen::Matrix<T, 2, 2> rotation;
  rotation << cos_yaw, -sin_yaw, sin_yaw, cos_yaw;
  return rotation;
}

/*****************************************************************************/
// 포즈 그래프 2D 오차 항 (Cost Function)
//
// 이 클래스는 두 포즈(A와 B) 사이의 상대적 변환에 대한 오차를 계산합니다.
// SLAM의 포즈 그래프 최적화에서 핵심적인 역할을 합니다.
//
// 작동 원리:
// 1. 스캔 매칭으로 얻은 상대 변환 (x_ab, y_ab, yaw_ab)과
//    최적화 중인 현재 포즈들의 상대 변환을 비교합니다
// 2. 두 변환의 차이를 residual(잔차)로 계산합니다
// 3. Ceres Solver는 이 residual을 최소화하도록 포즈들을 조정합니다
//
// 수학적 배경:
// residual = sqrt_info * (T_measured - T_estimated)
// 여기서 T는 변환(transformation)을 의미합니다
/*****************************************************************************/
class PoseGraph2dErrorTerm
{
public:
  // 생성자
  // x_ab, y_ab: A에서 B로의 측정된 상대 위치 (A의 좌표계에서)
  // yaw_ab_radians: A에서 B로의 측정된 상대 방향
  // sqrt_information: 측정 불확실성의 역 공분산 행렬의 제곱근 (가중치 역할)
  PoseGraph2dErrorTerm(
    double x_ab, double y_ab, double yaw_ab_radians,
    const Eigen::Matrix3d & sqrt_information)
  : p_ab_(x_ab, y_ab), yaw_ab_radians_(yaw_ab_radians), sqrt_information_(sqrt_information)
  {
  }

  // 오차(residual) 계산 연산자
  //
  // 파라미터:
  // x_a, y_a, yaw_a: 포즈 A의 위치와 방향 (최적화 변수)
  // x_b, y_b, yaw_b: 포즈 B의 위치와 방향 (최적화 변수)
  // residuals_ptr: 계산된 잔차를 저장할 3차원 벡터 [Δx, Δy, Δyaw]
  //
  // 반환값: 계산 성공 여부 (항상 true)
  template<typename T>
  bool operator()(
    const T * const x_a, const T * const y_a, const T * const yaw_a,
    const T * const x_b, const T * const y_b, const T * const yaw_b,
    T * residuals_ptr) const
  {
    // 포즈 A와 B의 위치 벡터
    const Eigen::Matrix<T, 2, 1> p_a(*x_a, *y_a);
    const Eigen::Matrix<T, 2, 1> p_b(*x_b, *y_b);

    // residual 벡터를 매핑
    Eigen::Map<Eigen::Matrix<T, 3, 1>> residuals_map(residuals_ptr);

    // 위치 residual 계산:
    // 현재 포즈들로부터 계산한 상대 위치 - 측정된 상대 위치
    // R_a^T * (p_b - p_a): A의 좌표계에서 본 B의 위치
    residuals_map.template head<2>() = RotationMatrix2D(*yaw_a).transpose() * (p_b - p_a) -
      p_ab_.cast<T>();

    // 방향 residual 계산:
    // 현재 포즈들로부터 계산한 상대 방향 - 측정된 상대 방향
    // 정규화하여 [-π, π] 범위로 유지
    residuals_map(2) = NormalizeAngle((*yaw_b - *yaw_a) - static_cast<T>(yaw_ab_radians_));

    // Information matrix로 residual을 스케일링
    // 이는 측정 불확실성을 고려하여 가중치를 적용합니다
    // 불확실성이 작을수록 해당 제약 조건의 가중치가 커집니다
    residuals_map = sqrt_information_.template cast<T>() * residuals_map;
    return true;
  }

  // Cost Function 생성 팩토리 메서드
  // Ceres의 AutoDiff를 사용하여 자동으로 Jacobian을 계산합니다
  // 템플릿 파라미터: <클래스, residual 차원, 각 파라미터의 차원...>
  // 3: residual 차원 (x, y, yaw)
  // 1, 1, 1, 1, 1, 1: x_a, y_a, yaw_a, x_b, y_b, yaw_b 각각 1차원
  static ceres::CostFunction * Create(
    double x_ab, double y_ab, double yaw_ab_radians,
    const Eigen::Matrix3d & sqrt_information)
  {
    return new ceres::AutoDiffCostFunction<PoseGraph2dErrorTerm, 3, 1, 1, 1, 1, 1, 1>(
      new PoseGraph2dErrorTerm(
        x_ab, y_ab, yaw_ab_radians,
        sqrt_information));
  }

  // Eigen 메모리 정렬을 위한 매크로
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

private:
  // A 좌표계에서 B의 상대 위치 (측정값)
  const Eigen::Vector2d p_ab_;

  // A에 대한 B의 상대 방향 (측정값)
  const double yaw_ab_radians_;

  // 측정 공분산 행렬의 역행렬의 제곱근 (Information matrix의 제곱근)
  // 이는 측정의 신뢰도를 나타내며, residual에 가중치를 적용하는 데 사용됩니다
  const Eigen::Matrix3d sqrt_information_;
};

#endif  // SOLVERS__CERES_UTILS_H_

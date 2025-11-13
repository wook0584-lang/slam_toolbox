/*
 * Copyright 2018 Simbe Robotics, Inc.
 * Author: Steve Macenski (stevenmacenski@gmail.com)
 */

// Ceres Solver를 사용하여 SLAM 그래프 최적화를 수행하는 헤더 파일
// 이 파일은 Karto SLAM의 스캔 매칭 결과를 Ceres 최적화 프레임워크를 통해 정제합니다

#ifndef SOLVERS__CERES_SOLVER_HPP_
#define SOLVERS__CERES_SOLVER_HPP_

#include <math.h>
#include <ceres/local_parameterization.h>
#include <ceres/ceres.h>
#include <vector>
#include <unordered_map>
#include <utility>
#include <cmath>
#include "karto_sdk/Mapper.h"
#include "solvers/ceres_utils.h"

#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/empty.hpp"
#include "slam_toolbox/toolbox_types.hpp"

namespace solver_plugins
{

using namespace ::toolbox_types;  // NOLINT

/**
 * CeresSolver 클래스
 *
 * Karto SLAM의 ScanSolver 인터페이스를 구현하여 Ceres 최적화 라이브러리를 사용합니다.
 * 이 클래스는 포즈 그래프 최적화(Pose Graph Optimization)를 통해 SLAM 정확도를 향상시킵니다.
 *
 * 주요 기능:
 * - 스캔 노드들을 그래프에 추가
 * - 노드 간 제약 조건(constraints) 추가 및 관리
 * - 비선형 최적화를 통한 포즈 보정
 */
class CeresSolver : public karto::ScanSolver
{
public:
  CeresSolver();
  virtual ~CeresSolver();

public:
  // 최적화 후 보정된 포즈들을 가져옵니다
  // 반환값: ID와 포즈의 쌍으로 이루어진 벡터
  virtual const karto::ScanSolver::IdPoseVector & GetCorrections() const;

  // 최적화를 수행합니다 (Ceres Solver 실행)
  virtual void Compute();

  // 보정 결과를 초기화합니다
  virtual void Clear();

  // 솔버를 완전히 리셋합니다 (그래프 포함)
  virtual void Reset();

  // ROS 노드 설정 및 파라미터를 로드합니다
  virtual void Configure(rclcpp::Node::SharedPtr node);

  // 그래프에 새로운 스캔 노드를 추가합니다
  // pVertex: 레이저 스캔 데이터를 포함한 정점
  virtual void AddNode(karto::Vertex<karto::LocalizedRangeScan> * pVertex);

  // 두 노드 사이의 제약 조건(constraint)을 추가합니다
  // pEdge: 두 스캔 사이의 변환 관계를 나타내는 엣지
  virtual void AddConstraint(karto::Edge<karto::LocalizedRangeScan> * pEdge);

  // 저장된 그래프를 가져옵니다
  // 반환값: 노드 ID와 포즈(x, y, yaw)의 맵
  virtual std::unordered_map<int, Eigen::Vector3d> * getGraph();

  // 그래프에서 노드를 제거합니다
  // id: 제거할 노드의 고유 ID
  virtual void RemoveNode(kt_int32s id);

  // 두 노드 사이의 제약 조건을 제거합니다
  // sourceId: 시작 노드 ID, targetId: 목표 노드 ID
  virtual void RemoveConstraint(kt_int32s sourceId, kt_int32s targetId);

  // 노드의 포즈를 수정합니다
  // unique_id: 노드 ID, pose: 새로운 포즈 (x, y, yaw)
  virtual void ModifyNode(const int & unique_id, Eigen::Vector3d pose);

  // 노드의 현재 방향(yaw)을 가져옵니다
  // unique_id: 노드 ID, pose: 방향 값을 저장할 변수
  virtual void GetNodeOrientation(const int & unique_id, double & pose);

private:
  // === Karto 관련 멤버 변수 ===
  // 최적화 후 보정된 포즈들을 저장 (ID와 포즈의 벡터)
  karto::ScanSolver::IdPoseVector corrections_;

  // === Ceres Solver 관련 멤버 변수 ===
  // Ceres 솔버의 옵션 설정 (최적화 알고리즘, 수렴 기준 등)
  ceres::Solver::Options options_;

  // Ceres 문제 정의 옵션 (메모리 관리, 제약 조건 제거 속도 등)
  ceres::Problem::Options options_problem_;

  // 손실 함수 (outlier rejection을 위한 robust kernel)
  // HuberLoss 또는 CauchyLoss를 사용하여 이상치의 영향을 줄임
  ceres::LossFunction * loss_function_;

  // Ceres 최적화 문제 객체 (모든 residual block과 parameter block을 포함)
  ceres::Problem * problem_;

  // 각도 파라미터화 (각도를 [-π, π] 범위로 정규화)
  ceres::LocalParameterization * angle_local_parameterization_;

  // 첫 번째 노드가 상수로 설정되었는지 여부
  bool was_constant_set_;

  // 디버그 로깅 활성화 여부
  bool debug_logging_;

  // === 포즈 그래프 관련 멤버 변수 ===
  // 모든 노드의 포즈를 저장 (노드 ID -> 포즈(x, y, yaw))
  std::unordered_map<int, Eigen::Vector3d> * nodes_;

  // 모든 제약 조건(residual block)을 저장 (해시 -> residual block ID)
  std::unordered_map<size_t, ceres::ResidualBlockId> * blocks_;

  // 첫 번째 노드를 가리키는 반복자 (원점 고정용)
  std::unordered_map<int, Eigen::Vector3d>::iterator first_node_;

  // 노드 맵 접근을 위한 뮤텍스 (thread-safe 보장)
  boost::mutex nodes_mutex_;

  // === ROS 관련 멤버 변수 ===
  // ROS 노드 포인터 (파라미터 및 로깅 접근용)
  rclcpp::Node::SharedPtr node_;
};

}  // namespace solver_plugins

#endif  // SOLVERS__CERES_SOLVER_HPP_

/*
 * Copyright 2018 Simbe Robotics, Inc.
 * Author: Steve Macenski (stevenmacenski@gmail.com)
 */

// Ceres Solver 구현 파일
// 이 파일은 CeresSolver 클래스의 모든 메서드 구현을 포함합니다

#include <unordered_map>
#include <string>
#include <utility>
#include "ceres_solver.hpp"

namespace solver_plugins
{

/*****************************************************************************/
// 생성자
// 포즈 그래프를 저장할 자료구조를 초기화합니다
// - nodes_: 모든 노드의 포즈를 저장
// - blocks_: 모든 제약 조건(residual blocks)을 저장
// - problem_: Ceres 최적화 문제 (나중에 Configure에서 초기화됨)
/*****************************************************************************/
CeresSolver::CeresSolver()
: nodes_(new std::unordered_map<int, Eigen::Vector3d>()),
  blocks_(new std::unordered_map<std::size_t,
    ceres::ResidualBlockId>()),
  problem_(NULL), was_constant_set_(false)
/*****************************************************************************/
{
}

/*****************************************************************************/
// Configure 함수
//
// ROS 파라미터를 읽어서 Ceres Solver를 설정합니다
// 이 함수는 최적화 알고리즘의 세부 설정을 결정합니다
//
// 주요 설정 항목:
// - Linear solver: 선형 시스템을 푸는 알고리즘
// - Preconditioner: 수렴 속도를 높이기 위한 전처리기
// - Trust region strategy: 최적화 방향을 결정하는 전략
// - Loss function: 이상치(outlier) 처리 방법
/*****************************************************************************/
void CeresSolver::Configure(rclcpp::Node::SharedPtr node)
/*****************************************************************************/
{
  node_ = node;

  // === ROS 파라미터 읽기 ===
  std::string solver_type, preconditioner_type, dogleg_type,
    trust_strategy, loss_fn, mode;

  // 선형 솔버 타입 (기본값: SPARSE_NORMAL_CHOLESKY)
  // 대규모 희소 행렬을 효율적으로 푸는 알고리즘
  solver_type = node->declare_parameter("ceres_linear_solver",
      std::string("SPARSE_NORMAL_CHOLESKY"));

  // 전처리기 타입 (기본값: JACOBI)
  // 반복 솔버의 수렴 속도를 향상시킴
  preconditioner_type = node->declare_parameter("ceres_preconditioner",
      std::string("JACOBI"));

  // Dogleg 타입 (기본값: TRADITIONAL_DOGLEG)
  // Trust region의 하위 문제를 푸는 방법
  dogleg_type = node->declare_parameter("ceres_dogleg_type",
      std::string("TRADITIONAL_DOGLEG"));

  // Trust region 전략 (기본값: LM - Levenberg-Marquardt)
  // 비선형 최적화의 핵심 알고리즘
  trust_strategy = node->declare_parameter("ceres_trust_strategy",
      std::string("LM"));

  // 손실 함수 (기본값: None)
  // HuberLoss 또는 CauchyLoss로 이상치의 영향을 줄일 수 있음
  loss_fn = node->declare_parameter("ceres_loss_function",
      std::string("None"));

  // 동작 모드 (mapping 또는 localization)
  mode = node->declare_parameter("mode", std::string("mapping"));

  // 디버그 로깅 활성화 여부
  debug_logging_ = node->get_parameter("debug_logging").as_bool();

  // 보정 결과 초기화
  corrections_.clear();
  first_node_ = nodes_->end();

  // === 최적화 문제 정의 ===

  // 각도 로컬 파라미터화 생성
  // 각도가 [-π, π] 범위 내에서 올바르게 최적화되도록 보장
  angle_local_parameterization_ = AngleLocalParameterization::Create();

  // === 손실 함수 선택 ===
  // 기본값: Squared loss (NULL) - 모든 오차를 제곱하여 합산
  loss_function_ = NULL;

  // HuberLoss: 작은 오차는 제곱, 큰 오차는 선형으로 처리
  // 이상치의 영향을 줄이면서도 정상 데이터는 잘 활용
  if (loss_fn == "HuberLoss") {
    RCLCPP_INFO(node_->get_logger(),
      "CeresSolver: Using HuberLoss loss function.");
    loss_function_ = new ceres::HuberLoss(0.7);
  }
  // CauchyLoss: HuberLoss보다 더 강력한 이상치 제거
  // 큰 오차의 영향을 더욱 줄임
  else if (loss_fn == "CauchyLoss") {
    RCLCPP_INFO(node_->get_logger(),
      "CeresSolver: Using CauchyLoss loss function.");
    loss_function_ = new ceres::CauchyLoss(0.7);
  }

  // === 선형 솔버 선택 ===
  // 기본값: SPARSE_NORMAL_CHOLESKY (Cholesky 분해를 사용한 직접법)
  // 희소 행렬 구조를 활용하여 효율적으로 계산
  options_.linear_solver_type = ceres::SPARSE_NORMAL_CHOLESKY;

  // SPARSE_SCHUR: Bundle adjustment에 적합한 솔버
  // 카메라 포즈와 랜드마크를 분리하여 처리
  if (solver_type == "SPARSE_SCHUR") {
    RCLCPP_INFO(node_->get_logger(),
      "CeresSolver: Using SPARSE_SCHUR solver.");
    options_.linear_solver_type = ceres::SPARSE_SCHUR;
  }
  // ITERATIVE_SCHUR: 반복법 기반의 Schur complement 솔버
  // 매우 큰 문제에 적합
  else if (solver_type == "ITERATIVE_SCHUR") {
    RCLCPP_INFO(node_->get_logger(),
      "CeresSolver: Using ITERATIVE_SCHUR solver.");
    options_.linear_solver_type = ceres::ITERATIVE_SCHUR;
  }
  // CGNR: Conjugate Gradient on Normal Residuals
  // 반복 솔버로, 메모리 효율적
  else if (solver_type == "CGNR") {
    RCLCPP_INFO(node_->get_logger(),
      "CeresSolver: Using CGNR solver.");
    options_.linear_solver_type = ceres::CGNR;
  }

  // === 전처리기 선택 ===
  // 기본값: JACOBI (대각 행렬 기반 전처리)
  // 반복 솔버의 수렴 속도를 크게 향상시킴
  options_.preconditioner_type = ceres::JACOBI;

  // IDENTITY: 전처리 없음 (테스트용)
  if (preconditioner_type == "IDENTITY") {
    RCLCPP_INFO(node_->get_logger(),
      "CeresSolver: Using IDENTITY preconditioner.");
    options_.preconditioner_type = ceres::IDENTITY;
  }
  // SCHUR_JACOBI: Schur complement의 대각선을 사용한 전처리
  else if (preconditioner_type == "SCHUR_JACOBI") {
    RCLCPP_INFO(node_->get_logger(),
      "CeresSolver: Using SCHUR_JACOBI preconditioner.");
    options_.preconditioner_type = ceres::SCHUR_JACOBI;
  }

  // 클러스터 기반 전처리기를 사용하는 경우
  if (options_.preconditioner_type == ceres::CLUSTER_JACOBI ||
    options_.preconditioner_type == ceres::CLUSTER_TRIDIAGONAL)
  {
    // 기본 canonical view는 O(n^2) 복잡도로 이 크기의 문제에는 부적합
    // SINGLE_LINKAGE를 사용하여 계산 효율성 향상
    options_.visibility_clustering_type = ceres::SINGLE_LINKAGE;
  }

  // === Trust Region 전략 선택 ===
  // 기본값: Levenberg-Marquardt (LM)
  // 가우스-뉴턴과 경사하강법의 장점을 결합한 알고리즘
  options_.trust_region_strategy_type = ceres::LEVENBERG_MARQUARDT;

  // DOGLEG: 선형 최소제곱 문제에 효과적
  // LM보다 빠를 수 있으나 덜 안정적일 수 있음
  if (trust_strategy == "DOGLEG") {
    RCLCPP_INFO(node_->get_logger(),
      "CeresSolver: Using DOGLEG trust region strategy.");
    options_.trust_region_strategy_type = ceres::DOGLEG;
  }

  // === Dogleg 타입 선택 (DOGLEG 전략 사용 시) ===
  if (options_.trust_region_strategy_type == ceres::DOGLEG) {
    options_.dogleg_type = ceres::TRADITIONAL_DOGLEG;

    // SUBSPACE_DOGLEG: 부분 공간에서 최적화
    // 대규모 문제에서 더 효율적일 수 있음
    if (dogleg_type == "SUBSPACE_DOGLEG") {
      RCLCPP_INFO(node_->get_logger(),
        "CeresSolver: Using SUBSPACE_DOGLEG dogleg type.");
      options_.dogleg_type = ceres::SUBSPACE_DOGLEG;
    }
  }

  // === 수렴 기준 설정 ===
  // 일반적인 ROS 맵의 해상도는 5cm, 이 설정은 0.001로 50배 더 정밀
  // 비용 함수의 변화가 이 값보다 작으면 수렴으로 판단
  options_.function_tolerance = 1e-3;

  // 기울기(gradient)가 이 값보다 작으면 수렴으로 판단
  options_.gradient_tolerance = 1e-6;

  // 파라미터의 변화가 이 값보다 작으면 수렴으로 판단
  options_.parameter_tolerance = 1e-3;

  // === 기타 최적화 옵션 ===
  // SuiteSparse 라이브러리 사용 (효율적인 희소 행렬 연산)
  options_.sparse_linear_algebra_library_type = ceres::SUITE_SPARSE;

  // 연속된 무효 스텝의 최대 허용 횟수
  options_.max_num_consecutive_invalid_steps = 3;

  // 비단조 스텝의 최대 허용 횟수 (비용이 일시적으로 증가할 수 있음)
  options_.max_consecutive_nonmonotonic_steps =
    options_.max_num_consecutive_invalid_steps;

  // 병렬 처리에 사용할 스레드 수
  options_.num_threads = 50;

  // 비단조 스텝 허용 (local minimum 탈출에 도움)
  options_.use_nonmonotonic_steps = true;

  // Jacobi 스케일링 사용 (수치 안정성 향상)
  options_.jacobi_scaling = true;

  // === Trust Region 관련 상세 설정 ===
  // 최소 상대 감소량 (이보다 작으면 수렴으로 판단)
  options_.min_relative_decrease = 1e-3;

  // Trust region 반경의 초기값
  options_.initial_trust_region_radius = 1e4;

  // Trust region 반경의 최대값
  options_.max_trust_region_radius = 1e8;

  // Trust region 반경의 최소값
  options_.min_trust_region_radius = 1e-16;

  // LM 알고리즘의 대각선 값 범위 (정규화 파라미터)
  options_.min_lm_diagonal = 1e-6;
  options_.max_lm_diagonal = 1e32;

  // SPARSE_NORMAL_CHOLESKY 사용 시 동적 희소성 활성화
  // 행렬 구조가 반복마다 변할 수 있음을 고려
  if (options_.linear_solver_type == ceres::SPARSE_NORMAL_CHOLESKY) {
    options_.dynamic_sparsity = true;
  }

  // === 문제 옵션 설정 ===
  // Localization 모드인 경우
  if (mode == std::string("localization")) {
    // 메모리 사용량이 2배 증가하지만, 제약 조건 제거가 훨씬 빠름
    // Localization에서는 오래된 제약 조건을 자주 제거하므로 유용
    options_problem_.enable_fast_removal = true;
  }

  // 손실 함수의 소유권을 문제가 갖지 않도록 설정
  // 그렇지 않으면 problem이 삭제될 때 loss_function도 함께 삭제됨
  options_problem_.loss_function_ownership = ceres::Ownership::DO_NOT_TAKE_OWNERSHIP;

  // Ceres 최적화 문제 객체 생성
  problem_ = new ceres::Problem(options_problem_);
}

/*****************************************************************************/
// 소멸자
// 동적으로 할당된 모든 리소스를 해제합니다
/*****************************************************************************/
CeresSolver::~CeresSolver()
/*****************************************************************************/
{
  if (loss_function_ != NULL) {
    delete loss_function_;
  }
  if (nodes_ != NULL) {
    delete nodes_;
  }
  if (blocks_ != NULL) {
    delete blocks_;
  }
  if (problem_ != NULL) {
    delete problem_;
  }
}

/*****************************************************************************/
// Compute 함수
//
// 포즈 그래프 최적화를 실행하는 핵심 함수입니다
// Ceres Solver를 호출하여 모든 노드의 포즈를 최적화합니다
//
// 작동 과정:
// 1. 첫 번째 노드를 고정 (원점 기준 설정)
// 2. Ceres Solver 실행 (모든 제약 조건을 만족하도록 포즈 조정)
// 3. 최적화된 포즈를 corrections_에 저장
/*****************************************************************************/
void CeresSolver::Compute()
/*****************************************************************************/
{
  // 뮤텍스 잠금 (thread-safe 보장)
  boost::mutex::scoped_lock lock(nodes_mutex_);

  // 노드가 없으면 최적화할 것이 없음
  if (nodes_->size() == 0) {
    RCLCPP_WARN(node_->get_logger(),
      "CeresSolver: Ceres was called when there are no nodes."
      " This shouldn't happen.");
    return;
  }

  // === 첫 번째 노드를 상수로 설정 ===
  // 포즈 그래프에서 하나의 노드는 고정되어야 합니다 (원점 역할)
  // 그렇지 않으면 전체 그래프가 임의로 이동/회전할 수 있습니다
  if (!was_constant_set_ && first_node_ != nodes_->end() &&
      problem_->HasParameterBlock(&first_node_->second(0)) &&
      problem_->HasParameterBlock(&first_node_->second(1)) &&
      problem_->HasParameterBlock(&first_node_->second(2))) {
    RCLCPP_DEBUG(node_->get_logger(),
      "CeresSolver: Setting first node as a constant pose:"
      "%0.2f, %0.2f, %0.2f.", first_node_->second(0),
      first_node_->second(1), first_node_->second(2));

    // x, y, yaw를 각각 상수로 설정 (최적화에서 제외)
    problem_->SetParameterBlockConstant(&first_node_->second(0));
    problem_->SetParameterBlockConstant(&first_node_->second(1));
    problem_->SetParameterBlockConstant(&first_node_->second(2));
    was_constant_set_ = !was_constant_set_;
  }

  // === Ceres Solver 실행 ===
  ceres::Solver::Summary summary;
  ceres::Solve(options_, problem_, &summary);

  // 디버그 모드이면 최적화 상세 결과 출력
  if (debug_logging_) {
    std::cout << summary.FullReport() << '\n';
  }

  // 최적화가 실패한 경우 (해를 찾지 못함)
  if (!summary.IsSolutionUsable()) {
    RCLCPP_WARN(node_->get_logger(), "CeresSolver: "
      "Ceres could not find a usable solution to optimize.");
    return;
  }

  // === 보정된 포즈 저장 ===
  // 최적화된 결과를 Karto가 사용할 수 있는 형식으로 변환
  if (!corrections_.empty()) {
    corrections_.clear();
  }
  corrections_.reserve(nodes_->size());

  karto::Pose2 pose;
  ConstGraphIterator iter = nodes_->begin();
  // 모든 노드의 최적화된 포즈를 corrections_에 복사
  for (iter; iter != nodes_->end(); ++iter) {
    pose.SetX(iter->second(0));
    pose.SetY(iter->second(1));
    pose.SetHeading(iter->second(2));
    corrections_.push_back(std::make_pair(iter->first, pose));
  }
}

/*****************************************************************************/
const karto::ScanSolver::IdPoseVector & CeresSolver::GetCorrections() const
/*****************************************************************************/
{
  return corrections_;
}

/*****************************************************************************/
void CeresSolver::Clear()
/*****************************************************************************/
{
  corrections_.clear();
}

/*****************************************************************************/
void CeresSolver::Reset()
/*****************************************************************************/
{
  boost::mutex::scoped_lock lock(nodes_mutex_);

  corrections_.clear();
  was_constant_set_ = false;

  if (problem_) {
    // Note that this also frees anything the problem owns (i.e. local parameterization, cost
    // function)
    delete problem_;
  }

  if (nodes_) {
    delete nodes_;
  }

  if (blocks_) {
    delete blocks_;
  }

  nodes_ = new std::unordered_map<int, Eigen::Vector3d>();
  blocks_ = new std::unordered_map<std::size_t, ceres::ResidualBlockId>();
  problem_ = new ceres::Problem(options_problem_);
  first_node_ = nodes_->end();

  angle_local_parameterization_ = AngleLocalParameterization::Create();
}

/*****************************************************************************/
// AddNode 함수
//
// 포즈 그래프에 새로운 노드를 추가합니다
// 각 노드는 특정 위치에서의 레이저 스캔을 나타냅니다
//
// pVertex: 추가할 레이저 스캔 데이터를 포함한 정점
//
// 작동 과정:
// 1. 정점에서 포즈 정보 추출 (x, y, yaw)
// 2. 노드 맵에 추가
// 3. 첫 번째 노드인 경우 기록 (나중에 원점으로 고정됨)
/*****************************************************************************/
void CeresSolver::AddNode(karto::Vertex<karto::LocalizedRangeScan> * pVertex)
/*****************************************************************************/
{
  // 널 포인터 체크
  if (!pVertex) {
    return;
  }

  // Karto 포즈를 Eigen 벡터로 변환
  // GetCorrectedPose(): 스캔 매칭으로 보정된 포즈
  karto::Pose2 pose = pVertex->GetObject()->GetCorrectedPose();
  Eigen::Vector3d pose2d(pose.GetX(), pose.GetY(), pose.GetHeading());

  // 노드의 고유 ID 가져오기
  const int id = pVertex->GetObject()->GetUniqueId();

  // 뮤텍스 잠금 (thread-safe)
  boost::mutex::scoped_lock lock(nodes_mutex_);

  // 노드 맵에 추가
  nodes_->insert(std::pair<int, Eigen::Vector3d>(id, pose2d));

  // 첫 번째 노드인 경우 기록
  // 이 노드는 나중에 Compute()에서 원점으로 고정됩니다
  if (nodes_->size() == 1) {
    first_node_ = nodes_->find(id);
  }
}

/*****************************************************************************/
// AddConstraint 함수
//
// 두 노드 사이의 제약 조건(constraint)을 추가합니다
// 제약 조건은 스캔 매칭으로 얻은 상대 변환 관계입니다
//
// pEdge: 두 스캔 사이의 변환 관계를 나타내는 엣지
//
// 작동 과정:
// 1. 엣지의 시작 노드와 목표 노드를 찾음
// 2. 상대 변환 정보 추출 (Δx, Δy, Δyaw)
// 3. 측정 불확실성(공분산) 추출 및 변환
// 4. Cost function 생성 및 최적화 문제에 추가
// 5. 각도 파라미터화 설정
/*****************************************************************************/
void CeresSolver::AddConstraint(karto::Edge<karto::LocalizedRangeScan> * pEdge)
/*****************************************************************************/
{
  // 뮤텍스 잠금 (thread-safe)
  boost::mutex::scoped_lock lock(nodes_mutex_);

  // 널 포인터 체크
  if (!pEdge) {
    return;
  }

  // === 엣지의 두 노드 찾기 ===
  // node1: 시작 노드 (source)
  const int node1 = pEdge->GetSource()->GetObject()->GetUniqueId();
  GraphIterator node1it = nodes_->find(node1);

  // node2: 목표 노드 (target)
  const int node2 = pEdge->GetTarget()->GetObject()->GetUniqueId();
  GraphIterator node2it = nodes_->find(node2);

  // 노드를 찾을 수 없거나 같은 노드인 경우 에러
  if (node1it == nodes_->end() ||
    node2it == nodes_->end() || node1it == node2it)
  {
    RCLCPP_WARN(node_->get_logger(),
      "CeresSolver: Failed to add constraint, could not find nodes.");
    return;
  }

  // === 상대 변환 정보 추출 ===
  // LinkInfo: 두 스캔 사이의 변환 관계와 불확실성 정보
  karto::LinkInfo * pLinkInfo = (karto::LinkInfo *)(pEdge->GetLabel());
  karto::Pose2 diff = pLinkInfo->GetPoseDifference();
  Eigen::Vector3d pose2d(diff.GetX(), diff.GetY(), diff.GetHeading());

  // === Information Matrix 계산 ===
  // Information matrix = Covariance matrix의 역행렬
  // 측정의 불확실성이 작을수록 information이 크고, 가중치가 높아짐
  karto::Matrix3 precisionMatrix = pLinkInfo->GetCovariance().Inverse();

  // Karto Matrix3를 Eigen Matrix3d로 변환
  Eigen::Matrix3d information;
  information(0, 0) = precisionMatrix(0, 0);
  information(0, 1) = information(1, 0) = precisionMatrix(0, 1);
  information(0, 2) = information(2, 0) = precisionMatrix(0, 2);
  information(1, 1) = precisionMatrix(1, 1);
  information(1, 2) = information(2, 1) = precisionMatrix(1, 2);
  information(2, 2) = precisionMatrix(2, 2);

  // Information matrix의 제곱근 계산 (Cholesky 분해의 상삼각 행렬)
  // Cost function에서 residual에 곱해져서 가중치 역할을 함
  Eigen::Matrix3d sqrt_information = information.llt().matrixU();

  // === Cost Function 생성 및 추가 ===
  // PoseGraph2dErrorTerm: 두 포즈 사이의 상대 변환 오차를 계산
  ceres::CostFunction * cost_function = PoseGraph2dErrorTerm::Create(pose2d(0),
      pose2d(1), pose2d(2), sqrt_information);

  // Residual block을 최적화 문제에 추가
  // 파라미터: cost function, loss function, 각 파라미터 블록의 포인터
  // node1의 x, y, yaw와 node2의 x, y, yaw (총 6개 파라미터)
  ceres::ResidualBlockId block = problem_->AddResidualBlock(
    cost_function, loss_function_,
    &node1it->second(0), &node1it->second(1), &node1it->second(2),
    &node2it->second(0), &node2it->second(1), &node2it->second(2));

  // === 각도 파라미터화 설정 ===
  // yaw 각도가 [-π, π] 범위로 정규화되도록 설정
  problem_->SetParameterization(&node1it->second(2),
    angle_local_parameterization_);
  problem_->SetParameterization(&node2it->second(2),
    angle_local_parameterization_);

  // Residual block을 해시 맵에 저장 (나중에 제거할 수 있도록)
  blocks_->insert(std::pair<std::size_t, ceres::ResidualBlockId>(
      GetHash(node1, node2), block));
}

/*****************************************************************************/
void CeresSolver::RemoveNode(kt_int32s id)
/*****************************************************************************/
{
  boost::mutex::scoped_lock lock(nodes_mutex_);
  GraphIterator nodeit = nodes_->find(id);
  if (nodeit != nodes_->end()) {
    if (problem_->HasParameterBlock(&nodeit->second(0)) &&
        problem_->HasParameterBlock(&nodeit->second(1)) &&
        problem_->HasParameterBlock(&nodeit->second(2)))
    {
      problem_->RemoveParameterBlock(&nodeit->second(0));
      problem_->RemoveParameterBlock(&nodeit->second(1));
      problem_->RemoveParameterBlock(&nodeit->second(2));
      RCLCPP_DEBUG(
        node_->get_logger(),
        "RemoveNode: Removed node id %d" ,nodeit->first);
    }
    else
    {
      RCLCPP_DEBUG(
        node_->get_logger(),
        "RemoveNode: Missing parameter blocks for "
        "node id %d", nodeit->first);
    }
    nodes_->erase(nodeit);
  } else {
    RCLCPP_ERROR(node_->get_logger(), "RemoveNode: Failed to find node matching id %i",
      (int)id);
  }
}

/*****************************************************************************/
void CeresSolver::RemoveConstraint(kt_int32s sourceId, kt_int32s targetId)
/*****************************************************************************/
{
  boost::mutex::scoped_lock lock(nodes_mutex_);
  std::unordered_map<std::size_t, ceres::ResidualBlockId>::iterator it_a =
    blocks_->find(GetHash(sourceId, targetId));
  std::unordered_map<std::size_t, ceres::ResidualBlockId>::iterator it_b =
    blocks_->find(GetHash(targetId, sourceId));
  if (it_a != blocks_->end()) {
    problem_->RemoveResidualBlock(it_a->second);
    blocks_->erase(it_a);
  } else if (it_b != blocks_->end()) {
    problem_->RemoveResidualBlock(it_b->second);
    blocks_->erase(it_b);
  } else {
    RCLCPP_ERROR(node_->get_logger(),
      "RemoveConstraint: Failed to find residual block for %i %i",
      (int)sourceId, (int)targetId);
  }
}

/*****************************************************************************/
void CeresSolver::ModifyNode(const int & unique_id, Eigen::Vector3d pose)
/*****************************************************************************/
{
  boost::mutex::scoped_lock lock(nodes_mutex_);
  GraphIterator it = nodes_->find(unique_id);
  if (it != nodes_->end()) {
    double yaw_init = it->second(2);
    it->second = pose;
    it->second(2) += yaw_init;
  }
}

/*****************************************************************************/
void CeresSolver::GetNodeOrientation(const int & unique_id, double & pose)
/*****************************************************************************/
{
  boost::mutex::scoped_lock lock(nodes_mutex_);
  GraphIterator it = nodes_->find(unique_id);
  if (it != nodes_->end()) {
    pose = it->second(2);
  }
}

/*****************************************************************************/
std::unordered_map<int, Eigen::Vector3d> * CeresSolver::getGraph()
/*****************************************************************************/
{
  boost::mutex::scoped_lock lock(nodes_mutex_);
  return nodes_;
}

}  // namespace solver_plugins

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(solver_plugins::CeresSolver, karto::ScanSolver)

#include "trajectory_generator.hpp"
#include <algorithm>
#include <cmath>

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#include "matplotlibcpp.h"
#pragma GCC diagnostic pop

namespace plt = matplotlibcpp;
namespace ad::planning {

[[nodiscard]] auto generateTrajectory(const std::vector<types::Point> &path,
                                      const VelocityProfileParams &params)
    -> Result<types::Trajectory> {

  if (path.size() < 2) {
    return tl::make_unexpected(
        Error{.code = ErrorCode::InvalidInput, .message = "Path must contain at least 2 points."});
  }

  const std::size_t n = path.size();
  types::Trajectory traj;
  traj.points.resize(n);

  std::vector<double> distances(n, 0.0);
  std::vector<double> yaws(n, 0.0);
  std::vector<double> kappas(n, 0.0);
  std::vector<double> v_limit(n, params.max_v);

  // ==========================================
  // Step 1: 幾何計算と制限速度の設定
  // ==========================================
  for (std::size_t i = 0; i < n; ++i) {
    traj.points[i].x = path[i].x;
    traj.points[i].y = path[i].y;

    if (i < n - 1) {
      const double dx = path[i + 1].x - path[i].x;
      const double dy = path[i + 1].y - path[i].y;
      distances[i] = std::hypot(dx, dy);

      if (distances[i] < 1e-6) {
        return tl::make_unexpected(
            Error{.code = ErrorCode::InvalidInput, .message = "Duplicate points found in path."});
      }
      yaws[i] = std::atan2(dy, dx);
    } else {
      yaws[i] = yaws[i - 1];
    }
  }

  for (std::size_t i = 1; i < n - 1; ++i) {
    double dyaw = yaws[i] - yaws[i - 1];
    // 角度を -pi ~ pi に正規化
    dyaw = std::atan2(std::sin(dyaw), std::cos(dyaw));
    kappas[i] = dyaw / distances[i - 1];

    if (std::abs(kappas[i]) > 1e-4) {
      // 遠心力（横加速度）による制限速度[cite: 4]
      const double v_curve = std::sqrt(params.max_lat_accel / std::abs(kappas[i]));
      // モータの最大角速度による制限
      const double v_omega = params.max_omega / std::abs(kappas[i]);

      v_limit[i] = std::min({v_limit[i], v_curve, v_omega});
    }
  }
  kappas[0] = 0.0;
  kappas[n - 1] = 0.0;
  v_limit[n - 1] = 0.0; // 終端は必ず停止

  // ==========================================
  // Step 2: 順方向スキャン（加速側の制約）
  // ==========================================
  std::vector<double> v_fwd(n, 0.0);
  v_fwd[0] = 0.0; // 初速0
  for (std::size_t i = 0; i < n - 1; ++i) {
    // 現在の速度から最大加速した場合の次点での速度[cite: 4]
    const double v_next = std::sqrt(v_fwd[i] * v_fwd[i] + 2.0 * params.max_a * distances[i]);
    v_fwd[i + 1] = std::min(v_limit[i + 1], v_next);
  }

  // ==========================================
  // Step 3: 逆方向スキャン（減速側の制約）
  // ==========================================
  std::vector<double> v_bwd(n, 0.0);
  v_bwd[n - 1] = 0.0;
  for (int i = static_cast<int>(n) - 2; i >= 0; --i) {
    // 次の点から最大減速で逆算した場合の現在点の速度[cite: 4]
    const double v_prev =
        std::sqrt(v_bwd[i + 1] * v_bwd[i + 1] + 2.0 * params.max_d * distances[i]);
    // 順方向と逆方向の厳しい方（低い方）を採用[cite: 4]
    v_bwd[i] = std::min(v_fwd[i], v_prev);
  }

  // ==========================================
  // Step 4: 結果の格納とグローバル座標系への展開
  // ==========================================
  double current_time = 0.0;
  for (std::size_t i = 0; i < n; ++i) {
    const double v = v_bwd[i];

    // TrajectoryPoint の構造に合わせて代入
    traj.points[i].theta = yaws[i];
    traj.points[i].v_x = v * std::cos(yaws[i]); // 前回の合意通りグローバル速度へ展開
    traj.points[i].v_y = v * std::sin(yaws[i]);
    traj.points[i].omega = kappas[i] * v; // フィードフォワード用目標角速度
    traj.points[i].t = current_time;

    // 到達時間の積算
    if (i < n - 1) {
      const double v_avg = std::max((v_bwd[i] + v_bwd[i + 1]) / 2.0, 0.01);
      current_time += distances[i] / v_avg;
    }
  }

  return traj;
}

void debugPlotTrajectory(const types::Trajectory &traj) {
  if (traj.points.empty()) {
    return;
  }

  std::vector<double> x, y, t, v_norm, omega;
  for (const auto &pt : traj.points) {
    x.push_back(pt.x);
    y.push_back(pt.y);
    t.push_back(pt.t);
    // グローバル速度から進行方向の速度ノルムを復元
    v_norm.push_back(std::hypot(pt.v_x, pt.v_y));
    omega.push_back(pt.omega);
  }

  // 1. XY空間での軌跡表示
  plt::figure();
  plt::plot(x, y, {{"color", "blue"}, {"linestyle", "-"}});
  plt::title("Trajectory (X-Y Plane)");
  plt::xlabel("X [m]");
  plt::ylabel("Y [m]");
  plt::axis("equal");

  // ★ 画面表示をやめて、画像として保存する
  plt::save("debug_trajectory_xy.png");
  plt::close();

  // 2. 速度プロファイル (Time vs Velocity)
  plt::figure();
  plt::plot(t, v_norm, {{"color", "red"}, {"label", "Velocity [m/s]"}});
  plt::plot(t, omega, {{"color", "green"}, {"linestyle", "--"}, {"label", "Omega [rad/s]"}});
  plt::title("Velocity Profile");
  plt::xlabel("Time [s]");
  plt::legend();

  // ★ 画面表示をやめて、画像として保存する
  plt::save("debug_trajectory_vel.png");
  plt::close();
}

} // namespace ad::planning
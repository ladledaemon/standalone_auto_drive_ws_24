#pragma once

#include "../../shared/result.hpp"
#include "../../shared/types.hpp"
#include <vector>

namespace ad::planning {

// 速度プロファイルの物理制約パラメータ
struct VelocityProfileParams {
  // --- 前後方向 (Unicycle / 全方位共通) ---
  double max_v; // [m/s] 最大前進速度
  double max_a; // [m/s^2] 最大加速度
  double max_d; // [m/s^2] 最大減速度 (正の値)

  // --- 横方向 (全方位用。Unicycle時は0) ---
  double max_v_y; // [m/s] 最大横速度
  double max_a_y; // [m/s^2] 最大横加速度
  double max_d_y; // [m/s^2] 最大横減速度

  // --- 旋回方向 ---
  double max_omega; // [rad/s] 最大角速度
  double max_alpha; // [rad/s^2] 最大角加速度

  // --- 物理制約 ---
  double max_lat_accel; // [m/s^2] 許容遠心力（カーブでの横滑り限界）
};

// 単なる点列(Path)から、時間・速度情報を持つ軌道(Trajectory)を生成する
[[nodiscard]] auto generateTrajectory(const std::vector<types::Point> &path,
                                      const VelocityProfileParams &params)
    -> Result<types::Trajectory>;
void debugPlotTrajectory(const types::Trajectory &traj);

} // namespace ad::planning
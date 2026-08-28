#pragma once

#include <cstdint>
#include <vector>

namespace ad::types {

struct Point {
  const double x;
  const double y;
};

// 軌道上の1点を表す構造体（グローバル軌道追従版）
struct TrajectoryPoint {
  // --- グローバル目標位置・姿勢 ---
  double x;     // [m] 世界座標系の目標X座標
  double y;     // [m] 世界座標系の目標Y座標
  double theta; // [rad] 世界座標系の目標姿勢（ジンバルや機体の向き）

  // --- グローバル目標速度（フィードフォワード用） ---
  double v_x;   // [m/s] 世界座標系のX方向速度
  double v_y;   // [m/s] 世界座標系のY方向速度
  double omega; // [rad/s] 目標角速度

  // --- 時間情報 ---
  double t; // [s] 走行開始からの目標到達時刻
};

struct Pose {
  const double x;
  const double y;
  const double theta;
};

struct Twist {
  const double v;
  const double vy;
  const double w;
};

struct MapData {
  const int width;
  const int height;
  const double resolution;
  const std::vector<std::int8_t> grid;
};

struct LineSegment {
  const Point start;
  const Point end;
};

struct Footprint {
  const std::vector<Point> vertices;
};

struct LidarScan {
  const std::vector<double> ranges;
  const double minAngle;
  const double angleIncrement;
  const double maxRange;
};

struct OdometryDelta {
  const double deltaForward;
  const double deltaLateral;
  const double deltaTheta;
};

using Path = std::vector<Point>;

struct Trajectory {
  std::vector<TrajectoryPoint> points;
};

} // namespace ad::types

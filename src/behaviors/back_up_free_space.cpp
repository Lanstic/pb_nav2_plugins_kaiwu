#include <cmath>
// Copyright 2024 Polaris Xia
// Copyright 2025 Lihan Chen
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "pb_nav2_plugins/behaviors/back_up_free_space.hpp"

#include "nav2_costmap_2d/cost_values.hpp"

namespace pb_nav2_behaviors
{

void BackUpFreeSpace::onConfigure()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error{"Failed to lock node"};
  }

  nav2_util::declare_parameter_if_not_declared(node, "global_frame", rclcpp::ParameterValue("map"));
  nav2_util::declare_parameter_if_not_declared(
    node, "recovery_distance_topic",
    rclcpp::ParameterValue("/recommended_recovery_distance"));
  nav2_util::declare_parameter_if_not_declared(node, "max_radius", rclcpp::ParameterValue(1.0));
  nav2_util::declare_parameter_if_not_declared(
    node, "service_name", rclcpp::ParameterValue("local_costmap/get_costmap"));
  nav2_util::declare_parameter_if_not_declared(node, "visualize", rclcpp::ParameterValue(false));
  nav2_util::declare_parameter_if_not_declared(
    node, "escape_free_threshold", rclcpp::ParameterValue(10.0));
  nav2_util::declare_parameter_if_not_declared(
    node, "escape_cost_weight", rclcpp::ParameterValue(2.0));
  nav2_util::declare_parameter_if_not_declared(
    node, "escape_lookahead", rclcpp::ParameterValue(0.15));
  nav2_util::declare_parameter_if_not_declared(
    node, "escape_goal_tolerance", rclcpp::ParameterValue(0.05));

  node->get_parameter("global_frame", global_frame_);
  std::string recovery_distance_topic;
  node->get_parameter("recovery_distance_topic", recovery_distance_topic);
  recovery_distance_sub_ = node->create_subscription<std_msgs::msg::Float32>(
    recovery_distance_topic, rclcpp::QoS(10),
    [this](std_msgs::msg::Float32::ConstSharedPtr msg) {
      if (msg && std::isfinite(msg->data)) {
        recommended_recovery_distance_.store(std::max(0.0, static_cast<double>(msg->data)));
      }
    });
  node->get_parameter("max_radius", max_radius_);
  node->get_parameter("service_name", service_name_);
  node->get_parameter("visualize", visualize_);
  node->get_parameter("escape_free_threshold", escape_free_threshold_);
  node->get_parameter("escape_cost_weight", escape_cost_weight_);
  node->get_parameter("escape_lookahead", escape_lookahead_);
  node->get_parameter("escape_goal_tolerance", escape_goal_tolerance_);

  costmap_client_ = node->create_client<nav2_msgs::srv::GetCostmap>(service_name_);

  if (visualize_) {
    marker_pub_ = node->template create_publisher<visualization_msgs::msg::MarkerArray>(
      "back_up_free_space_markers", 1);
    marker_pub_->on_activate();
  }
}

void BackUpFreeSpace::onCleanup()
{
  recovery_distance_sub_.reset();
  recommended_recovery_distance_.store(0.0);
  costmap_client_.reset();
  marker_pub_.reset();
}

nav2_behaviors::Status BackUpFreeSpace::onRun(
  const std::shared_ptr<const BackUpAction::Goal> command)
{
  while (!costmap_client_->wait_for_service(std::chrono::seconds(1))) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(logger_, "Interrupted while waiting for the service. Exiting.");
      return nav2_behaviors::Status::FAILED;
    }
    RCLCPP_WARN(logger_, "service not available, waiting again...");
  }

  auto request = std::make_shared<nav2_msgs::srv::GetCostmap::Request>();
  auto result = costmap_client_->async_send_request(request);
  if (result.wait_for(std::chrono::seconds(1)) == std::future_status::timeout) {
    RCLCPP_ERROR(logger_, "Interrupted while waiting for the service. Exiting.");
    return nav2_behaviors::Status::FAILED;
  }

  // get costmap
  auto costmap = result.get()->map;
  escape_costmap_ = costmap;

  if (!nav2_util::getCurrentPose(
        initial_pose_, *tf_, global_frame_, robot_base_frame_, transform_tolerance_)) {
    RCLCPP_ERROR(logger_, "Initial robot pose is not available.");
    return nav2_behaviors::Status::FAILED;
  }

  // get current pose
  geometry_msgs::msg::Pose2D pose;
  pose.x = initial_pose_.pose.position.x;
  pose.y = initial_pose_.pose.position.y;
  pose.theta = tf2::getYaw(initial_pose_.pose.orientation);

  const double base_distance = std::fabs(static_cast<double>(command->target.x));
  double effective_distance = base_distance;
  const double recommended = recommended_recovery_distance_.load();
  if (std::isfinite(recommended) && recommended > 0.0 &&
    recommended < effective_distance)
  {
    effective_distance = recommended;
    RCLCPP_WARN(
      logger_, "Speed-adaptive recovery distance %.3f -> %.3f m",
      base_distance, effective_distance);
  }
  command_x_ = std::copysign(effective_distance, static_cast<double>(command->target.x));
  command_time_allowance_ = command->time_allowance;
  end_time_ = clock_->now() + command_time_allowance_;
  escape_speed_ = std::fabs(command->speed);
  escape_mode_ = false;
  escape_path_.clear();
  escape_index_ = 0;

  const double current_cost = static_cast<double>(costmapCellCost(costmap, pose.x, pose.y));
  escape_max_cost_ = std::max(escape_free_threshold_, current_cost);
  if (current_cost > escape_free_threshold_) {
    if (computeInflationEscapePath(costmap, initial_pose_, escape_path_)) {
      escape_mode_ = true;
      double path_length = 0.0;
      for (size_t i = 1; i < escape_path_.size(); ++i) {
        path_length += std::hypot(
          escape_path_[i].x - escape_path_[i - 1].x,
          escape_path_[i].y - escape_path_[i - 1].y);
      }
      RCLCPP_WARN(
        logger_,
        "Robot in inflation zone (cost %.0f): escaping along shortest path %.2f m "
        "(%zu points) before resuming goal", current_cost, path_length, escape_path_.size());
      return nav2_behaviors::Status::SUCCEEDED;
    }
    stopRobot();
    RCLCPP_WARN(
      logger_,
      "Robot in inflation zone (cost %.0f) but no safe free path within %.2f m; "
      "holding position", current_cost, max_radius_);
    return nav2_behaviors::Status::SUCCEEDED;
  }

  // Not trapped in a cost zone: find a direction that stays completely in
  // free space. If none exists, hold position instead of driving into an
  // obstacle or an obstacle's inflation zone.
  float best_angle = 0.0f;
  if (!findBestDirection(costmap, pose, -M_PI, M_PI, max_radius_, M_PI / 32.0, best_angle)) {
    stopRobot();
    RCLCPP_WARN(
      logger_,
      "No safe escape direction within %.2f m; holding position", max_radius_);
    return nav2_behaviors::Status::SUCCEEDED;
  }

  // best_angle is a map-frame direction toward free space. Convert it into
  // the Nav2 base-frame command (gimbal_yaw_fake orientation = pose.theta).
  // Always drive toward free space (positive speed magnitude), independent
  // of whether the caller supplied a negative backup speed.
  const double speed_mag = std::fabs(command->speed);
  const double rel = best_angle - pose.theta;
  twist_x_ = std::cos(rel) * speed_mag;
  twist_y_ = std::sin(rel) * speed_mag;

  if (!nav2_util::getCurrentPose(
        initial_pose_, *tf_, global_frame_, robot_base_frame_, transform_tolerance_)) {
    RCLCPP_ERROR(logger_, "Initial robot pose is not available.");
    return nav2_behaviors::Status::FAILED;
  }
  RCLCPP_WARN(
    logger_, "backing up %f meters towards free space at angle %f", command_x_, best_angle);

  return nav2_behaviors::Status::SUCCEEDED;
}

nav2_behaviors::Status BackUpFreeSpace::onCycleUpdate()
{
  rclcpp::Duration time_remaining = end_time_ - clock_->now();
  if (time_remaining.seconds() < 0.0 && command_time_allowance_.seconds() > 0.0) {
    stopRobot();
    RCLCPP_WARN(
      logger_,
      "Exceeded time allowance before reaching the "
      "DriveOnHeading goal - Exiting DriveOnHeading");
    return nav2_behaviors::Status::FAILED;
  }

  geometry_msgs::msg::PoseStamped current_pose;
  if (!nav2_util::getCurrentPose(
        current_pose, *tf_, global_frame_, robot_base_frame_, transform_tolerance_)) {
    RCLCPP_ERROR(logger_, "Current robot pose is not available.");
    return nav2_behaviors::Status::FAILED;
  }

  float diff_x = initial_pose_.pose.position.x - current_pose.pose.position.x;
  float diff_y = initial_pose_.pose.position.y - current_pose.pose.position.y;
  float distance = hypot(diff_x, diff_y);

  feedback_->distance_traveled = distance;
  action_server_->publish_feedback(feedback_);

  if (escape_mode_) {
    const double cur_x = current_pose.pose.position.x;
    const double cur_y = current_pose.pose.position.y;
    const int current_cost = costmapCellCost(escape_costmap_, cur_x, cur_y);
    const auto & emeta = escape_costmap_.metadata;
    const int ecx = static_cast<int>(std::floor((cur_x - emeta.origin.position.x) /
      emeta.resolution));
    const int ecy = static_cast<int>(std::floor((cur_y - emeta.origin.position.y) /
      emeta.resolution));
    bool robust_free = current_cost <= escape_free_threshold_;
    for (int j = -1; j <= 1 && robust_free; ++j) {
      for (int i = -1; i <= 1; ++i) {
        const int c = costmapCellCost(
          escape_costmap_,
          emeta.origin.position.x + (ecx + i + 0.5) * emeta.resolution,
          emeta.origin.position.y + (ecy + j + 0.5) * emeta.resolution);
        if (c > escape_free_threshold_) {
          robust_free = false;
          break;
        }
      }
    }
    if (robust_free || current_cost <= escape_free_threshold_) {
      stopRobot();
      RCLCPP_WARN(
        logger_, "Escaped inflation zone at (%.2f, %.2f), cost=%d; resuming goal",
        cur_x, cur_y, current_cost);
      return nav2_behaviors::Status::SUCCEEDED;
    }
    if (escape_path_.empty()) {
      stopRobot();
      return nav2_behaviors::Status::FAILED;
    }
    while (escape_index_ < escape_path_.size() &&
      std::hypot(
        escape_path_[escape_index_].x - cur_x,
        escape_path_[escape_index_].y - cur_y) <= escape_goal_tolerance_)
    {
      ++escape_index_;
    }
    if (escape_index_ >= escape_path_.size()) {
      stopRobot();
      RCLCPP_WARN(logger_, "Reached end of inflation escape path, cost=%d", current_cost);
      return nav2_behaviors::Status::FAILED;
    }
    size_t target_idx = escape_path_.size() - 1;
    for (size_t j = escape_index_; j < escape_path_.size(); ++j) {
      if (std::hypot(
          escape_path_[j].x - cur_x,
          escape_path_[j].y - cur_y) >= escape_lookahead_)
      {
        target_idx = j;
        break;
      }
    }
    const double target_x = escape_path_[target_idx].x;
    const double target_y = escape_path_[target_idx].y;
    const double dx = target_x - cur_x;
    const double dy = target_y - cur_y;
    const double dist = std::hypot(dx, dy);
    if (dist < 1e-4) {
      stopRobot();
      return nav2_behaviors::Status::FAILED;
    }
    const double angle_map = std::atan2(dy, dx);
    const double yaw = tf2::getYaw(current_pose.pose.orientation);
    double rel = angle_map - yaw;
    while (rel > M_PI) {rel -= 2.0 * M_PI;}
    while (rel < -M_PI) {rel += 2.0 * M_PI;}
    // Verify the next short segment does not enter lethal or unknown cells.
    const double scan_step = std::max(
      static_cast<double>(escape_costmap_.metadata.resolution), 0.03);
    for (double s = scan_step; s <= 0.30 + 1e-9; s += scan_step) {
      const int c = costmapCellCost(
        escape_costmap_, cur_x + s * std::cos(angle_map), cur_y + s * std::sin(angle_map));
      if (c >= static_cast<int>(nav2_costmap_2d::LETHAL_OBSTACLE) ||
        static_cast<double>(c) > escape_max_cost_)
      {
        stopRobot();
        RCLCPP_WARN(
          logger_, "Inflation escape blocked ahead (cost=%d, allowed=%.0f)",
          c, escape_max_cost_);
        return nav2_behaviors::Status::FAILED;
      }
    }
    const double remaining = std::hypot(
      escape_path_.back().x - cur_x, escape_path_.back().y - cur_y);
    const double brake_speed = std::sqrt(std::max(0.0, 2.0 * 1.5 * (remaining - 0.03)));
    const double cmd_speed = std::min(escape_speed_, std::max(0.06, brake_speed));
    auto cmd_vel = std::make_unique<geometry_msgs::msg::Twist>();
    cmd_vel->linear.x = cmd_speed * std::cos(rel);
    cmd_vel->linear.y = cmd_speed * std::sin(rel);
    cmd_vel->angular.z = 0.0;
    vel_pub_->publish(std::move(cmd_vel));
    return nav2_behaviors::Status::RUNNING;
  }

  if (distance >= std::fabs(command_x_)) {
    stopRobot();
    return nav2_behaviors::Status::SUCCEEDED;
  }

  auto cmd_vel = std::make_unique<geometry_msgs::msg::Twist>();
  cmd_vel->linear.y = twist_y_;
  cmd_vel->linear.x = twist_x_;

  geometry_msgs::msg::Pose2D pose;
  pose.x = current_pose.pose.position.x;
  pose.y = current_pose.pose.position.y;
  pose.theta = tf2::getYaw(current_pose.pose.orientation);

  if (!fallbackDirectionClear(current_pose, twist_x_, twist_y_,
      std::fabs(command_x_) - distance))
  {
    stopRobot();
    RCLCPP_WARN(logger_, "Collision Ahead - Exiting DriveOnHeading");
    return nav2_behaviors::Status::FAILED;
  }

  vel_pub_->publish(std::move(cmd_vel));

  return nav2_behaviors::Status::RUNNING;
}

bool BackUpFreeSpace::fallbackDirectionClear(
  const geometry_msgs::msg::PoseStamped & pose, double vx, double vy,
  double remaining) const
{
  const double speed = std::hypot(vx, vy);
  if (speed < 1e-6 || escape_costmap_.metadata.resolution <= 0.0f) {
    return false;
  }
  const double yaw = tf2::getYaw(pose.pose.orientation);
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  const double wx = c * vx - s * vy;
  const double wy = s * vx + c * vy;
  const double px = pose.pose.position.x;
  const double py = pose.pose.position.y;
  const double step = std::max(
    static_cast<double>(escape_costmap_.metadata.resolution) * 0.5, 0.01);
  const double horizon = std::min(
    std::max(0.20, remaining), 1.5);
  for (double d = step; d <= horizon + 1e-9; d += step) {
    const int cost = costmapCellCost(escape_costmap_, px + wx * d, py + wy * d);
    if (cost >= static_cast<int>(nav2_costmap_2d::LETHAL_OBSTACLE) ||
      static_cast<double>(cost) > escape_free_threshold_)
    {
      return false;
    }
  }
  return true;
}

int BackUpFreeSpace::costmapCellCost(
  const nav2_msgs::msg::Costmap & costmap, double x, double y) const
{
  const auto & meta = costmap.metadata;
  if (meta.resolution <= 0.0f || meta.size_x == 0 || meta.size_y == 0 ||
    costmap.data.size() < static_cast<size_t>(meta.size_x) * meta.size_y)
  {
    return 255;
  }
  const double origin_x = meta.origin.position.x;
  const double origin_y = meta.origin.position.y;
  const int ix = static_cast<int>(std::floor((x - origin_x) / meta.resolution));
  const int iy = static_cast<int>(std::floor((y - origin_y) / meta.resolution));
  if (ix < 0 || iy < 0 ||
    ix >= static_cast<int>(meta.size_x) || iy >= static_cast<int>(meta.size_y))
  {
    return 255;
  }
  return static_cast<int>(costmap.data[ix + iy * static_cast<int>(meta.size_x)]);
}

bool BackUpFreeSpace::computeInflationEscapePath(
  const nav2_msgs::msg::Costmap & costmap, const geometry_msgs::msg::PoseStamped & pose,
  std::vector<geometry_msgs::msg::Point> & path)
{
  path.clear();
  const auto & meta = costmap.metadata;
  if (meta.resolution <= 0.0f || meta.size_x == 0 || meta.size_y == 0 ||
    costmap.data.size() < static_cast<size_t>(meta.size_x) * meta.size_y)
  {
    return false;
  }
  const int sx = static_cast<int>(meta.size_x);
  const int sy = static_cast<int>(meta.size_y);
  const double res = meta.resolution;
  const double ox = meta.origin.position.x;
  const double oy = meta.origin.position.y;
  const double px = pose.pose.position.x;
  const double py = pose.pose.position.y;
  const int start_x = static_cast<int>(std::floor((px - ox) / res));
  const int start_y = static_cast<int>(std::floor((py - oy) / res));
  if (start_x < 0 || start_y < 0 || start_x >= sx || start_y >= sy) {
    return false;
  }
  const int start = start_x + start_y * sx;
  const int start_cost = static_cast<int>(costmap.data[start]);
  if (static_cast<double>(start_cost) <= escape_free_threshold_) {
    return false;
  }
  // Never route into a deeper cost band than the cell the robot already
  // occupies. Hard blocks remain lethal(254) and unknown(255).
  const int allowed_cost = std::max(
    static_cast<int>(std::floor(escape_free_threshold_)), start_cost);
  auto hard_blocked = [allowed_cost](int cost) {
      return cost >= static_cast<int>(nav2_costmap_2d::LETHAL_OBSTACLE) ||
             cost > allowed_cost;
    };
  const int total = sx * sy;
  const double inf = std::numeric_limits<double>::infinity();
  std::vector<double> best(total, inf);
  std::vector<int> prev(total, -1);
  using Node = std::pair<double, int>;
  std::priority_queue<Node, std::vector<Node>, std::greater<Node>> pq;
  best[start] = 0.0;
  pq.push({0.0, start});
  static const int dx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
  static const int dy[8] = {0, 0, 1, -1, 1, -1, 1, -1};
  int goal = -1;
  int fallback_goal = -1;
  const double max_cells = max_radius_ / res;
  auto is_robust_free = [&](int idx) {
      const int x = idx % sx;
      const int y = idx / sx;
      for (int j = -1; j <= 1; ++j) {
        for (int i = -1; i <= 1; ++i) {
          const int nx = x + i;
          const int ny = y + j;
          if (nx < 0 || ny < 0 || nx >= sx || ny >= sy) {
            return false;
          }
          if (static_cast<double>(costmap.data[nx + ny * sx]) > escape_free_threshold_) {
            return false;
          }
        }
      }
      return true;
    };
  while (!pq.empty()) {
    const auto [cur_cost, idx] = pq.top();
    pq.pop();
    if (cur_cost > best[idx] + 1e-9) {
      continue;
    }
    const int cx = idx % sx;
    const int cy = idx / sx;
    if (static_cast<double>(costmap.data[idx]) <= escape_free_threshold_) {
      if (fallback_goal < 0) {
        fallback_goal = idx;
      }
      if (is_robust_free(idx)) {
        goal = idx;
        break;
      }
    }
    for (int k = 0; k < 8; ++k) {
      const int nx = cx + dx[k];
      const int ny = cy + dy[k];
      if (nx < 0 || ny < 0 || nx >= sx || ny >= sy) {
        continue;
      }
      const double dist_cells = std::hypot(nx - start_x, ny - start_y);
      if (dist_cells > max_cells + 1e-6) {
        continue;
      }
      const int nidx = nx + ny * sx;
      const int ncost = static_cast<int>(costmap.data[nidx]);
      // The robot may already be inside the inscribed inflation band (253).
      // Allow moving through cells at the same or lower cost to get out, but
      // never step into a deeper cost zone, lethal obstacle, or unknown cell.
      if (hard_blocked(ncost)) {
        continue;
      }
      if (k >= 4) {
        // Prevent corner cutting across hard-blocked orthogonal cells.
        const int c1 = static_cast<int>(costmap.data[nx + cy * sx]);
        const int c2 = static_cast<int>(costmap.data[cx + ny * sx]);
        if (hard_blocked(c1) || hard_blocked(c2)) {
          continue;
        }
      }
      const double step = res * ((k >= 4) ? M_SQRT2 : 1.0);
      const double penalty =
        1.0 + escape_cost_weight_ *
        std::max(0.0, static_cast<double>(ncost) - escape_free_threshold_) / 255.0;
      const double cand = cur_cost + step * penalty;
      if (cand < best[nidx]) {
        best[nidx] = cand;
        prev[nidx] = idx;
        pq.push({cand, nidx});
      }
    }
  }
  if (goal < 0) {
    goal = fallback_goal;
  }
  if (goal < 0) {
    return false;
  }
  std::vector<int> cells;
  for (int cur = goal; cur >= 0; cur = prev[cur]) {
    cells.push_back(cur);
    if (cur == start) {
      break;
    }
  }
  std::reverse(cells.begin(), cells.end());
  for (int idx : cells) {
    const int cx = idx % sx;
    const int cy = idx / sx;
    geometry_msgs::msg::Point p;
    p.x = ox + (cx + 0.5) * res;
    p.y = oy + (cy + 0.5) * res;
    p.z = 0.0;
    path.push_back(p);
  }
  if (!path.empty()) {
    RCLCPP_WARN(
      logger_, "Inflation escape path goal (%.2f, %.2f) cost=%d (start cost=%d)",
      path.back().x, path.back().y, costmapCellCost(costmap, path.back().x, path.back().y),
      static_cast<int>(costmap.data[start]));
  }
  return path.size() >= 2;
}

bool BackUpFreeSpace::findBestDirection(
  const nav2_msgs::msg::Costmap & costmap, geometry_msgs::msg::Pose2D pose, float start_angle,
  float end_angle, float radius, float angle_increment, float & best_angle)
{
  const float resolution = costmap.metadata.resolution;
  const float origin_x = costmap.metadata.origin.position.x;
  const float origin_y = costmap.metadata.origin.position.y;
  const int size_x = costmap.metadata.size_x;
  const int size_y = costmap.metadata.size_y;
  if (!(resolution > 0.0f) || size_x <= 0 || size_y <= 0 ||
    !(angle_increment > 0.0f) || !(radius > 0.0f))
  {
    return false;
  }
  const int count = std::max(1, static_cast<int>(std::round(
    (end_angle - start_angle) / angle_increment)));
  std::vector<bool> safe(static_cast<size_t>(count), false);
  bool any_safe = false;
  bool any_unsafe = false;
  auto ray_clear = [&](float angle) {
      for (float r = 0.0f; r <= radius; r += resolution) {
        const float x = pose.x + r * std::cos(angle);
        const float y = pose.y + r * std::sin(angle);
        const int i = static_cast<int>((x - origin_x) / resolution);
        const int j = static_cast<int>((y - origin_y) / resolution);
        if (i < 0 || j < 0 || i >= size_x || j >= size_y) {
          return false;
        }
        if (static_cast<double>(costmap.data[i + j * size_x]) > escape_free_threshold_) {
          return false;
        }
      }
      return true;
    };
  for (int i = 0; i < count; ++i) {
    const float angle = start_angle + i * angle_increment;
    const bool clear = ray_clear(angle);
    safe[static_cast<size_t>(i)] = clear;
    any_safe = any_safe || clear;
    any_unsafe = any_unsafe || !clear;
  }
  if (!any_safe) {
    return false;
  }
  if (!any_unsafe) {
    // Every direction is free: keep the nominal direction.
    best_angle = 0.0f;
    return true;
  }
  // Find the longest contiguous (circular) sector of safe angles and pick
  // its center. This keeps the chosen motion direction away from obstacles.
  int best_start = -1;
  int best_len = 0;
  for (int i = 0; i < count; ++i) {
    if (!safe[static_cast<size_t>(i)] ||
      safe[static_cast<size_t>((i - 1 + count) % count)])
    {
      continue;
    }
    int len = 0;
    while (len < count && safe[static_cast<size_t>((i + len) % count)]) {
      ++len;
    }
    if (len > best_len) {
      best_len = len;
      best_start = i;
    }
  }
  if (best_start < 0) {
    return false;
  }
  double center = static_cast<double>(start_angle) +
    (static_cast<double>(best_start) + (best_len - 1) * 0.5) *
    static_cast<double>(angle_increment);
  while (center > M_PI) {
    center -= 2.0 * M_PI;
  }
  while (center < -M_PI) {
    center += 2.0 * M_PI;
  }
  best_angle = static_cast<float>(center);

  if (visualize_) {
    const float first_safe = start_angle + best_start * angle_increment;
    visualize(pose, radius, first_safe, first_safe + best_len * angle_increment);
  }
  return true;
}

std::vector<geometry_msgs::msg::Point> BackUpFreeSpace::gatherFreePoints(
  const nav2_msgs::msg::Costmap & costmap, geometry_msgs::msg::Pose2D pose, float radius)
{
  std::vector<geometry_msgs::msg::Point> results;
  for (unsigned int i = 0; i < costmap.metadata.size_x; i++) {
    for (unsigned int j = 0; j < costmap.metadata.size_y; j++) {
      auto idx = i + j * costmap.metadata.size_x;
      auto x = i * costmap.metadata.resolution + costmap.metadata.origin.position.x;
      auto y = j * costmap.metadata.resolution + costmap.metadata.origin.position.y;
      if (std::hypot(x - pose.x, y - pose.y) <= radius && costmap.data[idx] == 0) {
        geometry_msgs::msg::Point p;
        p.x = x;
        p.y = y;
        results.push_back(p);
      }
    }
  }
  return results;
}

void BackUpFreeSpace::visualize(
  geometry_msgs::msg::Pose2D pose, float radius, float first_safe_angle, float last_unsafe_angle)
{
  visualization_msgs::msg::MarkerArray markers;

  visualization_msgs::msg::Marker sector_marker;
  sector_marker.header.frame_id = global_frame_;
  sector_marker.header.stamp = clock_->now();
  sector_marker.ns = "direction";
  sector_marker.id = 0;
  sector_marker.type = visualization_msgs::msg::Marker::TRIANGLE_LIST;
  sector_marker.action = visualization_msgs::msg::Marker::ADD;
  sector_marker.scale.x = 1.0;
  sector_marker.scale.y = 1.0;
  sector_marker.scale.z = 1.0;
  sector_marker.color.r = 0.0f;
  sector_marker.color.g = 1.0f;
  sector_marker.color.b = 0.0f;
  sector_marker.color.a = 0.2f;

  const float angle_step = 0.05f;
  for (float angle = first_safe_angle; angle <= last_unsafe_angle; angle += angle_step) {
    const float next_angle = std::min(angle + angle_step, last_unsafe_angle);

    geometry_msgs::msg::Point origin;
    origin.x = pose.x;
    origin.y = pose.y;
    origin.z = 0.0;

    geometry_msgs::msg::Point p1;
    p1.x = pose.x + radius * std::cos(angle);
    p1.y = pose.y + radius * std::sin(angle);
    p1.z = 0.0;

    geometry_msgs::msg::Point p2;
    p2.x = pose.x + radius * std::cos(next_angle);
    p2.y = pose.y + radius * std::sin(next_angle);
    p2.z = 0.0;

    sector_marker.points.push_back(origin);
    sector_marker.points.push_back(p1);
    sector_marker.points.push_back(p2);
  }
  markers.markers.push_back(sector_marker);

  auto create_arrow = [&](float angle, int id, float r, float g, float b) {
    visualization_msgs::msg::Marker arrow;
    arrow.header.frame_id = global_frame_;
    arrow.header.stamp = clock_->now();
    arrow.ns = "direction";
    arrow.id = id;
    arrow.type = visualization_msgs::msg::Marker::ARROW;
    arrow.action = visualization_msgs::msg::Marker::ADD;
    arrow.scale.x = 0.05;
    arrow.scale.y = 0.1;
    arrow.scale.z = 0.1;
    arrow.color.r = r;
    arrow.color.g = g;
    arrow.color.b = b;
    arrow.color.a = 1.0;

    geometry_msgs::msg::Point start;
    start.x = pose.x;
    start.y = pose.y;
    start.z = 0.0;

    geometry_msgs::msg::Point end;
    end.x = start.x + radius * std::cos(angle);
    end.y = start.y + radius * std::sin(angle);
    end.z = 0.0;

    arrow.points.push_back(start);
    arrow.points.push_back(end);
    return arrow;
  };

  markers.markers.push_back(create_arrow(first_safe_angle, 1, 0.0f, 0.0f, 1.0f));
  markers.markers.push_back(create_arrow(last_unsafe_angle, 2, 0.0f, 0.0f, 1.0f));

  const float best_angle = (first_safe_angle + last_unsafe_angle) / 2.0f;
  markers.markers.push_back(create_arrow(best_angle, 3, 0.0f, 1.0f, 0.0f));

  marker_pub_->publish(markers);
}

}  // namespace pb_nav2_behaviors

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(pb_nav2_behaviors::BackUpFreeSpace, nav2_core::Behavior)

#include "guidance_filter.hpp"
#include <mutex>
#include <cmath>
#include <utility>
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

PLUGINLIB_EXPORT_CLASS(guidance_filter::GuidanceFilter,
                       nav2_costmap_2d::Layer)

namespace guidance_filter
{

void GuidanceFilter::declareParameters()
{
  auto node = node_.lock();
  if (!node) { return; }

  nav2_util::declare_parameter_if_not_declared(
    node, "buffer_radius", rclcpp::ParameterValue(5));
  nav2_util::declare_parameter_if_not_declared(
    node, "surround_cost", rclcpp::ParameterValue(5));
}

void GuidanceFilter::initializeFilter(
  const std::string & filter_info_topic)
{
  RCLCPP_INFO(logger_, "GuidanceFilter: initializing on topic '%s'",
              filter_info_topic.c_str());

  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("GuidanceFilter: unable to lock node_");
  }

  global_frame_ = layered_costmap_->getGlobalFrameID();

  declareParameters();

  buffer_radius_ = node->get_parameter("buffer_radius").as_int();
  surround_cost_ = static_cast<unsigned char>(
    node->get_parameter("surround_cost").as_int());

  RCLCPP_INFO(logger_, "GuidanceFilter: buffer_radius=%d, surround_cost=%d",
              buffer_radius_, static_cast<int>(surround_cost_));

  auto qos = rclcpp::QoS(1).transient_local().reliable();
  filter_info_sub_ = node->create_subscription<nav2_msgs::msg::CostmapFilterInfo>(
    filter_info_topic, qos,
    std::bind(&GuidanceFilter::filterInfoCallback, this, std::placeholders::_1));
}

void GuidanceFilter::filterInfoCallback(
  nav2_msgs::msg::CostmapFilterInfo::SharedPtr msg)
{
  auto node = node_.lock();
  if (!node) { return; }

  mask_topic_ = msg->filter_mask_topic;

  auto qos = rclcpp::QoS(1).transient_local().reliable();
  mask_sub_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
    mask_topic_, qos,
    std::bind(&GuidanceFilter::maskCallback, this, std::placeholders::_1));

  RCLCPP_INFO(logger_, "GuidanceFilter: subscribed to mask topic '%s'",
              mask_topic_.c_str());
}

void GuidanceFilter::maskCallback(
  nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  std::lock_guard<std::recursive_mutex> lock(*getMutex());
  filter_mask_ = msg;
  has_updated_data_ = true;

  mask_width_ = msg->info.width;
  mask_height_ = msg->info.height;

  computeDilatedMask();

  RCLCPP_INFO(logger_, "GuidanceFilter: received mask %ux%u, dilated with radius=%d",
              msg->info.width, msg->info.height, buffer_radius_);
}

void GuidanceFilter::computeDilatedMask()
{
  const size_t size = static_cast<size_t>(mask_width_) * mask_height_;
  dilated_mask_.assign(size, CellType::OUTSIDE);

  std::queue<std::pair<unsigned int, int>> bfs;

  for (unsigned int my = 0; my < mask_height_; ++my) {
    for (unsigned int mx = 0; mx < mask_width_; ++mx) {
      const size_t idx = static_cast<size_t>(my) * mask_width_ + mx;
      if (filter_mask_->data[idx] == 0) {
        dilated_mask_[idx] = CellType::GUIDANCE;
        bfs.push({static_cast<unsigned int>(idx), 0});
      }
    }
  }

  const int dx4[] = {-1, 1, 0, 0};
  const int dy4[] = {0, 0, -1, 1};

  while (!bfs.empty()) {
    auto [cell_idx, dist] = bfs.front();
    bfs.pop();

    if (dist >= buffer_radius_) { continue; }

    const unsigned int cx = cell_idx % mask_width_;
    const unsigned int cy = cell_idx / mask_width_;

    for (int d = 0; d < 4; ++d) {
      const int nx = static_cast<int>(cx) + dx4[d];
      const int ny = static_cast<int>(cy) + dy4[d];
      if (nx < 0 || ny < 0 ||
          static_cast<unsigned int>(nx) >= mask_width_ ||
          static_cast<unsigned int>(ny) >= mask_height_) {
        continue;
      }

      const size_t nidx = static_cast<size_t>(ny) * mask_width_ + nx;
      if (dilated_mask_[nidx] == CellType::OUTSIDE) {
        dilated_mask_[nidx] = CellType::BUFFER;
        bfs.push({static_cast<unsigned int>(nidx), dist + 1});
      }
    }
  }
}

bool GuidanceFilter::worldToMask(
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr mask,
  double wx, double wy,
  unsigned int & mx, unsigned int & my) const
{
  const double ox = mask->info.origin.position.x;
  const double oy = mask->info.origin.position.y;
  const double res = mask->info.resolution;

  if (res <= 0.0) { return false; }

  const double dx = wx - ox;
  const double dy = wy - oy;
  if (dx < 0.0 || dy < 0.0) { return false; }

  mx = static_cast<unsigned int>(dx / res);
  my = static_cast<unsigned int>(dy / res);

  return mx < mask->info.width && my < mask->info.height;
}

void GuidanceFilter::updateBounds(
  double robot_x, double robot_y, double robot_yaw,
  double * min_x, double * min_y,
  double * max_x, double * max_y)
{
  nav2_costmap_2d::CostmapFilter::updateBounds(
    robot_x, robot_y, robot_yaw, min_x, min_y, max_x, max_y);

  std::lock_guard<std::recursive_mutex> lock(*getMutex());
  if (has_updated_data_ && filter_mask_) {
    const double res = filter_mask_->info.resolution;
    const double ox = filter_mask_->info.origin.position.x;
    const double oy = filter_mask_->info.origin.position.y;
    *min_x = std::min(*min_x, ox);
    *min_y = std::min(*min_y, oy);
    *max_x = std::max(*max_x, ox + mask_width_ * res);
    *max_y = std::max(*max_y, oy + mask_height_ * res);
    has_updated_data_ = false;
  }
}

void GuidanceFilter::process(
  nav2_costmap_2d::Costmap2D & master_grid,
  int min_i, int min_j, int max_i, int max_j,
  const geometry_msgs::msg::Pose2D & /*pose*/)
{
  if (!filter_mask_ || !enabled_) {
    return;
  }

  std::lock_guard<std::recursive_mutex> lock(*getMutex());

  unsigned char * master_array = master_grid.getCharMap();

  const std::string mask_frame = filter_mask_->header.frame_id;
  const bool same_frame = (mask_frame == global_frame_);

  geometry_msgs::msg::TransformStamped transform;
  if (!same_frame) {
    try {
      transform = tf_->lookupTransform(
        mask_frame, global_frame_, tf2::TimePointZero, transform_tolerance_);
    } catch (tf2::TransformException & ex) {
      RCLCPP_WARN(logger_, "GuidanceFilter: TF failed: %s", ex.what());
      return;
    }
  }

  for (int j = min_j; j < max_j; j++) {
    for (int i = min_i; i < max_i; i++) {
      double wx, wy;
      master_grid.mapToWorld(i, j, wx, wy);

      double msk_wx = wx, msk_wy = wy;
      if (!same_frame) {
        const auto & t = transform.transform;
        double yaw = tf2::getYaw(t.rotation);
        double cos_theta = std::cos(yaw);
        double sin_theta = std::sin(yaw);
        double tx = t.translation.x;
        double ty = t.translation.y;
        msk_wx = cos_theta * wx - sin_theta * wy + tx;
        msk_wy = sin_theta * wx + cos_theta * wy + ty;
      }

      unsigned int mx, my;
      if (!worldToMask(filter_mask_, msk_wx, msk_wy, mx, my)) {
        continue;
      }

      const size_t mask_index = static_cast<size_t>(my) * mask_width_ + mx;
      if (dilated_mask_.empty() || dilated_mask_[mask_index] != CellType::BUFFER) {
        continue;
      }

      unsigned int master_index = master_grid.getIndex(i, j);
      if (master_array[master_index] == nav2_costmap_2d::FREE_SPACE) {
        master_array[master_index] = surround_cost_;
      }
    }
  }
}

void GuidanceFilter::resetFilter()
{
  std::lock_guard<std::recursive_mutex> lock(*getMutex());
  filter_info_sub_.reset();
  mask_sub_.reset();
  filter_mask_.reset();
  dilated_mask_.clear();
  RCLCPP_INFO(logger_, "GuidanceFilter: reset");
}

}  // namespace guidance_filter

#ifndef TURTLELIB_CIRCLE_DETECTION_HPP_INCLUDE_GUARD
#define TURTLELIB_CIRCLE_DETECION_INCLUDE_GUARD
/// \brief Functions to cluster data and fit circles from LIDAR data
/// NOTE: Include any needed header files here
#include "vector"
#include "cmath"
#include "utility"
#include "turtlelib/geometry2d.hpp"
namespace turtlelib
{

constexpr double min_cluster_width = 0.01;
constexpr double max_cluster_width = 0.1;
std::vector<std::vector<Point2D>> cluster(
  const std::vector<float> & range,
  const std::vector<float> & bearing, double threshold);

std::vector<std::vector<double>> fit_circle(const std::vector<std::vector<Point2D>> & clusters, double expected_radius = 0.038);

bool classify_circle(const std::vector<Point2D> & cluster);

}

#endif

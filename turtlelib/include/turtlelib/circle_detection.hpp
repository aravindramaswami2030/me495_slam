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

constexpr double min_cluster_width = 0.01; // minimum allowable width of a cluster
constexpr double max_cluster_width = 0.1; // maximum allowable width of a cluster

/// \brief Clusters lidar points based on proximity. Groups sequential lidar points into clusters based on a distance threshold
/// between neighboring points in Cartesian space.
///
/// \param range Vector of range measurements from the lidar.
/// \param bearing Vector of corresponding bearing angles for each range measurement.
/// \param threshold Maximum distance between consecutive points to be considered in the same cluster.
///
/// \return A vector of clusters, where each cluster is point object.
std::vector<std::vector<Point2D>> cluster(
  const std::vector<float> & range,
  const std::vector<float> & bearing,
  double threshold);


/// \brief Fits circles to clusters of 2D points. Applies an algebraic circle fitting algorithm to each cluster to estimate
/// the center and radius of circular landmarks. Clusters that do not meet
/// radius constraints will be rejected. 
///
/// \param clusters A vector of point clusters, where each cluster contains 2D points.
/// \param expected_radius Expected radius of the circular landmarks (used for filtering) Set to 0.0 if you want to let any circle pass.
///
/// \return A vector of detected circles, where each circle is represented as {x_center, y_center, radius}.
std::vector<std::vector<double>> fit_circle(
  const std::vector<std::vector<Point2D>> & clusters,
  double expected_radius = 0.038);


/// \brief Determines whether a cluster corresponds to a circular landmark.
///
/// \param cluster A vector of 2D points representing a single cluster.
///
/// \return True if the cluster is classified as a circle, false otherwise.
bool classify_circle(const std::vector<Point2D> & cluster);
}
#endif

/**
 * @file lanelet_fine_centerline.hpp
 * @brief toolset for creating a fine centerline. Extracted from Autoware.auto
 * @version 0.1 
 * 
 */
#pragma once

#include <chrono>
#include <functional>

#include <utility>
#include <algorithm>
#include <limits>
#include <memory>
#include <string>
#include <vector>
#include <unordered_set>
#include <cmath>


#include <lanelet2_core/primitives/Lanelet.h>
#include <lanelet2_io/Io.h>
#include <lanelet2_projection/UTM.h>
#include <lanelet2_routing/Route.h>
#include <lanelet2_routing/RoutingCost.h>
#include <lanelet2_routing/RoutingGraph.h>
#include <lanelet2_routing/RoutingGraphContainer.h>
#include <lanelet2_traffic_rules/TrafficRulesFactory.h>

#include <lanelet2_io/io_handlers/OsmHandler.h>

#include <boost/optional/optional_io.hpp>

namespace FHAC
{
namespace lanelet2_route_planner
{

std::vector<double> calculateSegmentDistances(const ConstLineString3d & line_string)
{
  std::vector<double> segment_distances;
  segment_distances.reserve(line_string.size() - 1);

  for (size_t i = 1; i < line_string.size(); ++i) {
    const auto distance = geometry::distance(line_string[i], line_string[i - 1]);
    segment_distances.push_back(distance);
  }

  return segment_distances;
}


std::vector<double> calculateAccumulatedLengths(const ConstLineString3d & line_string)
{
  const auto segment_distances = calculateSegmentDistances(line_string);

  std::vector<double> accumulated_lengths{0};
  accumulated_lengths.reserve(segment_distances.size() + 1);
  std::partial_sum(
    std::begin(segment_distances), std::end(segment_distances),
    std::back_inserter(accumulated_lengths));

  return accumulated_lengths;
}

std::pair<size_t, size_t> findNearestIndexPair(
  const std::vector<double> & accumulated_lengths, const double target_length)
{
  // List size
  const auto N = accumulated_lengths.size();

  // Front
  if (target_length < accumulated_lengths.at(1)) {
    return std::make_pair(0, 1);
  }

  // Back
  if (target_length > accumulated_lengths.at(N - 2)) {
    return std::make_pair(N - 2, N - 1);
  }

  // Middle
  for (size_t i = 1; i < N; ++i) {
    if (
      accumulated_lengths.at(i - 1) <= target_length &&
      target_length <= accumulated_lengths.at(i))
    {
      return std::make_pair(i - 1, i);
    }
  }

  // Throw an exception because this never happens
  throw std::runtime_error(
          "findNearestIndexPair(): No nearest point found.");
}


std::vector<BasicPoint3d> resamplePoints(
  const ConstLineString3d & line_string, const int32_t num_segments)
{
  // Calculate length
  const auto line_length = geometry::length(line_string); //todo same value as below?

  // Calculate accumulated lengths
  const auto accumulated_lengths = calculateAccumulatedLengths(line_string); //todo same value as above?

  // Create each segment
  std::vector<BasicPoint3d> resampled_points;
  for (auto i = 0; i <= num_segments; ++i) {
    // Find two nearest points
    const double target_length = (static_cast<double>(i) / num_segments) * static_cast<double>(line_length);
    const auto index_pair = findNearestIndexPair(accumulated_lengths, target_length);

    // Apply linear interpolation
    const BasicPoint3d back_point = line_string[index_pair.first];
    const BasicPoint3d front_point = line_string[index_pair.second];
    const auto direction_vector = (front_point - back_point);

    const auto back_length = accumulated_lengths.at(index_pair.first);
    const auto front_length = accumulated_lengths.at(index_pair.second);
    const auto segment_length = front_length - back_length;
    const auto target_point =
      back_point + (direction_vector * (target_length - back_length) / segment_length);

    // Add to list
    resampled_points.emplace_back(target_point);
  }

  return resampled_points;
}

LineString3d generateFineCenterline(
  const ConstLanelet & lanelet_obj, const double resolution)
{

    // Get length of longer border
    const double left_length = static_cast<double>(geometry::length(lanelet_obj.leftBound()));
    const double right_length = static_cast<double>(geometry::length(lanelet_obj.rightBound()));
    const double longer_distance = (left_length > right_length) ? left_length : right_length;
    const int32_t num_segments = std::max(static_cast<int32_t>(ceil(longer_distance / resolution)), 1);

    // Resample points
    const auto left_points = resamplePoints(lanelet_obj.leftBound(), num_segments);
    const auto right_points = resamplePoints(lanelet_obj.rightBound(), num_segments);

    // Create centerline
    LineString3d centerline(utils::getId());
    for (size_t i = 0; i < static_cast<size_t>(num_segments + 1); i++) {
        // Add ID for the average point of left and right
        const auto center_basic_point = (right_points.at(i) + left_points.at(i)) / 2.0;
        const Point3d center_point(
        utils::getId(), center_basic_point.x(), center_basic_point.y(), center_basic_point.z());
        centerline.push_back(center_point);
    }

    return centerline;
}

} // namespace lanelet2_route_planner

} // namespace FHAC
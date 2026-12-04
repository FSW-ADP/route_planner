/**
 * @file lanelet_map_visualization.hpp
 * @brief toolset for visualizing Lanelets in Rviz. Extracted from Autoware.auto
 * @version 0.1 
 * 
 */
#pragma once
#include "../include/route_planner_component.hpp"

#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/point32.hpp>
#include <geometry_msgs/msg/polygon.hpp>
#include <rclcpp/rclcpp.hpp>

#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_core/primitives/Point.h>
#include <lanelet2_core/primitives/LineString.h>
#include <lanelet2_core/primitives/Polygon.h>
#include <lanelet2_core/utility/Units.h>

#include <chrono>
#include <unordered_set>
#include <memory>
#include <string>
#include <cmath>
#include <vector>

#include <lanelet2_io/io_handlers/Serialize.h>

#include <boost/archive/binary_iarchive.hpp>
#include <boost/archive/binary_oarchive.hpp>

#include <algorithm>
#include <limits>
#include <memory>
#include <string>
#include <vector>
#include <unordered_set>


namespace FHAC
{
    namespace lanelet2_route_planner
    {
        namespace visualization
        {

            geometry_msgs::msg::Polygon lanelet2Polygon(const ConstLanelet & ll);
            geometry_msgs::msg::Polygon area2Polygon(const ConstArea & area);
            std::vector<geometry_msgs::msg::Polygon> polygon2Triangle(const geometry_msgs::msg::Polygon & polygon);

            ConstLanelets getConstLaneletLayer(const std::shared_ptr<LaneletMap> & ll_map)
            {
                ConstLanelets lanelets;
                for (auto li = ll_map->laneletLayer.begin(); li != ll_map->laneletLayer.end(); ++li) {
                    lanelets.push_back(*li);
                }

                return lanelets;
            }

            double distance_two_points_3d(const geometry_msgs::msg::Point & a, const geometry_msgs::msg::Point & b) {
                return sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z));
            }

            void insertMarkerArray(
                    visualization_msgs::msg::MarkerArray & a1,
                    const visualization_msgs::msg::MarkerArray & a2)
            {
                if (!a2.markers.empty()) {
                    a1.markers.insert(a1.markers.end(), a2.markers.begin(), a2.markers.end());
                }
            }


            template<typename T>
            bool exists(const std::unordered_set<T> & set, const T & element)
            {
                return std::find(set.begin(), set.end(), element) != set.end();
            }

            void setColor(
                    std_msgs::msg::ColorRGBA * cl,
                    const float & r, const float & g, const float & b, const float & a)
            {
                cl->r = r;
                cl->g = g;
                cl->b = b;
                cl->a = a;
            }

            void setMarkerHeader(
                    visualization_msgs::msg::Marker * m,
                    const int32_t & id,
                    const rclcpp::Time & t,
                    const std::string & frame_id,
                    const std::string & ns,
                    const std_msgs::msg::ColorRGBA & c,
                    const int32_t & action,
                    const int32_t & type,
                    const float & scale)
            {
                m->header.frame_id = frame_id;
                m->header.stamp = t;
                m->ns = ns;
                m->action = action;
                m->type = type;

                m->id = id;
                m->scale.x = scale;
                m->scale.y = scale;
                m->scale.z = scale;
                m->color = c;
            }

            visualization_msgs::msg::Marker lineString2Marker(
                    const rclcpp::Time & t,
                    const ConstLineString3d & ls,
                    const std::string & frame_id, const std::string & ns, const std_msgs::msg::ColorRGBA & c,
                    const float & lss,
                    const int pDimensions)
            {
                visualization_msgs::msg::Marker line_strip;
                setMarkerHeader(
                        &line_strip, static_cast<int32_t>(ls.id()), t, frame_id, ns, c,
                        visualization_msgs::msg::Marker::ADD,
                        visualization_msgs::msg::Marker::LINE_STRIP,
                        lss);

                for (auto i = ls.begin(); i != ls.end(); ++i) {
                    geometry_msgs::msg::Point p;
                    p.x = i->x();
                    p.y = i->y();
                    if (pDimensions == 3){
                        p.z = i->z();
                    } else {
                        p.z = 0.0;
                    }
                    line_strip.points.push_back(p);
                }
                return line_strip;
            }

            visualization_msgs::msg::MarkerArray laneletsBoundaryAsMarkerArray(
                    const rclcpp::Time & t,
                    const ConstLanelets & lanelets,
                    const std_msgs::msg::ColorRGBA & c,
                    const bool & viz_centerline,
                    const std::string& ns,
                    const int pDimensions)
            {
                int marker_id = 1;
                std::unordered_set<long> added;
                visualization_msgs::msg::MarkerArray marker_array;
                marker_array.markers.emplace_back();
                marker_array.markers.back().action = visualization_msgs::msg::Marker::DELETEALL;

                visualization_msgs::msg::Marker no_stop_line_list;
                no_stop_line_list.action = visualization_msgs::msg::Marker::ADD;
                no_stop_line_list.type = visualization_msgs::msg::Marker::LINE_LIST;
                no_stop_line_list.header.frame_id = ns+"base_link";
                no_stop_line_list.ns = "no_stop_";
                no_stop_line_list.id = marker_id++;
                no_stop_line_list.scale.x = 0.2;
                no_stop_line_list.color.a = 1.0;
                no_stop_line_list.color.r = 1.0;
                no_stop_line_list.color.g = 1.0;
                no_stop_line_list.color.b = 1.0;

                for (auto & lanelet : lanelets) {
                    float lss = 0.05f;
                    ConstLineString3d left_ls = lanelet.leftBound();
                    ConstLineString3d right_ls = lanelet.rightBound();
                    ConstLineString3d center_ls = lanelet.centerline();

                    for (auto & attribute: lanelet.attributes()) {
                        if (attribute.first == "no_stop") {
                            no_stop_line_list.ns += attribute.second.value(); // todo still not currently, but at least nod doubles error anymore ...
                            geometry_msgs::msg::Point l;
                            geometry_msgs::msg::Point r;
                            l.x = lanelet.leftBound().front().x();
                            l.y = lanelet.leftBound().front().y();
                            r.x = lanelet.rightBound().front().x();
                            r.y = lanelet.rightBound().front().y();
                            if (pDimensions == 3){
                                l.z = lanelet.leftBound().front().z();
                                r.z = lanelet.rightBound().front().z();
                            }
                            no_stop_line_list.points.push_back(l);
                            no_stop_line_list.points.push_back(r);
                            marker_array.markers.push_back(no_stop_line_list);
                            break;
                        }
                    }

                    visualization_msgs::msg::Marker left_line_strip, right_line_strip;
                    //if (!exists(added, left_ls.id())) {
                        left_line_strip = lineString2Marker(t, left_ls, ns+"base_link", "left_lane_bound", c, lss, pDimensions);
                        for (auto & attribute: left_ls.attributes()) {
                            if (attribute.second == "dashed") {
                                left_line_strip.type = visualization_msgs::msg::Marker::LINE_LIST;
                                const double distance = distance_two_points_3d(left_line_strip.points.back(), left_line_strip.points.front());
                                int number_of_points = static_cast<int>(distance) / 4;
                                if (number_of_points % 2 == 0) { ++number_of_points;}
                                const auto left_points = resamplePoints(left_ls, number_of_points);
                                left_line_strip.points.resize(left_points.size());
                                for (uint i = 0; i < left_points.size(); ++i) {
                                    left_line_strip.points.at(i).x = left_points.at(i).x();
                                    left_line_strip.points.at(i).y = left_points.at(i).y();
                                    left_line_strip.points.at(i).z = left_points.at(i).z();
                                }
                                break;
                            } if (attribute.second == "road_border") {
                                left_line_strip.scale.x = 0.1f;
                                left_line_strip.scale.y = 0.1f;
                                left_line_strip.scale.z = 0.1f;
                                break;
                            }
                        }
                        marker_array.markers.push_back(left_line_strip);
                        added.insert(left_ls.id());
                    //}
                    //if (!exists(added, right_ls.id())) {
                        right_line_strip = lineString2Marker(
                                t, right_ls, ns+"base_link", "right_lane_bound", c, lss, pDimensions);
                        for (auto & attribute: right_ls.attributes()) {
                            if (attribute.second == "dashed") {
                                right_line_strip.type = visualization_msgs::msg::Marker::LINE_LIST;
                                double distance = distance_two_points_3d(right_line_strip.points.back(), right_line_strip.points.front());
                                int number_of_points = static_cast<int>(distance) / 4;
                                if (number_of_points % 2 == 0) { ++number_of_points;}
                                const auto right_points = resamplePoints(right_ls, number_of_points);
                                right_line_strip.points.resize(right_points.size());
                                for (uint i = 0; i < right_points.size(); ++i) {
                                    right_line_strip.points.at(i).x = right_points.at(i).x();
                                    right_line_strip.points.at(i).y = right_points.at(i).y();
                                    right_line_strip.points.at(i).z = right_points.at(i).z();
                                }
                                break;
                            }
                            if (attribute.second == "road_border") {
                                right_line_strip.scale.x = 0.1f;
                                right_line_strip.scale.y = 0.1f;
                                right_line_strip.scale.z = 0.1f;
                                break;
                            }
                        }
                        marker_array.markers.push_back(right_line_strip);
                        added.insert(right_ls.id());
                    //}
                    if (viz_centerline && !exists(added, center_ls.id())) {
                        visualization_msgs::msg::Marker center_line_strip;
                        center_line_strip = lineString2Marker(
                                t, center_ls, ns+"base_link", "center_lane_line",
                                c, std::max(lss * 0.1f, 0.01f), pDimensions);
                        marker_array.markers.push_back(center_line_strip);
                        added.insert(center_ls.id());
                    }
                }
                return marker_array;
            }

            visualization_msgs::msg::Marker basicPolygon2Marker(
                    const rclcpp::Time & t,
                    const int32_t & line_id,
                    const BasicPolygon3d & pg,
                    const std::string & frame_id,
                    const std::string & ns,
                    const std_msgs::msg::ColorRGBA & c,
                    const float & lss)
            {
                visualization_msgs::msg::Marker line_strip;
                setMarkerHeader(
                        &line_strip, line_id, t, frame_id, ns, c,
                        visualization_msgs::msg::Marker::ADD,
                        visualization_msgs::msg::Marker::LINE_STRIP,
                        lss);

                for (auto i = pg.begin(); i != pg.end(); i++) {
                    geometry_msgs::msg::Point p;
                    p.x = (*i).x();
                    p.y = (*i).y();
                    p.z = (*i).z();
                    line_strip.points.push_back(p);
                }
                geometry_msgs::msg::Point pb;
                auto i = pg.begin();
                pb.x = (*i).x();
                pb.y = (*i).y();
                pb.z = (*i).z();
                line_strip.points.push_back(pb);
                return line_strip;
            }

            visualization_msgs::msg::MarkerArray areasBoundaryAsMarkerArray(
                    const rclcpp::Time & t,
                    const std::string & ns,
                    const Areas & areas,
                    const std_msgs::msg::ColorRGBA & c, const std::string &ns_node)
            {
                int pg_count = 0;
                float lss = 0.05f;
                visualization_msgs::msg::MarkerArray marker_array;
                for (auto area : areas) {
                    lanelet::CompoundPolygon3d cpg = area.outerBoundPolygon();
                    lanelet::BasicPolygon3d bpg = cpg.basicPolygon();

                    visualization_msgs::msg::Marker line_strip = basicPolygon2Marker(
                            t, pg_count, bpg, ns_node+"base_link", ns, c,
                            lss);
                    marker_array.markers.push_back(line_strip);
                    pg_count++;
                }
                return marker_array;
            }

            visualization_msgs::msg::MarkerArray polygonsBoundaryAsMarkerArray(
                    const rclcpp::Time & t, const std::string & ns,
                    const Polygons3d & polygons, const std_msgs::msg::ColorRGBA & c, const std::string &ns_node)
            {
                int32_t pg_count = 0;
                float lss = 0.05f;
                visualization_msgs::msg::MarkerArray marker_array;
                for (auto poly : polygons) {
                    lanelet::BasicPolygon3d bpg = poly.basicPolygon();
                    visualization_msgs::msg::Marker line_strip = basicPolygon2Marker(
                            t, pg_count, bpg, ns_node+"base_link", ns, c,
                            lss);
                    marker_array.markers.push_back(line_strip);
                    pg_count++;
                }
                return marker_array;
            }

            visualization_msgs::msg::Marker bbox2Marker(
                    const rclcpp::Time & t, const int32_t & line_id, const double lower[], const double upper[],
                    const std::string & frame_id, const std::string & ns,
                    const std_msgs::msg::ColorRGBA & c, const float & lss)
            {
                visualization_msgs::msg::Marker line_strip;
                setMarkerHeader(
                        &line_strip, line_id, t, frame_id, ns, c,
                        visualization_msgs::msg::Marker::ADD,
                        visualization_msgs::msg::Marker::LINE_STRIP,
                        lss);

                geometry_msgs::msg::Point bl, br, tl, tr;
                bl.x = lower[0]; bl.y = lower[0]; bl.z = 0.0;
                br.x = upper[0]; br.y = lower[0]; br.z = 0.0;
                tl.x = lower[0]; tl.y = upper[0]; tl.z = 0.0;
                tr.x = upper[0]; tr.y = upper[0]; tr.z = 0.0;

                line_strip.points.push_back(bl);
                line_strip.points.push_back(br);
                line_strip.points.push_back(tr);
                line_strip.points.push_back(tl);
                line_strip.points.push_back(bl);
                return line_strip;
            }

            visualization_msgs::msg::MarkerArray boundingBoxAsMarkerArray(
                    const rclcpp::Time & t,
                    const std::string & ns, const double upper[], const double lower[],
                    const std_msgs::msg::ColorRGBA & c, const std::string &ns_node)
            {
                float lss = 0.2f;
                visualization_msgs::msg::MarkerArray marker_array;
                visualization_msgs::msg::Marker line_strip = bbox2Marker(t, 0, upper, lower, ns_node+"base_link", ns, c, lss);
                marker_array.markers.push_back(line_strip);
                return marker_array;
            }

            geometry_msgs::msg::Point toGeomMsgPt(const geometry_msgs::msg::Point32 & src)
            {
                geometry_msgs::msg::Point dst;
                dst.x = static_cast<float>(src.x);
                dst.y = static_cast<float>(src.y);
                dst.z = static_cast<float>(src.z);
                return dst;
            }

            geometry_msgs::msg::Point32 toGeomMsgPt32(const BasicPoint3d & src)
            {
                geometry_msgs::msg::Point32 dst;
                dst.x = static_cast<float>(src.x());
                dst.y = static_cast<float>(src.y());
                dst.z = static_cast<float>(src.z());
                return dst;
            }
            void adjacentPoints(
                    const size_t i, const size_t N,
                    const geometry_msgs::msg::Polygon poly,
                    geometry_msgs::msg::Point32 * p0,
                    geometry_msgs::msg::Point32 * p1,
                    geometry_msgs::msg::Point32 * p2)
            {
                *p1 = poly.points[i];
                if (i == 0) {
                    *p0 = poly.points[N - 1];
                } else {
                    *p0 = poly.points[i - 1];
                }
                if (i < N - 1) {
                    *p2 = poly.points[i + 1];
                } else {
                    *p2 = poly.points[0];
                }
            }

            std::vector<geometry_msgs::msg::Polygon> lanelet2Triangle(
                    const ConstLanelet & ll)
            {
                geometry_msgs::msg::Polygon ls_poly = lanelet2Polygon(ll);
                return polygon2Triangle(ls_poly);
            }

            std::vector<geometry_msgs::msg::Polygon> area2Triangle(
                    const Area & area)
            {
                geometry_msgs::msg::Polygon ls_poly = area2Polygon(area);
                return polygon2Triangle(ls_poly);
            }

// Is angle AOB less than 180?
// https://qiita.com/fujii-kotaro/items/a411f2a45627ed2f156e
            bool isAcuteAngle(
                    const geometry_msgs::msg::Point32 & vertex_a,
                    const geometry_msgs::msg::Point32 & vertex_o,
                    const geometry_msgs::msg::Point32 & vertex_b)
            {
                return (vertex_a.x - vertex_o.x) * (vertex_b.y - vertex_o.y) -
                       (vertex_a.y - vertex_o.y) * (vertex_b.x - vertex_o.x) >= 0;
            }

// https://qiita.com/fujii-kotaro/items/a411f2a45627ed2f156e
            bool isWithinTriangle(
                    const geometry_msgs::msg::Point32 & vertex_a,
                    const geometry_msgs::msg::Point32 & vertex_b,
                    const geometry_msgs::msg::Point32 & vertex_c,
                    const geometry_msgs::msg::Point32 & pt)
            {
                double c1 = (vertex_b.x - vertex_a.x) * (pt.y - vertex_b.y) -
                            (vertex_b.y - vertex_a.y) * (pt.x - vertex_b.x);
                double c2 = (vertex_c.x - vertex_b.x) * (pt.y - vertex_c.y) -
                            (vertex_c.y - vertex_b.y) * (pt.x - vertex_c.x);
                double c3 = (vertex_a.x - vertex_c.x) * (pt.y - vertex_a.y) -
                            (vertex_a.y - vertex_c.y) * (pt.x - vertex_a.x);

                return (c1 > 0.0 && c2 > 0.0 && c3 > 0.0) || (c1 < 0.0 && c2 < 0.0 && c3 < 0.0);
            }

            std::vector<geometry_msgs::msg::Polygon> polygon2Triangle(
                    const geometry_msgs::msg::Polygon & polygon)
            {
                std::vector<geometry_msgs::msg::Polygon> triangles;
                geometry_msgs::msg::Polygon poly = polygon;
                size_t num_vertices = poly.points.size();

                std::vector<bool> is_acute_angle;
                is_acute_angle.assign(num_vertices, false);
                for (size_t i = 0; i < num_vertices; i++) {
                    geometry_msgs::msg::Point32 p0, p1, p2;

                    adjacentPoints(i, num_vertices, poly, &p0, &p1, &p2);
                    is_acute_angle.at(i) = isAcuteAngle(p0, p1, p2);
                }
                while (num_vertices >= 3) {
                    size_t clipped_vertex = 0;

                    for (size_t i = 0; i < num_vertices; i++) {
                        bool theta = is_acute_angle.at(i);
                        if (theta == true) {
                            geometry_msgs::msg::Point32 p0, p1, p2;
                            adjacentPoints(i, num_vertices, poly, &p0, &p1, &p2);

                            size_t j_begin = (i + 2) % num_vertices;
                            size_t j_end = (i - 1 + num_vertices) % num_vertices;
                            bool is_ear = true;
                            for (size_t j = j_begin; j != j_end; j = (j + 1) % num_vertices) {
                                if (isWithinTriangle(p0, p1, p2, poly.points.at(j))) {
                                    is_ear = false;
                                    break;
                                }
                            }

                            if (is_ear) {
                                clipped_vertex = i;
                                break;
                            }
                        }
                    }
                    geometry_msgs::msg::Point32 p0, p1, p2;
                    adjacentPoints(clipped_vertex, num_vertices, poly, &p0, &p1, &p2);
                    geometry_msgs::msg::Polygon triangle;
                    triangle.points.push_back(p0);
                    triangle.points.push_back(p1);
                    triangle.points.push_back(p2);
                    triangles.push_back(triangle);
                    auto it = poly.points.begin();
                    std::advance(it, clipped_vertex);
                    poly.points.erase(it);

                    auto it_angle = is_acute_angle.begin();
                    std::advance(it_angle, clipped_vertex);
                    is_acute_angle.erase(it_angle);

                    num_vertices = poly.points.size();
                    if (clipped_vertex == num_vertices) {
                        clipped_vertex = 0;
                    }
                    adjacentPoints(clipped_vertex, num_vertices, poly, &p0, &p1, &p2);
                    is_acute_angle.at(clipped_vertex) = isAcuteAngle(p0, p1, p2);

                    size_t i_prev = (clipped_vertex == 0) ? num_vertices - 1 : clipped_vertex - 1;
                    adjacentPoints(i_prev, num_vertices, poly, &p0, &p1, &p2);
                    is_acute_angle.at(i_prev) = isAcuteAngle(p0, p1, p2);
                }
                return triangles;
            }


            geometry_msgs::msg::Polygon area2Polygon(
                    const lanelet::ConstArea & area)
            {
                geometry_msgs::msg::Polygon polygon;
                polygon.points.clear();
                polygon.points.reserve(area.outerBoundPolygon().size());

                std::transform(
                        area.outerBoundPolygon().begin(),
                        area.outerBoundPolygon().end(),
                        std::back_inserter(polygon.points),
                        [](lanelet::ConstPoint3d pt) {return toGeomMsgPt32(pt.basicPoint());});
                return polygon;
            }

            geometry_msgs::msg::Polygon lanelet2Polygon(
                    const ConstLanelet & ll)
            {
                geometry_msgs::msg::Polygon polygon;

                const lanelet::CompoundPolygon3d & ll_poly = ll.polygon3d();
                polygon.points.clear();
                polygon.points.reserve(ll_poly.size());

                std::transform(
                        ll_poly.begin(),
                        ll_poly.end(),
                        std::back_inserter(polygon.points),
                        [](lanelet::ConstPoint3d pt) {return toGeomMsgPt32(pt.basicPoint());});
                return polygon;
            }

            visualization_msgs::msg::MarkerArray laneletsAsTriangleMarkerArray(
                    const rclcpp::Time & t,
                    const std::string & ns,
                    const ConstLanelets & lanelets,
                    const std_msgs::msg::ColorRGBA & c,
                    const std::string& ns_node,
                    const int pDimensions)
            {
                visualization_msgs::msg::MarkerArray marker_array;
                visualization_msgs::msg::Marker marker;

                if (lanelets.empty()) {
                    return marker_array;
                }

                setMarkerHeader(
                        &marker, 0, t, ns_node+"base_link", ns, c,
                        visualization_msgs::msg::Marker::ADD,
                        visualization_msgs::msg::Marker::TRIANGLE_LIST,
                        1.0);

                for (const auto& ll : lanelets) {
                    std::vector<geometry_msgs::msg::Polygon> triangles = lanelet2Triangle(ll);

                    for (auto tri : triangles) {
                        geometry_msgs::msg::Point tri0[3];

                        for (size_t i = 0; i < 3; i++) {
                            tri0[i] = toGeomMsgPt(tri.points[i]);
                            if (pDimensions == 2){
                                tri0[i].z = 0.0;
                            }
                            marker.points.push_back(tri0[i]);
                            marker.colors.push_back(c);
                        }
                    }
                }
                if (!marker.points.empty()) {
                    marker_array.markers.push_back(marker);
                }

                return marker_array;
            }

            visualization_msgs::msg::MarkerArray areasAsTriangleMarkerArray(
                    const rclcpp::Time & t, const std::string & ns, const lanelet::Areas & areas,
                    const std_msgs::msg::ColorRGBA & c, const std::string ns_node)
            {
                visualization_msgs::msg::MarkerArray marker_array;
                visualization_msgs::msg::Marker marker;

                if (areas.empty()) {
                    return marker_array;
                }

                setMarkerHeader(
                        &marker, 0, t, ns_node+"base_link", ns, c,
                        visualization_msgs::msg::Marker::ADD,
                        visualization_msgs::msg::Marker::TRIANGLE_LIST,
                        1.0);

                for (auto area : areas) {
                    std::vector<geometry_msgs::msg::Polygon> triangles = area2Triangle(area);
                    for (auto tri : triangles) {
                        for (size_t i = 0; i < 3; i++) {
                            marker.points.push_back(toGeomMsgPt(tri.points[i]));
                            marker.colors.push_back(c);
                        }
                    }
                }

                if (!marker.points.empty()) {
                    marker_array.markers.push_back(marker);
                }
                return marker_array;
            }

        } // namespace visualization
    } // namespace lanelet2_route_planner
} // namespace FHAC

// Copyright 2016 Open Source Robotics Foundation, Inc.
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

#include "../include/route_planner_component.hpp"
#include "../include/lanelet_fine_centerline.hpp"
#include "../include/lanelet_map_visualization.hpp"
#include <chrono>
#include <filesystem>
#include <iostream>
#include <memory>
#include <utility>
#include <string>
#include <rclcpp/parameter.hpp>
#include <lanelet2_core/primitives/Lanelet.h>
#include <lanelet2_io/Io.h>
#include <lanelet2_io/io_handlers/Factory.h>
#include <lanelet2_io/io_handlers/Writer.h>
#include <lanelet2_projection/UTM.h>
#include <lanelet2_projection/LocalCartesian.h>
#include <lanelet2_routing/Route.h>
#include <lanelet2_routing/RoutingCost.h>
#include <lanelet2_routing/RoutingGraph.h>
#include <lanelet2_routing/RoutingGraphContainer.h>
#include <lanelet2_traffic_rules/TrafficRulesFactory.h>
#include <lanelet2_core/primitives/BasicRegulatoryElements.h>
#include <lanelet2_core/geometry/BoundingBox.h>
#include <lanelet2_core/geometry/Lanelet.h>
#include <lanelet2_core/geometry/Point.h>
#include <lanelet2_core/primitives/Lanelet.h>
#include <spatialite_private.h>
#include <fstream>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/float64.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include <new_route_msgs/msg/route_stamped.hpp>


using std::placeholders::_1;
using std::placeholders::_2;
using namespace std::chrono_literals;
using namespace lanelet;

namespace FHAC {
    namespace lanelet2_route_planner {
        route_planner::route_planner(const rclcpp::NodeOptions &options) : rclcpp_lifecycle::LifecycleNode(
                "route_planner", options) {
            RCLCPP_INFO(get_logger(), "********************************");
            RCLCPP_INFO(get_logger(), "    route_planner Component    ");
            RCLCPP_INFO(get_logger(), "********************************");
            RCLCPP_INFO(get_logger(), " * namespace: %s", get_namespace());
            RCLCPP_INFO(get_logger(), " * node name: %s", get_name());
            RCLCPP_INFO(get_logger(), "********************************");

            //////////////////// Parameters initialization ////////////////////
            RCLCPP_INFO(get_logger(), "*** route_planner INIT parameters ***");
            getParam("general.debug_mode", pDebugMode, pDebugMode);
            if (pDebugMode) {
                rcutils_ret_t res = rcutils_logging_set_logger_level(get_logger().get_name(),
                                                                     RCUTILS_LOG_SEVERITY_DEBUG);
                if (res != RCUTILS_RET_OK) {
                    RCLCPP_INFO(get_logger(), "Error setting DEBUG level fot logger");
                } else {
                    RCLCPP_INFO(get_logger(), "*** Debug Mode enabled ***");
                }
            } else {
                rcutils_ret_t res = rcutils_logging_set_logger_level(get_logger().get_name(),
                                                                     RCUTILS_LOG_SEVERITY_INFO);
                if (res != RCUTILS_RET_OK) {
                    RCLCPP_INFO(get_logger(), "Error setting INFO level for logger");
                }
            }

            this->initParameters();
            RCLCPP_INFO(get_logger(), "*** route_planner finished INIT parameters ***");

            //////////////////// namespace stuff for frame_ids ////////////////////
            namesp = this->get_namespace();
            if (namesp != "/") {
                namesp += "/";
            }
            namesp = namesp.substr(1, namesp.size());
        }

        //////////////////////////////////////// Lifecycle States ////////////////////////////////////////
        rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
        route_planner::on_configure(const rclcpp_lifecycle::State &) {

            //////////////////////////////////////// Publisher ////////////////////////////////////////
            local_route_pub = this->create_publisher<new_route_msgs::msg::RouteStamped>("local/route", 1);
            //local_position_pub = this->create_publisher<geometry_msgs::msg::PointStamped>("local/position", 1);
            //local_heading_pub = this->create_publisher<std_msgs::msg::Float64>("local/heading", 1);
            // For rviz
            lanelets_viz_pub = this->create_publisher<visualization_msgs::msg::MarkerArray>("RP/viz", 1);
            pub_pathsMarker = this->create_publisher<visualization_msgs::msg::MarkerArray>("rviz/paths",1); //publishes all radar objects
            pub_oldPathsMarker = this->create_publisher<visualization_msgs::msg::MarkerArray>("rviz/old_paths",1); //publishes all radar objects


            //////////////////////////////////////// Subscriber ////////////////////////////////////////
            gps_navsat_fix_sub = this->create_subscription<sensor_msgs::msg::NavSatFix>("gps/fix", 1, std::bind(
                    &route_planner::gps_navsat_callback, this, _1));
            gps_heading_sub = this->create_subscription<std_msgs::msg::Float64>("gps/heading", 1, std::bind(
                    &route_planner::gps_heading_callback, this, _1));
            gps_velocity_sub = this->create_subscription<std_msgs::msg::Float64>("gps/velocity", 1, std::bind(
                    &route_planner::gps_velocity_callback, this, _1));

            return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
        }

        rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
        route_planner::on_activate(const rclcpp_lifecycle::State &) {
            RCUTILS_LOG_INFO_NAMED(get_name(), "on_activate() is called.");

            if (origin.lat != 0.0 && origin.lon != 0.0) {
                this->setupMap();
                mapIsSetup = true;
            }

            timer_ = create_wall_timer(std::chrono::milliseconds{pPubRate},std::bind(&route_planner::timer_callback, this));

            local_route_pub->on_activate();
            pub_pathsMarker->on_activate();
            //local_position_pub->on_activate();
            //local_heading_pub->on_activate();
            lanelets_viz_pub->on_activate();
            pub_oldPathsMarker->on_activate();

            local_position.header.frame_id = namesp + "base_link";

            RCUTILS_LOG_INFO_NAMED(get_name(), "on_activate() was succesful.");
            return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
        }

        rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
        route_planner::on_deactivate(const rclcpp_lifecycle::State &) {
            RCUTILS_LOG_INFO_NAMED(get_name(), "on_deactivate() is called.");
            local_route_pub->on_deactivate();
            pub_pathsMarker->on_deactivate();
            pub_oldPathsMarker->on_deactivate();
            //local_position_pub->on_deactivate();
            //local_heading_pub->on_deactivate();
            lanelets_viz_pub->on_deactivate();
            RCUTILS_LOG_INFO_NAMED(get_name(), "on_deactivate() was succesful.");
            return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
        }

        rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
        route_planner::on_cleanup(const rclcpp_lifecycle::State &) {
            this->reset();
            RCUTILS_LOG_INFO_NAMED(get_name(), "on cleanup is called.");
            return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
        }

        rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
        route_planner::on_shutdown(const rclcpp_lifecycle::State &previous_state) {
            this->reset();
            RCUTILS_LOG_INFO_NAMED(get_name(), "on shutdown is called.");
            return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
        }

        rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
        route_planner::on_error(const rclcpp_lifecycle::State &previous_state) {
            RCUTILS_LOG_INFO_NAMED(get_name(), "on error is called.");
            return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
        }

        ////////////////////////////////////////////// helper //////////////////////////////////////////////////////////

        /** might be usefull in the futue :)
            //GPSPoint gpsP = projection.reverse(localP3d); // x/y => lat/lon
            if (route) {
                //save routeCar to file
                if (pDebugMode) {
                    LaneletSubmapConstPtr routeMapEmergency = route->laneletSubmap();
                    write("tmp/routeCar.osm", *routeMapEmergency->laneletMap(), mapProjector);
                    LaneletSubmapConstPtr routeMapEmergency = route->laneletSubmap();
                    write("tmp/route.osm", *routeMapEmergency->laneletMap(), mapProjector);
                }
            }
            */

        void route_planner::reset() {
            local_route_pub.reset();
            pub_pathsMarker.reset();
            pub_oldPathsMarker.reset();
            //local_position_pub.reset();
            timer_.reset();
            gps_navsat_fix_sub.reset();
            //local_heading_pub.reset();
            lanelets_viz_pub.reset();
        }

        void route_planner::setupMap() {

            mapOrigin = Origin({origin.lat, origin.lon, origin.ele});
            map = load(pOsm_file, projection::LocalCartesianProjector(mapOrigin));

            trafficRulesCar = traffic_rules::TrafficRulesFactory::create(Locations::Germany, Participants::Vehicle);
            trafficRulesEmergency = traffic_rules::TrafficRulesFactory::create(Locations::Germany, Participants::VehicleEmergency);

            routingGraphCar = routing::RoutingGraph::build(*map, *trafficRulesCar);
            routingGraphEmergency = routing::RoutingGraph::build(*map, *trafficRulesEmergency);

            // routing graph also have a self-check mechanism that validates if all parts of the graph are in a sane state.
            auto routingGraphCarValidity = routingGraphCar->checkValidity();
            auto routingGraphEmergencyValidity = routingGraphEmergency->checkValidity();

            if (!routingGraphCarValidity.empty()) {
                std::cerr << "routingGraphCarValidity: " << std::endl;
                int err_no = 0;
                for (const auto &error : routingGraphCarValidity) {
                    std::cerr << err_no++ << ": " << error << std::endl;
                }
            }
            if (!routingGraphEmergencyValidity.empty()) {
                std::cerr << "routingGraphEmergencyValidity: " << std::endl;
                int err_no = 0;
                for (const auto &error : routingGraphEmergencyValidity) {
                    std::cerr << err_no++ << ": " << error << std::endl;
                }
            }

            if (pToLaneletID != -1) {
                try {
                    goalLanelet = this->map->laneletLayer.get(pToLaneletID);
                } catch (const std::exception& e) {
                    std::cerr << "setupMap: Lanelet for ID not found:  " << e.what() << std::endl;
                }
            }

            //service
            map_service = this->create_service<lanelet_map_msgs::srv::GetMap>("get_map", std::bind(&route_planner::lanelet_map_service, this, _1, _2));
            RCLCPP_INFO_STREAM(get_logger(), " * map set up with origin: lat: " << origin.lat << ", lon: " << origin.lon);
        }

        ulong route_planner::closest_index(geometry_msgs::msg::Point point, const nav_msgs::msg::Path &path) {
            if (path.poses.empty()) {
                std::cout << "Error: closest_path_index: path is empty" << std::endl;
                exit(-1);
            }
            double min_distance = distance_two_points_2d(path.poses.at(0).pose.position, point);
            ulong min_distance_index = 0;
            for (ulong i = 1; i < path.poses.size() - 1; i++) { //don't look for the last point on purpose
                double dist = distance_two_points_2d(path.poses.at(i).pose.position, point);
                if (dist < min_distance) {
                    min_distance = dist;
                    min_distance_index = i;
                }
            }
            return min_distance_index;
        }

        double route_planner::calculate2PointsHeading(double y1, double x1, double y2, double x2) {
            double head = 90 - atan2(y2 - y1, x2 - x1) * 180.0 / M_PI;
            if (head < 0) {
                head += 360;
            }
            head = std::fmod(head, 360.0);
            return head;
        }

        double route_planner::find_radius(double x1, double y1, double x2, double y2, double x3, double y3) {
            double x12 = x1 - x2;
            double x13 = x1 - x3;

            double y12 = y1 - y2;
            double y13 = y1 - y3;

            double y31 = y3 - y1;
            double y21 = y2 - y1;

            double x31 = x3 - x1;
            double x21 = x2 - x1;

            // x1^2 - x3^2
            double sx13 = (x1 * x1) - (x3 * x3);

            // y1^2 - y3^2
            double sy13 = (y1 * y1) - (y3 * y3);

            double sx21 = (x2 * x2) - (x1 * x1);
            double sy21 = (y2 * y2) - (y1 * y1);

            double f = ((sx13) * (x12) + (sy13) * (x12) + (sx21) * (x13) + (sy21) * (x13)) /
                       (2 * ((y31) * (x12) - (y21) * (x13)));
            double g = ((sx13) * (y12) + (sy13) * (y12) + (sx21) * (y13) + (sy21) * (y13)) /
                       (2 * ((x31) * (y12) - (x21) * (y13)));

            double c = -(x1 * x1) - (y1 * y1) - 2 * g * x1 - 2 * f * y1;

            // eqn of circle be x^2 + y^2 + 2*g*x + 2*height_m*y + c = 0
            // where centre is (h = -g, k = -height_m) and radius r
            // as r^2 = h^2 + k^2 - c
            double h = -g;
            double k = -f;
            double sqr_of_r = h * h + k * k - c;

            //this is the radius
            return sqrt(sqr_of_r);
        }

        //////////////////////////////////////////////// params stuff //////////////////////////////////////////////////
        route_planner::OnSetParametersCallbackHandle::SharedPtr callback_handler;

        void route_planner::initParameters() {
            rclcpp::Parameter paramVal;
            std::string paramName;

            //RCLCPP_INFO(get_logger(), "*** Map parameters ***");
            getParam("map.osm_file", pOsm_file, pOsm_file, " * map.osm_file: ");

            //RCLCPP_INFO(get_logger(), "*** Output parameters ***");
            getParam("output.dimensions", pDimensions, pDimensions, " * output.dimensions: ");
            getParam("output.publishing_rate", pPubRate, pPubRate, " * output.publishing_rate: ");

            origin.lat = declare_parameter("routing.origin_lat", 0.0);
            origin.lon = declare_parameter("routing.origin_lon", 0.0);
            origin.ele = declare_parameter("routing.origin_ele", 0.0);
            pGoalLat = declare_parameter("routing.to_lat", 0.0);
            pGoalLon = declare_parameter("routing.to_lon", 0.0);
            pGoalLon = declare_parameter("routing.to_ele", 0.0);
            pToLaneletID = declare_parameter("routing.to_lanelet_id", -1);

            std::cout << "origin.lat: " << origin.lat << std::endl;
            std::cout << "origin.lon: " << origin.lon << std::endl;
            std::cout << "pGoalLat: " << pGoalLat << std::endl;
            std::cout << "pGoalLon: " << pGoalLon << std::endl;
            std::cout << "pToLaneletID: " << pToLaneletID << std::endl;

            // Dynamic parameters callback
            callback_handler = this->add_on_set_parameters_callback(
                    std::bind(&route_planner::on_parameter_change, this, _1));
        }

        rcl_interfaces::msg::SetParametersResult
        route_planner::on_parameter_change(std::vector<rclcpp::Parameter> parameters) {
            rcl_interfaces::msg::SetParametersResult result;
            result.successful = false;
            result.reason = "Not supported";

            for (const auto &param: parameters) {
                //add parameters that can be adjusted (including validation)
                if (param.get_name() == "routing.to_lat" || param.get_name() == "routing.to_lon") {
                    rclcpp::ParameterType correctType = rclcpp::ParameterType::PARAMETER_DOUBLE;
                    if (param.get_type() != correctType) {
                        result.successful = false;
                        result.reason = param.get_name() + " must be a " + rclcpp::to_string(correctType);
                        return result;
                    }
                    double val = param.as_double();
                    if (param.get_name() == "routing.to_lat") {
                        // further validation possible e.g. min/max, not negative
                        if (val < -90 || val > 90) {
                            result.successful = false;
                            result.reason = param.get_name() + " must be bigger than -90 and smaller than +90";
                            return result;
                        } else {
                            temppGoalLat = val;
                            RCLCPP_INFO_STREAM(get_logger(),
                                               "Parameter '" << param.get_name() << "' correctly set to " << val);
                            result.successful = true;
                            result.reason = param.get_name() + " correctly set.";
                            return result;
                        }
                    } else if (param.get_name() == "routing.to_lon") {
                        // further validation possible e.g. min/max, not negative
                        if (val < -180 || val > 180) {
                            result.successful = false;
                            result.reason = param.get_name() + " must be bigger than -180 and smaller than +180";
                            return result;
                        } else {
                            if (val != pGoalLon) {
                                need_new_route = true; //new goal means new route
                                pGoalLon = val;
                                pGoalLat = temppGoalLat;
                                // if you set a value other than 1.0, method will not check that found lanelet needs to be within the route
                                double searchMode = 1.0; // todo this is because of the weird ATC map ...
                                goalLanelet = this->getCurrNearestLanelet(pGoalLat, pGoalLon, pGoalEle,searchMode); //TODO maybe make ele an var
                            }
                            RCLCPP_INFO_STREAM(get_logger(),
                                               "Parameter '" << param.get_name() << "' correctly set to " << val);
                            result.successful = true;
                            result.reason = param.get_name() + " correctly set.";
                            return result;
                        }
                    }
                }
                //if any parameters were set, that shouldn't be adjusted: do not keep changes
                // todo add checks and error handling when id isn't found bla bla
                else if (param.get_name() == "routing.to_lanelet_id") {
                    int64_t val = param.as_int();
                    result.successful = true;
                    result.reason = param.get_name() + " correctly set.";
                    RCLCPP_INFO_STREAM(get_logger(), "Parameter '" << param.get_name() << "' correctly set to " << val);
                    pToLaneletID = val;
                    try {
                        goalLanelet = this->map->laneletLayer.get(pToLaneletID);
                    } catch (const std::exception& e) {
                        std::cerr << "on_parameter_change: Lanelet for ID not found: " << e.what() << std::endl;
                    }
                }
            }
            return result;
        }

        template<typename T>
        void route_planner::getParam(std::string paramName, T defValue, T &outVal, std::string log_info) {
            declare_parameter(paramName, rclcpp::ParameterValue(defValue));

            if (!get_parameter(paramName, outVal)) {
                RCLCPP_WARN_STREAM(get_logger(), "The parameter '" << paramName
                                                                   << "' is not available or is not valid, using the default value: "
                                                                   << defValue);
            }

            if (!log_info.empty()) {
                RCLCPP_INFO_STREAM(get_logger(), log_info << outVal);
            }
        }

        /////////////////////////////////////////// subscribers ////////////////////////////////////////////////////////
        void route_planner::gps_navsat_callback(const sensor_msgs::msg::NavSatFix::SharedPtr msg) {
            // RCLCPP_DEBUG_STREAM(get_logger(), std::setprecision(9) << "gps_callback: lat:" << msg->latitude << ", lon:" << msg->longitude);
            if (msg->latitude < -90 || msg->latitude > 90) {
                std::cout << "GPS data Lat error" << std::endl;
                return;
            }
            if (msg->longitude < -180 || msg->longitude > 180) {
                std::cout << "GPS data Lon error" << std::endl;
                return;
            }

            currentPosition.lat = msg->latitude;
            currentPosition.lon = msg->longitude;
            if (pDimensions == 3) {
                currentPosition.ele = msg->altitude;
            } else {
                currentPosition.ele = 0.0;
            }

            if (!gpsfixReceived) {
                // when origin isn't set or 0.0, use fisrt gps signal as origin for gps projection
                if (origin.lat == 0.0 || origin.lon == 0.0) {
                    origin.lat = currentPosition.lat;
                    origin.lon = currentPosition.lon;
                }
                // init Map & routing Graph
                if (!mapIsSetup) {
                    this->setupMap();
                    mapIsSetup = true;
                }
                if (goalLanelet.id() != InvalId) {
                    std::cout << "using goalLanelet_id as destination: " << goalLanelet.id() << std::endl;
                } else if (pGoalLat == 0.0 && pGoalLon == 0.0) {
                    goalLanelet = this->getCurrNearestLanelet(currentPosition.lat, currentPosition.lon, currentPosition.ele); //setup goalLanelet as the current lanelet
                    std::cout << "using current position as goal destination: " << goalLanelet.id() << std::endl;
                } else {
                    goalLanelet = this->getCurrNearestLanelet(pGoalLat, pGoalLon, 0.0);
                    std::cout << "using pGoalLat & pGoalLon position as goal destination" << goalLanelet.id() << std::endl;
                }

                gpsfixReceived = true;
            }

            // convert gps to local cords
            BasicPoint3d curr_pos_loc_cart = projection::LocalCartesianProjector(mapOrigin).forward(currentPosition);
            local_position.header.stamp = this->now();
            local_position.point.x = curr_pos_loc_cart.x();
            local_position.point.y = curr_pos_loc_cart.y();
            local_position.point.z = curr_pos_loc_cart.z();
        }

        void route_planner::gps_heading_callback(const std_msgs::msg::Float64::SharedPtr msg) {
            gps_heading = msg->data;
            double heading = 90.0 - msg->data;
            if (heading < 0.0) {
                heading += 360.0;
            }
            std_msgs::msg::Float64 local_heading;
            local_heading.data = heading;
            //local_heading_pub->publish(local_heading);
        }

        void route_planner::gps_velocity_callback(const std_msgs::msg::Float64::SharedPtr msg) {
            gps_velocity_ms = msg->data / 3.6;
        }

        /////////////////////////////////////////// publisher //////////////////////////////////////////////////////////

        void route_planner::publishMapVisualization() const {

            visualization_msgs::msg::MarkerArray map_marker_array;
            std_msgs::msg::ColorRGBA color_lane_bounds, color_lanelets;
            color_lane_bounds.r = color_lane_bounds.g = color_lane_bounds.b = color_lane_bounds.a = 1.0f;
            color_lanelets.r = 0.2f;
            color_lanelets.g = 0.5f;
            color_lanelets.b = 0.6f;
            color_lanelets.a = 0.6f;
            rclcpp::Time marker_t = rclcpp::Time(0);

            auto lls = visualization::getConstLaneletLayer(map);

            visualization::insertMarkerArray(
                    map_marker_array,
                    visualization::laneletsBoundaryAsMarkerArray(marker_t, lls, color_lane_bounds, false, namesp, pDimensions
                    )
            );

            visualization::insertMarkerArray(
                    map_marker_array,
                    visualization::laneletsAsTriangleMarkerArray(
                            marker_t, "lanelet_triangles", lls, color_lanelets, namesp, pDimensions
                    )
            );

            lanelets_viz_pub->publish(map_marker_array);
        }

        /**
         * @brief calculating and publishing ROUTE Message
         */
        void route_planner::timer_callback() {
            if (!gpsfixReceived) {
                std::cerr << "NO GPS SIGNAL!!!!" << std::endl;
                if (mapIsSetup) {
                    this->publishMapVisualization(); //publishes the whole lanelet map in rviz //todo this doesn't need to happen every 100ms
                }
                return;
            }
            // todo is this possible? make all the indices within the segments a list of integers and give each segment only the acces to the reference,
            //  so that if we want to sort the segments in a specific order, we only need to change the referenced variable once to change it everywhere else too?

            auto start = std::chrono::high_resolution_clock::now(); // todo can be removed when everything works and is fast enough

            double distance_to_lanelet;
            currentLanelet = this->getCurrNearestLanelet(currentPosition.lat, currentPosition.lon, pDimensions == 2 ? 0.0 : currentPosition.ele, distance_to_lanelet);

            //////////////////////////////////////// Create Route ////////////////////////////////////////
            bool newRouteSuccesful = getNewLaneletRoute();
            if (!newRouteSuccesful) {
                return;
            }

            new_route_msgs::msg::RouteStamped new_route_out;
            new_route_out.header.stamp = this->now();
            new_route_out.header.frame_id = namesp + "base_link";
            new_route_out.routes.ad_available = checkADavailability(distance_to_lanelet);

            /// 1. get shortest path -> list of lanelets with lane changes that brings us to our destination
            auto shortesPath = route->shortestPath();

            /// 2. go through list and measure length, so we can cap at desired distance
            /// (at the place of a lane change, lanes will be parallel, so only one length will be used here)
            double length = 0;
            std::set<long> laneletIDs; // known lanelet ids
            ConstLanelets shortestPathWithoutParallelLanes;
            for (uint i = 0; i < shortesPath.size() && length < 1500.0; ++i) { //todo make length a param
                /// check if current lanelet is adjacent to already known
                auto leftR = route->leftRelation(shortesPath[i]);
                if (leftR.has_value() && laneletIDs.count(leftR.value().lanelet.id())) {
                    // leftR neighbour of lane already is withing set, parallel lane detected
                    continue;
                }
                auto rightR = route->rightRelation(shortesPath[i]);
                if (rightR.has_value() && laneletIDs.count(rightR.value().lanelet.id())) {
                    // rightR neighbour of lane already is withing set, parallel lane detected
                    continue;
                }

                /// lanelet is not parallel
                length += laneletLenght(shortesPath[i]);
                laneletIDs.insert(shortesPath[i].id());
                shortestPathWithoutParallelLanes.emplace_back(shortesPath[i]);
            }

            /// create a new route with caped distance, so we can simply get ALL the lanelets from the route (if needed)
            if (startLanelet.id() != goalLanelet.id() && shortestPathWithoutParallelLanes.back().id() != goalLanelet.id()) { //todo startlanelet not needed anymore?
                route = routingGraphEmergency->getRoute(currentLanelet, shortestPathWithoutParallelLanes.back());
            }
            const LaneletLayer& routeLaneletLayer = route.value().laneletSubmap()->laneletLayer;
            std::unordered_map<long, __int16_t> idToSegmentIndexMap;
            std::unordered_map<long, ConstLanelet> laneletMap;

            ///////////////////////// loop preparation /////////////////////////
            // segment 0 is always the one, we are currently on
            idToSegmentIndexMap.emplace(currentLanelet.id(), new_route_out.routes.segments.size());
            initAndFillLaneletProperties(currentLanelet, new_route_out);
            auto left = route->leftRelation(currentLanelet); //todo we ignore if it has more than one, not supported ...
            auto right = route->rightRelation(currentLanelet); //todo we ignore if it has more than one, not supported ...
            auto prev = route->previous(currentLanelet); //todo we ignore if it has more than one, not supported ...
            auto next = route->following(currentLanelet); //todo we ignore if it has more than one, not supported ...
            std::vector<long> llIDs(4);
            //llIDs[direction::NEXT] = next.empty() ? -1 : next.front().id();
            llIDs[direction::RIGHT] = right.has_value() ? right.value().lanelet.id() : -1;
            //llIDs[direction::PREV] = prev.empty() ? -1 : prev.front().id();
            llIDs[direction::LEFT] = left.has_value() ? left.value().lanelet.id() : -1;
            if (llIDs[direction::RIGHT] == -1){
                initAndFillBoundProperties(currentLanelet, new_route_out, false);
            }
            if (llIDs[direction::LEFT] == -1){
                initAndFillBoundProperties(currentLanelet, new_route_out, true);
            }

            ///////////////////////// loop /////////////////////////
            for (auto &lanelet: routeLaneletLayer) {
                segmentCreationLoop(lanelet, new_route_out, idToSegmentIndexMap);
            }

            /////////////////////////////////////////// calculate centerline ///////////////////////////////////////////
            // todo remove center lines from segments and the message itself (put them in a parallel vector for easy conversion in code)
            calculateCenterlinesForSegments(new_route_out, routeLaneletLayer);

            ////////////////////////// get lanelets that are close to us //////////////////////////
            //todo what happens here with crossings? like how will they be inserted into this, as there is always only one following possible? ...
            const auto surroundingLaneletsMap = findNearbyLanelets(300.0); // todo make param for radius of lanelets around us
            new_route_out.routes.not_in_route_segment_index = new_route_out.routes.segments.size(); //manually check for this at receivers end, if the index exists
            for (auto &lanelet: surroundingLaneletsMap->laneletLayer) {
                segmentCreationLoop(lanelet, new_route_out, idToSegmentIndexMap);
            }
            calculateCenterlinesForSegments(new_route_out, surroundingLaneletsMap->laneletLayer);

            //////////////////////////////////////////// route information /////////////////////////////////////////////
            // todo change lane counting to left -> right instead of right -> left?
            /// get current lane (0 is only used for special routes so that on the highway,
            /// when the em is sometimes there or not or turns into an MA or ME, the number of our current lane would jump around constantly)
            __int16_t laneNumber = 0;
            std::vector<__int16_t> pathIndices;
            pathIndices.emplace_back(0);
            auto anker = new_route_out.routes.segments.at(0);
            if (new_route_out.routes.segments.at(0).lanetype == NORMAL){ // todo this only works, when there can't be parallel special lanes!
                // 0 = normal, 1 = em, 2 = ma, 3 = me
                while (true) { //move to the right until no more neighbours
                    ++laneNumber;
                    if (anker.segment_right_ix != -1) {
                        pathIndices.insert(pathIndices.begin(), anker.segment_right_ix);
                        //pathIndices.emplace_back(anker.segment_right_ix);
                        if (new_route_out.routes.segments.at(anker.segment_right_ix).lanetype == 0){
                            anker = new_route_out.routes.segments.at(anker.segment_right_ix);
                        } else {
                            //for current position path to the right - 0 = dummy, 1 = em, 2 = ma, 3 = me
                            new_route_out.routes.lanetype = new_route_out.routes.segments.at(anker.segment_right_ix).lanetype; // furthest lane to the right from current position is special
                            break;
                        }
                    } else {
                        pathIndices.insert(pathIndices.begin(), -1); // empty dummy ...
                        break;
                    }
                }
            } else {
                //for current position path to the right - 0 = dummy, 1 = em, 2 = ma, 3 = me
                new_route_out.routes.lanetype = new_route_out.routes.segments.at(0).lanetype; // furthest lane to the right from current position is special
            }
            new_route_out.routes.current_lane = laneNumber;

            /// get current path size
            anker = new_route_out.routes.segments.at(0);
            while (true) { //move to the left until no more neighbours
                if (anker.segment_left_ix != -1) {
                    pathIndices.emplace_back(anker.segment_left_ix);
                    //pathIndices.insert(pathIndices.begin(), anker.segment_left_ix);
                    anker = new_route_out.routes.segments.at(anker.segment_left_ix);
                    ++laneNumber;
                } else {
                    break;
                }
            }
            new_route_out.routes.paths_size = laneNumber; // todo test

            /// set paths lengths for current  paths
            new_route_out.routes.ending_m.resize(pathIndices.size());
            new_route_out.routes.paths_start_segment_index.resize(pathIndices.size());
            for (uint i = 0; i < pathIndices.size(); ++i) {
                __int16_t ankerIndex = pathIndices.at(i);
                new_route_out.routes.paths_start_segment_index.at(i) = ankerIndex;
                // todo make path lookahead param (500.0)
                // todo calculate correct distance from current segment, from local position within
                if (ankerIndex != -1) {
                    //first segment should be the one we are in or parallel to
                    //todo write small test to see if this is true
                    new_route_out.routes.ending_m.at(i) = getRemainingLength(new_route_out.routes.segments.at(ankerIndex).centerline);
                    ankerIndex = new_route_out.routes.segments.at(ankerIndex).segment_front_ixs.empty()
                    ? -1
                    : new_route_out.routes.segments.at(ankerIndex).segment_front_ixs.at(0);
                }
                while (ankerIndex != -1 && new_route_out.routes.ending_m.at(i) < 500.0 && ankerIndex < new_route_out.routes.not_in_route_segment_index){ //only look a certain distance to the future, LESS than routeHorizon, else all lanes will always end
                    new_route_out.routes.ending_m.at(i) += lengthOfNavMsgs(new_route_out.routes.segments.at(ankerIndex).centerline);
                    ankerIndex = new_route_out.routes.segments.at(ankerIndex).segment_front_ixs.empty()
                    ? -1
                    : new_route_out.routes.segments.at(ankerIndex).segment_front_ixs.at(0);
                }
                if (new_route_out.routes.ending_m.at(i) >= 500.0){
                    new_route_out.routes.ending_m.at(i) = -1; // lane doesn't end yet
                }
            }

            /// fill "old" paths and fix order of front ids for the segment previous of staring (and parallels to it) segments
            // run through all the current parallel lanes starting on the right
            for (int i = 0; i < (int)pathIndices.size(); ++i) {
                if (i == 0 && pathIndices.at(0) == -1) { // check for dummy
                    new_route_out.routes.paths.emplace_back();
                    continue;
                }

                new_route_out.routes.paths.emplace_back();
                auto *ankerRef = &new_route_out.routes.segments.at(pathIndices.at(i));
                short ankerID = pathIndices.at(i);
                short curFrontID = ankerID;
                /**if (!ankerRef->segment_back_ixs.empty()) { //more then one, order might be wrong
                    if (auto *ankerBack = &new_route_out.routes.segments.at(ankerRef->segment_back_ixs.front());
                    ankerBack->segment_front_ixs.front() != ankerID) {
                        for (int j = 1; j < static_cast<int>(ankerBack->segment_front_ixs.size()); ++j) {
                            if (ankerBack->segment_front_ixs.at(j) == pathIndices.at(i)) {
                                ankerBack->segment_front_ixs.at(j) = ankerBack->segment_front_ixs.front();
                                ankerBack->segment_front_ixs.front() = ankerID;
                            }
                        }
                    }
                }*/

                double backLength_m = 0;
                // todo this stop when there are multiple possibilities because we only can have one back looking path.
                //  we could change the way the message works or just stop here like it is currently done.
                //  But on maps that have circles this could cause objects to be mapped behind us that are actually in front of us, exactly on the overlapping lanelets,
                //  when its back is part of our route.
                while(ankerRef->segment_back_ixs.size() == 1 && backLength_m < 300) { // go back as far possible (todo make 300 param)
                    if(new_route_out.routes.segments.at(ankerRef->segment_back_ixs.front()).lanetype != ankerRef->lanetype){
                    // stop going backwards, when lanetype changes todo it should be possible to go backwards into other types, but then we also need to fix that going forwards won't stop when type changes (why is this even there? forgot the reason i did this :S)
                        break;
                    }
                    if(new_route_out.routes.segments.at(ankerRef->segment_back_ixs.front()).segment_ix < new_route_out.routes.not_in_route_segment_index){
                    // stop going backwards, when we reach a route_lanelet!!!
                        break;
                    }

                    backLength_m += lengthOfNavMsgs(ankerRef->centerline);

                    ankerID = ankerRef->segment_back_ixs.front();
                    ankerRef = &new_route_out.routes.segments.at(ankerID);
                    if (curFrontID != ankerRef->segment_front_ixs.front()) {
                        for (int j = 1; j < static_cast<int>(ankerRef->segment_front_ixs.size()); ++j) {
                            if (ankerRef->segment_front_ixs.at(j) == curFrontID) {
                                ankerRef->segment_front_ixs.at(j) = ankerRef->segment_front_ixs.front();
                                ankerRef->segment_front_ixs.front() = curFrontID;
                            }
                        }
                    }
                    curFrontID = ankerID;
                }
                // anker is as far back as we could go, now go forwards and build up the current lane
                std::unordered_set<short> visited_forward;
                visited_forward.insert(ankerID); // Startpunkt von "go forwards" selbst schon als besucht markieren

                while(true) { // go forwards
                    ankerRef->path_ix = i;
                    ankerRef->centerline_start_ix = new_route_out.routes.paths.back().poses.size();
                    ankerRef->centerline_size = ankerRef->centerline.poses.size();
                    if (ankerRef->centerline_size == 0) {
                        std::cerr << "whoops" << std::endl;
                    }
                    new_route_out.routes.paths.back().poses.insert(new_route_out.routes.paths.back().poses.end(), ankerRef->centerline.poses.begin(), ankerRef->centerline.poses.end());

                    if (ankerRef->segment_front_ixs.empty()
                    || (ankerRef->lanetype == MOTORWAY_ACCES && new_route_out.routes.segments.at(ankerRef->segment_front_ixs.front()).lanetype == EMERGENCY)
                    || (ankerID < new_route_out.routes.not_in_route_segment_index && ankerRef->segment_front_ixs.front() >= new_route_out.routes.not_in_route_segment_index)) {
                        break;
                    }

                    short nextAnkerID = ankerRef->segment_front_ixs.front();

                    if (!visited_forward.insert(nextAnkerID).second) { // war schon drin -> Kreis gefunden
                        std::cerr << "getNewLaneletRoute forward loop: cycle detected at segment_ix " << nextAnkerID
                                   << ", stopping path " << i << std::endl;
                        break;
                    }

                    ankerID = nextAnkerID;
                    ankerRef = &new_route_out.routes.segments.at(ankerID);
                }
            }

            for (auto &lanelet: routeLaneletLayer) {
                for (auto &k: lanelet.attributes()) {
                    if (k.first == "ramp_up") {
                        for (auto & segment : new_route_out.routes.segments){
                            if (segment.lanelet_id == lanelet.id()){
                                segment.ramp_up = true;
                            }
                        }
                    }
                    if (k.first == "ramp_down") {
                        for (auto & segment : new_route_out.routes.segments){
                            if (segment.lanelet_id == lanelet.id()){
                                segment.ramp_down = true;
                            }
                        }
                    }
                }
            }

            local_route_pub->publish(new_route_out);

            /// vizualise old path style message for debugging
            visualization_msgs::msg::MarkerArray pathsMarker;
            pathsMarker.markers.emplace_back();
            pathsMarker.markers.at(0).action = visualization_msgs::msg::Marker::DELETEALL;
            for (int i = 0; i < new_route_out.routes.paths.size(); ++i) {
                pathsMarker.markers.emplace_back(); //new path
                auto & currMarker_Ref = pathsMarker.markers.back();
                currMarker_Ref.header.frame_id = namesp + "base_link";
                currMarker_Ref.ns = "path " + std::to_string(i);
                currMarker_Ref.action = visualization_msgs::msg::Marker::ADD;
                currMarker_Ref.id = i;
                currMarker_Ref.type = visualization_msgs::msg::Marker::LINE_STRIP;;
                currMarker_Ref.scale.x = 0.1;
                if (i == 0) {
                    switch (new_route_out.routes.lanetype){
                        case EMERGENCY: {
                            currMarker_Ref.color.r = 1.0f;
                            currMarker_Ref.color.g = 0.0f;
                            currMarker_Ref.color.b = 0.0f;
                            break;
                        }
                        case MOTORWAY_ACCES: {
                            currMarker_Ref.color.r = 0.0f;
                            currMarker_Ref.color.g = 0.0f;
                            currMarker_Ref.color.b = 1.0f;
                            break;
                        }
                        case MOTORWAY_EXIT: {
                            currMarker_Ref.color.r = 1.0f;
                            currMarker_Ref.color.g = 1.0f;
                            currMarker_Ref.color.b = 0.0f;
                            break;
                        }
                    }
                } else {
                    currMarker_Ref.color.r = 0.0f;
                    currMarker_Ref.color.g = 1.0f;
                    currMarker_Ref.color.b = 0.0f;
                }
                currMarker_Ref.color.a = 1.0;
                for (int j = 0; j < (int)new_route_out.routes.paths.at(i).poses.size(); ++j) {
                    geometry_msgs::msg::Point position = new_route_out.routes.paths.at(i).poses.at(j).pose.position;
                    currMarker_Ref.points.emplace_back(position);
                }
            }
            pub_oldPathsMarker->publish(pathsMarker);

            vizualizeNewRoute(new_route_out);
            this->publishMapVisualization(); //publishes the whole lanelet map in rviz //todo this doesn't need to happen every 100ms

            if (pDebugMode) {
                auto end = std::chrono::high_resolution_clock::now();
                auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end - start).count();
                std::cout << "Dauer: " << duration << " ms" << std::endl;
                int result = testNewRouteMsgs(new_route_out);
                if (result != 0){
                    std::cout << "Result Test: " << result << " failed" << std::endl;
                } else {
                    std::cout << "Test successful" << std::endl;
                }
            }
        }

        /**
         /// centerline calculation
            LineString3d ls = generateFineCenterline(lanelet, 1);
            routeMsgs.routes.segments.back().centerline.poses.resize(ls.size() - 1);
            for (uint i = 1; i < ls.size(); ++i) { //skip first point, else they will be overlapping
                Point3d localP3d = ls[i];
                if (pDimensions == 2) {
                    localP3d.z() = 0.0;
                }
                routeMsgs.routes.segments.back().centerline.poses.at(i-1).pose.position.x = localP3d.x();
                routeMsgs.routes.segments.back().centerline.poses.at(i-1).pose.position.y = localP3d.y();
                routeMsgs.routes.segments.back().centerline.poses.at(i-1).pose.position.z = localP3d.z();
            }
         * */

        LaneletMapPtr route_planner::findNearbyLanelets(const double radiusMeters) const {
            auto outOfRouteMap = std::make_shared<LaneletMap>(LaneletLayer::Map{}, AreaLayer::Map{}, RegulatoryElementLayer::Map{}, PolygonLayer::Map{}, LineStringLayer::Map{}, PointLayer::Map{});

            BasicPoint2d searchpoint;
            searchpoint.x() = local_position.point.x;
            searchpoint.y() = local_position.point.y;
            for (const auto& ll : map->laneletLayer) {
                if (double dist = geometry::distanceToCenterline2d(ll, searchpoint); dist <= radiusMeters) {
                    outOfRouteMap->add(ll);
                }
            }
            return outOfRouteMap;
        }

        double route_planner::laneletLenght(const ConstLanelet &ll) {
            // estimates lenght by average of left and right bound
            return (static_cast<double>(lanelet::geometry::length(ll.leftBound())) +
                    static_cast<double>(lanelet::geometry::length(ll.rightBound()))) / 2;
        }

        double route_planner::distance_two_points_2d(const geometry_msgs::msg::Point & a, const geometry_msgs::msg::Point & b) {
            return sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y));
        }

        double route_planner::distance_two_points_3d(const geometry_msgs::msg::Point & a, const geometry_msgs::msg::Point & b) {
            return sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z));
        }

        double route_planner::distance_two_points_2d(Eigen::Matrix<double, 3, 1, 0> a, geometry_msgs::msg::Point b) {
            return sqrt((a.x() - b.x) * (a.x() - b.x) + (a.y() - b.y) * (a.y() - b.y));
        }

        double
        route_planner::distance_two_points_2d(Eigen::Matrix<double, 3, 1, 0> a, Eigen::Matrix<double, 3, 1, 0> b) {
            return sqrt((a.x() - b.x()) * (a.x() - b.x()) + (a.y() - b.y()) * (a.y() - b.y()));
        }

        Lanelet route_planner::getCurrNearestLanelet(double lat, double lon, double ele, double &distance) {
            //todo check bridges or crossing lanelets?
            BasicPoint3d searchPoint = projection::LocalCartesianProjector(mapOrigin).forward(GPSPoint{lat, lon, ele});
            BasicPoint2d searchPoint2d = utils::to2D(searchPoint);
            //todo also check heading of the lanelet and the car, so it is more likely to truly find the right lanelet within crossings.
            std::vector<std::pair<double, Lanelet>> lanelets = geometry::findNearest(map->laneletLayer, searchPoint2d, 5); //todo decrease 20 and tune which value is good for ATC
            Lanelet currNewLanelet;

            if (distance != 1.0 && route.has_value()) { //check if found lanelet is within the route
                bool temp = false;
                for (uint i = 0; i < lanelets.size(); ++i) {
                    if (route->contains(lanelets.at(i).second)) {
                        currNewLanelet = lanelets.at(i).second;
                        temp = true;
                        break;
                    }
                }
                if (!temp) {
                    std::cout << "getCurrNearestLanelet error: no currentLanelet found within route" << std::endl;
                    currNewLanelet = lanelets.front().second;
                    need_new_route = true;
                }
            } else {
                currNewLanelet = lanelets.front().second;
            }

            /*
            // check if new Lanelet was blacklisted
            for (const ConstLaneletOrArea &blacklistedLanelet: blacklistedLanelets) {
                if (currNewLanelet.id() == blacklistedLanelet.id()) {
                    distance = geometry::distanceToCenterline3d(currentLanelet, searchPoint);
                    return currentLanelet;
                }
            }**/

            // the new lanelet was not blacklisted, assign as new fromLanelet
            currentLanelet = currNewLanelet;

            /* reset blacklist not needed with the implementation from above
            blacklistedLanelets = {};

            // iterate following Lanelets and check for conflicts/intersections
            ConstLanelets followingLanelets = routingGraphEmergency->following(
                    currentLanelet); // optional: , true => with lane changes
            for (const ConstLanelet &followingLanelet: followingLanelets) {

                ConstLaneletOrAreas conflicts = routingGraphEmergency->conflicting(followingLanelet);
                for (const ConstLaneletOrArea &conflictingLanelet: conflicts) {
                    // check if Lanelet was already added
                    if (std::find(blacklistedLanelets.begin(), blacklistedLanelets.end(), conflictingLanelet) ==
                        blacklistedLanelets.end())
                        blacklistedLanelets.push_back(conflictingLanelet);
                }
                if (followingLanelets.size() > 1 || !conflicts.empty()) {
                    // check if Lanelet was already added
                    if (std::find(blacklistedLanelets.begin(), blacklistedLanelets.end(), followingLanelet) ==
                        blacklistedLanelets.end())
                        blacklistedLanelets.emplace_back(followingLanelet);
                }

            }**/

            //// what to do with previous Lanelets? (driving backwards into an intersection), also blacklisting?
            //// blacklisting the intersection but not the actual predecessor, but which one to choose? (can be 3 (or more) predecessors)
            //ConstLanelet prevLL = routingGraph->previous(fromLanelet).front();
            //ConstLaneletOrAreas prevConflicts = routingGraph->conflicting(prevLL);

            //// append previous conflicts to blacklist
            //blacklistedLanelets.insert(blacklistedLanelets.end(), prevConflicts.begin(), prevConflicts.end());

            distance = geometry::distanceToCenterline3d(currentLanelet, searchPoint);
            return currentLanelet;
        }

        Lanelet route_planner::getCurrNearestLanelet(double lat, double lon, double ele) {
            double empty = 0.0;
            return getCurrNearestLanelet(lat, lon, ele, empty);
        }

        double route_planner::getRemainingLength(nav_msgs::msg::Path & path) {
            double dou = 0.0;
            ulong currIndex = closest_index(local_position.point, path);
            for (int i = (int) currIndex; i < (int) path.poses.size() - 1; ++i) {
                dou += distance_two_points_2d(path.poses.at(i).pose.position,
                                              path.poses.at(i + 1).pose.position);
            }
            return dou;
        }

        std::vector<Eigen::Matrix<double, 3, 1, 0>>
        route_planner::getLanemarking(const ConstLanelet &lanelet, bool leftTrueRightFalse) {
            // Get length of border
            double length;
            if (leftTrueRightFalse) {
                length = static_cast<double>(lanelet::geometry::length(lanelet.leftBound()));
            } else {
                length = static_cast<double>(lanelet::geometry::length(lanelet.rightBound()));
            }

            // calculate num of segments with given resolution
            int32_t num_segments = std::max(static_cast<int32_t>(ceil(length / pathResolution)), 1);

            // Resample points
            if (leftTrueRightFalse) {
                return resamplePoints(lanelet.leftBound(), num_segments);
            } else {
                return resamplePoints(lanelet.rightBound(), num_segments);
            }
        }

        void route_planner::lanelet_map_service(const std::shared_ptr<lanelet_map_msgs::srv::GetMap::Request>& request,
                                                const std::shared_ptr<lanelet_map_msgs::srv::GetMap::Response>& response) {
            std::stringstream ss;
            boost::archive::binary_oarchive oa(ss);
            oa << *map;
            auto idCounter = lanelet::utils::getId();
            oa << idCounter;
            std::string data_str(ss.str());
            std::byte bytes[data_str.length()];
            std::memcpy(bytes, data_str.data(), data_str.length());
            for (int i = 0; i < data_str.length(); ++i) {
                response->map.push_back((unsigned char)bytes[i]);
            }
            geometry_msgs::msg::Point tmp;
            tmp.x = mapOrigin.position.lat;
            tmp.y = mapOrigin.position.lon;
            tmp.z = mapOrigin.position.ele;
            response->origin = tmp;
            //RCLCPP_INFO_STREAM(rclcpp::get_logger("rclcpp"), "sending back response: " << response->map);
        }


        __int16_t route_planner::initAndFillLaneletProperties(const ConstLanelet &lanelet, new_route_msgs::msg::RouteStamped &routeMsgs) {
            routeMsgs.routes.segments.emplace_back();
            routeMsgs.routes.segments.back().left_bound_ix = -1;
            routeMsgs.routes.segments.back().right_bound_ix = -1;
            routeMsgs.routes.segments.back().segment_right_ix = -1;
            routeMsgs.routes.segments.back().segment_left_ix = -1;
            routeMsgs.routes.segments.back().lanetype = 0;
            routeMsgs.routes.segments.back().path_ix = -1; // todo currently only paths are "old route style" change soon when removing centerline from segments
            routeMsgs.routes.segments.back().segment_ix = routeMsgs.routes.segments.size() - 1;

            routeMsgs.routes.segments.back().lanelet_id = lanelet.id();
            //getting Speed from trafficrules
            traffic_rules::SpeedLimitInformation speed_limit = trafficRulesCar->speedLimit(lanelet);
            routeMsgs.routes.segments.back().speed =
                    speed_limit.speedLimit.value() * 3.6; //todo what does it read with speed sign 282?
            if (routeMsgs.routes.segments.back().speed <=
                1.0) { //minimum speed for lanelets with speed close to 0 will be bumped to 30 km/h ...
                routeMsgs.routes.segments.back().speed = 30.0; //todo remove when lanelet map is fixed?
            }
            for (auto &k: lanelet.attributes()) {
                // 0 = normal, 1 = em, 2 = ma, 3 = me
                if (k.first == "EM") {
                    routeMsgs.routes.segments.back().lanetype = 1;
                } else if (k.first == "MA") {
                    routeMsgs.routes.segments.back().lanetype = 2;
                } else if (k.first == "ME") {
                    routeMsgs.routes.segments.back().lanetype = 3;
                } else if (k.first == "no_stop") {
                    routeMsgs.routes.segments.back().no_stop = k.second.asInt().get();
                }
            }

            return 0;
        }

        __int16_t route_planner::initAndFillBoundProperties(const ConstLanelet &lanelet, new_route_msgs::msg::RouteStamped &routeMsgs, bool isLeft) {
            isLeft ? routeMsgs.routes.segments.back().left_bound_ix = routeMsgs.routes.bounds.size() :
                     routeMsgs.routes.segments.back().right_bound_ix = routeMsgs.routes.bounds.size();
            routeMsgs.routes.bounds.emplace_back();
            routeMsgs.routes.bounds.back().yaw_delta; //todo only needed in "main" segment for hdf5 logger
            routeMsgs.routes.bounds.back().marking = 0; // NONE = 0
            routeMsgs.routes.bounds.back().curvature; //todo only needed in "main" segment for hdf5 logger

            auto bound = isLeft ? lanelet.leftBound() : lanelet.rightBound();
            int numSegments = ceil(geometry::length(bound));
            auto highResolutionBound = resamplePoints(bound, numSegments);
            routeMsgs.routes.bounds.back().bound.poses.resize(highResolutionBound.size());
            for (uint i = 0; i < highResolutionBound.size(); ++i) {
                routeMsgs.routes.bounds.back().bound.poses.at(i).pose.position.x = highResolutionBound.at(i).x();
                routeMsgs.routes.bounds.back().bound.poses.at(i).pose.position.y = highResolutionBound.at(i).y();
                routeMsgs.routes.bounds.back().bound.poses.at(i).pose.position.z = highResolutionBound.at(i).z();
            }

            for (auto & attribute: bound.attributes()) {
                //linemarkings in l3 pilot? format NOT_APPLICABLE = -1, NONE = 0, CONTINUOUS = 1, DASHED = 2, DOTS = 3, DOUBLE = 4, OTHER = 5, UNKNOWN = 9
                if (attribute.second == "dashed") {
                    routeMsgs.routes.bounds.back().marking = 2;
                    break;
                }
                if (attribute.second == "solid") {
                    routeMsgs.routes.bounds.back().marking = 1;
                    break;
                }
            }
            return 0;
        }

        bool route_planner::getNewLaneletRoute() {
            route = routingGraphEmergency->getRoute(currentLanelet, goalLanelet);
            if (!route.has_value()) {
                std::cout << "something went wrong, no available route for your start and goal position possible: " << currentLanelet << " goal: " << goalLanelet << std::endl;
                std::cout << "curr ll id: " << currentLanelet.id() << " goal ll id: " << goalLanelet.id() << std::endl;
                return false;
            }
            return true;
        }

        bool route_planner::checkADavailability(double distance_to_lanelet) {
            if (distance_to_lanelet <
                4) { //car needs to be at least 4 meters to the next lanelet to be allowed to activate AD
                std::cout << "AD available: " << distance_to_lanelet << std::endl;
                return true;
            } else {
                std::cout << "AD not available: " << distance_to_lanelet << std::endl;
                return false;
            }
        }

        void route_planner::vizualizeNewRoute(new_route_msgs::msg::RouteStamped &routeMsgs) {
            visualization_msgs::msg::MarkerArray pathsMarker;
            pathsMarker.markers.emplace_back();
            pathsMarker.markers.at(0).action = visualization_msgs::msg::Marker::DELETEALL;
            for (uint i = 0; i < routeMsgs.routes.segments.size(); ++i) {
                const auto segment = routeMsgs.routes.segments.at(i);
                pathsMarker.markers.emplace_back(); //new path
                pathsMarker.markers.back().header.frame_id = namesp + "base_link";
                pathsMarker.markers.back().ns = "ll id: " + std::to_string(segment.lanelet_id) + " seg id: " + std::to_string(i);
                pathsMarker.markers.back().action = visualization_msgs::msg::Marker::ADD;
                pathsMarker.markers.back().id = i;
                pathsMarker.markers.back().type = visualization_msgs::msg::Marker::LINE_STRIP;
                pathsMarker.markers.back().scale.x = 0.1;
                pathsMarker.markers.back().color.a = 1.0;
                if (segment.lanetype == 1) { //EM
                    if (routeMsgs.routes.not_in_route_segment_index > (__int16_t)i) {
                        pathsMarker.markers.back().color.r = 1.0f;
                    } else {
                        pathsMarker.markers.back().color.r = 0.5f;
                        pathsMarker.markers.back().scale.x = 0.05;
                    }
                    pathsMarker.markers.back().color.g = 0.0f;
                    pathsMarker.markers.back().color.b = 0.0f;
                } else if (segment.lanetype == 2) { //MA
                    pathsMarker.markers.back().color.r = 0.0f;
                    pathsMarker.markers.back().color.g = 0.0f;
                    if (routeMsgs.routes.not_in_route_segment_index > (__int16_t)i) {
                        pathsMarker.markers.back().color.b = 1.0f;
                    } else {
                        pathsMarker.markers.back().color.b = 0.5f;
                        pathsMarker.markers.back().scale.x = 0.05;
                    }
                } else {
                    pathsMarker.markers.back().color.r = 0.0f;
                    if (routeMsgs.routes.not_in_route_segment_index > (__int16_t)i) {
                        pathsMarker.markers.back().color.g = 1.0f;
                    } else {
                        pathsMarker.markers.back().color.g = 0.5f;
                        pathsMarker.markers.back().scale.x = 0.05;
                    }
                    pathsMarker.markers.back().color.b = 0.0f;
                }
                for (uint j = 1; j < segment.centerline.poses.size(); ++j) { //start at 1 so there is a gap between lanelets :)
                    auto & point = segment.centerline.poses.at(j).pose.position;
                    geometry_msgs::msg::Point mp;
                    mp = point;
                    pathsMarker.markers.back().points.emplace_back(mp);
                }
            }
            pub_pathsMarker->publish(pathsMarker);
        }

        double route_planner::lengthOfNavMsgs(nav_msgs::msg::Path & path) {
            if (path.poses.empty() || path.poses.size() == 1) {
                std::cerr << "ERROR: lengthOfNavMsgs size < 2" << std::endl;
                return 1.0; }

            double length = 0;
            for (uint i = 1; i < path.poses.size(); ++i) {
                if (pDimensions == 3) {
                    length += distance_two_points_3d(path.poses.at(i-1).pose.position, path.poses.at(i).pose.position);
                }
                else {
                    length += distance_two_points_2d(path.poses.at(i-1).pose.position, path.poses.at(i).pose.position);
                }
            }
            return length;
        }

        void route_planner::segmentCreationLoop(const ConstLanelet &lanelet, new_route_msgs::msg::RouteStamped &new_route_out, std::unordered_map<long, __int16_t> & idToSegmentIndexMap) {
            auto result = idToSegmentIndexMap.emplace(lanelet.id(), new_route_out.routes.segments.size());
            if (!result.second) {
                return; //current lanelet already a segment, skip
            }
            initAndFillLaneletProperties(lanelet, new_route_out);
            std::vector<ConstLanelet> leftR;
            std::vector<ConstLanelet> rightR;
            std::vector<ConstLanelet> prevR;
            std::vector<ConstLanelet> nextR;
            if (new_route_out.routes.not_in_route_segment_index == 0) {
                auto temp1 = route->leftRelation(lanelet);
                if (temp1.has_value()) leftR.emplace_back(temp1.value().lanelet); //todo we ignore if it has more than one, not supported ...
                temp1 = route->rightRelation(lanelet);
                if (temp1.has_value()) rightR.emplace_back(temp1.value().lanelet); //todo we ignore if it has more than one, not supported ...
                auto temp2 = route->previousRelations(lanelet);
                for (auto & ll : temp2) {
                    prevR.emplace_back(ll.lanelet);
                }
                temp2 = route->followingRelations(lanelet);
                for (auto & ll : temp2) {
                    nextR.emplace_back(ll.lanelet);
                }
            }

            auto temp = routingGraphEmergency->leftRelations(lanelet); //todo we ignore if it has more than one, not supported ...
            for (auto & ll : temp) {
                if (!contains(leftR, ll.lanelet)) {
                    leftR.emplace_back(ll.lanelet);
                }
            }
            temp = routingGraphEmergency->rightRelations(lanelet); //todo we ignore if it has more than one, not supported ...
            for (auto & ll : temp) {
                if (!contains(rightR, ll.lanelet)) {
                    rightR.emplace_back(ll.lanelet);
                }
            }
            temp = routingGraphEmergency->previousRelations(lanelet); //todo we ignore if it has more than one, not supported ...
            for (auto & ll : temp) {
                if (!contains(prevR, ll.lanelet)) {
                    prevR.emplace_back(ll.lanelet);
                }
            }
            temp = routingGraphEmergency->followingRelations(lanelet); //todo we ignore if it has more than one, not supported ...
            for (auto & ll : temp) {
                if (!contains(nextR, ll.lanelet)) {
                    nextR.emplace_back(ll.lanelet);
                }
            }

            for (uint i = 0; i < 4; ++i) {
                switch (i) {
                    case NEXT: {
                        for (auto& ll: nextR) {
                            auto indexOfID = idToSegmentIndexMap.find(ll.id());
                            if (indexOfID != idToSegmentIndexMap.end()) {
                                new_route_out.routes.segments.back().segment_front_ixs.emplace_back(indexOfID->second);
                                short curId = new_route_out.routes.segments.size() - 1;
                                if (!contains(new_route_out.routes.segments.at(indexOfID->second).segment_back_ixs, curId)) {
                                    new_route_out.routes.segments.at(indexOfID->second).segment_back_ixs.emplace_back(curId);
                                }
                            }
                        }
                        break;
                    }
                    case RIGHT: {
                        initAndFillBoundProperties(lanelet, new_route_out, false);
                        if (!rightR.empty()) { // no neighbour but bound :)
                            auto indexOfID = idToSegmentIndexMap.find(rightR.at(0).id());
                            if (indexOfID != idToSegmentIndexMap.end()) {
                                new_route_out.routes.segments.back().segment_right_ix = indexOfID->second;
                                new_route_out.routes.segments.at(indexOfID->second).segment_left_ix = (__int16_t) (new_route_out.routes.segments.size() - 1);
                                new_route_out.routes.segments.at(indexOfID->second).left_bound_ix = new_route_out.routes.segments.back().right_bound_ix;
                                // todo only do this shared bounds for straights or we need to first know the lenght of the outest bound, because parallel corners, the inside bound is shorter and the outside bound much longer!
                            }
                        }
                        break;
                    }
                    case PREV: {
                        for (auto& ll: prevR) {
                            auto indexOfID = idToSegmentIndexMap.find(ll.id());
                            if (indexOfID != idToSegmentIndexMap.end()) {
                                new_route_out.routes.segments.back().segment_back_ixs.emplace_back(indexOfID->second);
                                short curId = new_route_out.routes.segments.size() - 1;
                                if (!contains(new_route_out.routes.segments.at(indexOfID->second).segment_front_ixs, curId)) {
                                    new_route_out.routes.segments.at(indexOfID->second).segment_front_ixs.emplace_back(curId);
                                }
                            }
                        }
                        break;
                    }
                    case LEFT: {
                        initAndFillBoundProperties(lanelet, new_route_out, true);
                        if (!leftR.empty()) { // no neighbour but bound :)
                            auto indexOfID = idToSegmentIndexMap.find(leftR.at(0).id());
                            if (indexOfID != idToSegmentIndexMap.end()) {
                                new_route_out.routes.segments.back().segment_left_ix = indexOfID->second;
                                new_route_out.routes.segments.at(indexOfID->second).segment_right_ix = (__int16_t) (new_route_out.routes.segments.size() - 1);
                                new_route_out.routes.segments.at(indexOfID->second).right_bound_ix = new_route_out.routes.segments.back().left_bound_ix;
                                // todo only do this shared bounds for straights or we need to first know the lenght of the outest bound, because parallel corners, the inside bound is shorter and the outside bound much longer!
                            }
                        }
                        break;
                    }
                }
            }
        }

        void route_planner::calculateCenterlinesForSegments(new_route_msgs::msg::RouteStamped &new_route_out, const LaneletLayer& testLanelets) {
            uint i = new_route_out.routes.not_in_route_segment_index; // 0 when inbound routes, will be set before the next run ;)
            for (; i < new_route_out.routes.segments.size(); ++i) {
                auto & segment = new_route_out.routes.segments.at(i);
                const uint leftSize = new_route_out.routes.bounds.at(segment.left_bound_ix).bound.poses.size();
                const uint rightSize = new_route_out.routes.bounds.at(segment.right_bound_ix).bound.poses.size();

                if (leftSize != rightSize){
                    bool isLeft = leftSize > rightSize;
                    const uint longerSize = std::max(leftSize, rightSize);
                    const ConstLineString3d & bound = isLeft ? testLanelets.find(segment.lanelet_id)->rightBound() : testLanelets.find(segment.lanelet_id)->leftBound();
                    auto highResolutionBound = resamplePoints(bound, static_cast<int32_t>(longerSize - 1));
                    segment.centerline.poses.resize(longerSize);
                    for (uint j = 0; j < longerSize; ++j) {
                        if (isLeft){
                            const auto leftPoint = new_route_out.routes.bounds.at(segment.left_bound_ix).bound.poses.at(j).pose.position;
                            const auto& rightPoint = highResolutionBound[j];
                            segment.centerline.poses.at(j).pose.position.x = (leftPoint.x + rightPoint.x()) / 2;
                            segment.centerline.poses.at(j).pose.position.y = (leftPoint.y + rightPoint.y()) / 2;
                            if (pDimensions == 2) {
                                segment.centerline.poses.at(j).pose.position.z = 0;
                            }
                            else {
                                segment.centerline.poses.at(j).pose.position.z = (leftPoint.z + rightPoint.z()) / 2;
                            }
                        } else {
                            const auto& leftPoint = highResolutionBound[j];
                            const auto rightPoint = new_route_out.routes.bounds.at(segment.right_bound_ix).bound.poses.at(j).pose.position;
                            segment.centerline.poses.at(j).pose.position.x = (leftPoint.x() + rightPoint.x) / 2;
                            segment.centerline.poses.at(j).pose.position.y = (leftPoint.y() + rightPoint.y) / 2;
                            if (pDimensions == 2) {
                                segment.centerline.poses.at(j).pose.position.z = 0;
                            }
                            else {
                                segment.centerline.poses.at(j).pose.position.z = (leftPoint.z() + rightPoint.z) / 2;
                            }
                        }
                    }
                }
                else {
                    segment.centerline.poses.resize(leftSize);
                    for (uint j = 0; j < segment.centerline.poses.size(); ++j) {
                        const auto leftPoint = new_route_out.routes.bounds.at(segment.left_bound_ix).bound.poses.at(j).pose.position;
                        const auto rightPoint = new_route_out.routes.bounds.at(segment.right_bound_ix).bound.poses.at(j).pose.position;
                        segment.centerline.poses.at(j).pose.position.x = (leftPoint.x + rightPoint.x) / 2;
                        segment.centerline.poses.at(j).pose.position.y = (leftPoint.y + rightPoint.y) / 2;
                        if (pDimensions == 2) {
                            segment.centerline.poses.at(j).pose.position.z = 0;
                        }
                        else {
                            segment.centerline.poses.at(j).pose.position.z = (leftPoint.z + rightPoint.z) / 2;
                        }
                    }
                }
                segment.centerline.poses.erase(segment.centerline.poses.begin());
            }
        }

        int route_planner::testNewRouteMsgs(const new_route_msgs::msg::RouteStamped &stamped) {
            for (const auto & segment : stamped.routes.segments) {
                if (segment.left_bound_ix == -1 || segment.right_bound_ix == -1){
                    std::cerr << "testNewRouteMsgs: Bound Test failed! Segment with llid: " << segment.lanelet_id
                    << " had missinig bound id. \n All segments always need to have left and right bound, to be valid!" << std::endl;
                    return -1;
                }
            }
            return 0;
        }
    }   // namespace lanelet2_route_planner
}  // namespace FHAC

#include "rclcpp_components/register_node_macro.hpp"
// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
//CLASS_LOADER_REGISTER_CLASS(FHAC::route_planner, rclcpp_lifecycle::LifecycleNode)

RCLCPP_COMPONENTS_REGISTER_NODE(FHAC::lanelet2_route_planner::route_planner)

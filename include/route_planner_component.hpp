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

#ifndef COMPOSITION__ROUTE_PLANNING_COMPONENT_HPP_
#define COMPOSITION__ROUTE_PLANNING_COMPONENT_HPP_

#include <chrono>
#include <iostream>
#include <memory>
#include <string>
#include "visibility_control_route_planning.h"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include "lifecycle_msgs/msg/transition.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include <lanelet2_projection/UTM.h>
#include <lanelet2_routing/RoutingGraph.h>
#include <lanelet2_io/Io.h>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <new_route_msgs/msg/route_stamped.hpp>
#include <std_msgs/msg/float64.hpp>
#include <lanelet2_projection/LocalCartesian.h>
#include "adp_core_msgs/msg/object_array_stamped.hpp"
#include "lanelet_map_msgs/srv/get_map.hpp"
// #include "lifecycle_msgs/srv/change_state.hpp"
// #include "lifecycle_msgs/srv/get_state.hpp"

#include <lanelet2_routing/Route.h>
#include <new_route_msgs/msg/detail/route_stamped__struct.hpp>


constexpr char DEFAULT_NODE_NAME[] = "route_planner";

using namespace lanelet;

namespace FHAC
{
    namespace lanelet2_route_planner
    {
        class route_planner : public rclcpp_lifecycle::LifecycleNode{
        public: ROUTE_PLANNING_PUBLIC route_planner(const rclcpp::NodeOptions & options);
            /// Transition callback for state error on_error callback is being called when the lifecycle node enters the "error" state.
            rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_error(const rclcpp_lifecycle::State& previous_state);
            /// Transition callback for state shutting down on_shutdown callback is being called when the lifecycle node enters the "shutting down" state.
            rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_shutdown(const rclcpp_lifecycle::State& previous_state);
            /// Transition callback for state configuring
            /** on_configure callback is being called when the lifecycle node enters the "configuring" state.
            * Depending on the return value of this function, the state machine either invokes a transition to the "inactive" state or stays
            * in "unconfigured". TRANSITION_CALLBACK_SUCCESS transitions to "inactive" TRANSITION_CALLBACK_FAILURE transitions to "unconfigured"
            * TRANSITION_CALLBACK_ERROR or any uncaught exceptions to "errorprocessing" */
            rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_configure(const rclcpp_lifecycle::State&);
            /// Transition callback for state activating
            /** on_activate callback is being called when the lifecycle node enters the "activating" state. Depending on the return value of this function, the state machine
            * either invokes a transition to the "active" state or stays in "inactive".
            * TRANSITION_CALLBACK_SUCCESS transitions to "active" TRANSITION_CALLBACK_FAILURE transitions to "inactive"
            * TRANSITION_CALLBACK_ERROR or any uncaught exceptions to "errorprocessing" */
            rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_activate(const rclcpp_lifecycle::State&);
            /// Transition callback for state deactivating
            /** on_deactivate callback is being called when the lifecycle node enters the "deactivating" state. Depending on the return value of this function, the state machine
            * either invokes a transition to the "inactive" state or stays in "active". TRANSITION_CALLBACK_SUCCESS transitions to "inactive"
            * TRANSITION_CALLBACK_FAILURE transitions to "active" TRANSITION_CALLBACK_ERROR or any uncaught exceptions to "errorprocessing" */
            rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State&);
            /// Transition callback for state cleaningup
            /** on_cleanup callback is being called when the lifecycle node enters the "cleaningup" state. Depending on the return value of this function, the state machine
            * either invokes a transition to the "unconfigured" state or stays in "inactive". TRANSITION_CALLBACK_SUCCESS transitions to "unconfigured"
            * TRANSITION_CALLBACK_FAILURE transitions to "inactive" TRANSITION_CALLBACK_ERROR or any uncaught exceptions to "errorprocessing" */
            rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State&);

        protected:
            // Initialization functions
            void initParameters(); // init services get params init publishers start/stop functions

            // Callbacks
            void timer_callback(); // publish route_pub
            void gps_navsat_callback(sensor_msgs::msg::NavSatFix::SharedPtr msg);
            void gps_heading_callback(std_msgs::msg::Float64::SharedPtr msg);
            void gps_velocity_callback(std_msgs::msg::Float64::SharedPtr msg);
            void object_callback(adp_core_msgs::msg::ObjectArrayStamped::SharedPtr msg);
            rcl_interfaces::msg::SetParametersResult on_parameter_change(std::vector<rclcpp::Parameter> parameters);

            static double distance_two_points_2d(const geometry_msgs::msg::Point& a, const geometry_msgs::msg::Point& b);

            static double distance_two_points_3d(const geometry_msgs::msg::Point& a, const geometry_msgs::msg::Point& b);
        private:
            /////////////////////////////// Parameter variables
            bool pDebugMode = false;
            std::string pOsm_file;
            int pDimensions = 2;
            int pPubRate = 1000; // ms
            double pathResolution = 1.0; //todo add to parameters

            /////////////////////////////// Dynamic params / Parameters that can be changed at runtime => validation through callback
            int64_t pToLaneletID = 0; // id of destination Lanelet
            double pGoalLon = 0.0;
            double pGoalLat = 0.0;
            double temppGoalLat = 0.0;
            double pGoalEle = 0.0;

            /////////////////////////////// local variables
            struct route_struct{
                std::vector<std::vector<ConstLanelets>> lanesBlocks;
                std::vector<bool> direction; // of lane change false = left, true = right
                std::vector<int> lane; //lane that has lanechange for that block
            };
            double gps_velocity_ms = 0;
            double distanceDriven_m = 0;
            bool mapIsSetup = false;
            bool gpsfixReceived = false;
            GPSPoint currentPosition;
            GPSPoint origin;
            enum direction{
                NEXT, RIGHT, PREV, LEFT
            };
            geometry_msgs::msg::PointStamped local_position;
            double gps_heading;
            Origin mapOrigin; // set once at startup of the node with current GPS position
            LaneletMapPtr map;
            routing::RoutingGraphUPtr routingGraphCar;
            routing::RoutingGraphUPtr routingGraphEmergency;
            Lanelet startLanelet;
            Lanelet currentLanelet;
            long closestLanelet_id;
            ConstLaneletOrAreas blacklistedLanelets;
            Lanelet goalLanelet;
            traffic_rules::TrafficRulesPtr trafficRulesCar;
            traffic_rules::TrafficRulesPtr trafficRulesEmergency;
            bool need_new_route = true; //if true, timer callback calculates a new route
            bool radarIsOn = false;
            ConstLanelets behindVec;
            bool gotLaneletsOutOfRoute = false;
            Optional<routing::Route> route;
            enum laneTypes_enum { NORMAL, EMERGENCY, MOTORWAY_ACCES, MOTORWAY_EXIT }; // for route_message 0 = normal, 1 = em, 2 = ma, 3 = me

            /////////////////////////////// Utility functions
            void reset(); // resetting all timer, subscriber, publisher
            void setupMap();
            Lanelet  getCurrNearestLanelet(double lat, double lon, double ele, double &distance);
            Lanelet  getCurrNearestLanelet(double lat, double lon, double ele);
            LineString3d generateFineCenterlineMod(const ConstLanelet & lanelet_obj, double resolution, std::vector<float>& widths);

            void publishMapVisualization() const;
            void lanelet_map_service(const std::shared_ptr<lanelet_map_msgs::srv::GetMap::Request>& request,
                                     const std::shared_ptr<lanelet_map_msgs::srv::GetMap::Response>& response);

            /////////////////////////////// Helper function for better Parameter handling
            template<typename T>
            void getParam(std::string paramName, T defValue, T& outVal, std::string log_info=std::string());
            void getRosPathFromLanelet(const ConstLanelets& lanelets, ulong& allPointsFrameIDcount, nav_msgs::msg::Path& path, std::vector<float> pathwidth, projection::LocalCartesianProjector& mapProjector);
            void getYawAngleDelta(std::vector<ConstLanelets> lanelets, int currLanelet);
            template <typename T>
            bool contains(const std::vector<T>& vec, const T& value) {
                return std::find(vec.begin(), vec.end(), value) != vec.end();
            }

            /////////////////////////////// subscribers
            rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_navsat_fix_sub;
            rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr gps_heading_sub;
            rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr gps_velocity_sub;

            /////////////////////////////// publishers
            std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<new_route_msgs::msg::RouteStamped>> local_route_pub;
            std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<visualization_msgs::msg::MarkerArray>> pub_pathsMarker;
            std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<visualization_msgs::msg::MarkerArray>> pub_oldPathsMarker;
            std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>> shortest_pub;
            std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::PointStamped>> local_position_pub; // publish curr_pos in loc_cart
            std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Float64>> local_heading_pub;
            std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<visualization_msgs::msg::MarkerArray>> lanelets_viz_pub; //lanes for rviz
            rclcpp::TimerBase::SharedPtr timer_;
            std::string namesp;

            ulong closest_index(geometry_msgs::msg::Point point, const nav_msgs::msg::Path &path);

            static double distance_two_points_2d(Eigen::Matrix<double, 3, 1> a, geometry_msgs::msg::Point b);

            static double distance_two_points_2d(Eigen::Matrix<double, 3, 1> a, Eigen::Matrix<double, 3, 1> b);
            double calculate2PointsHeading(double y1, double x1, double y2, double x2);
            double find_radius(double x1, double y1, double x2, double y2, double x3, double y3);
            std::vector<Eigen::Matrix<double,3,1>> getLanemarking(const ConstLanelet &lanelet, bool leftTrueRightFalse);

            // -----> services
            rclcpp::Service<lanelet_map_msgs::srv::GetMap>::SharedPtr map_service;
            // <------ services
            double getRemainingLength(nav_msgs::msg::Path & path);

            __int16_t initAndFillLaneletProperties(const ConstLanelet &lanelet, new_route_msgs::msg::RouteStamped &routeMsgs);

            __int16_t initAndFillBoundProperties(const ConstLanelet &lanelet, new_route_msgs::msg::RouteStamped &routeMsgs, bool isLeft);

            bool getNewLaneletRoute();

            bool checkADavailability(double distance_to_lanelet);

            static double laneletLenght(const ConstLanelet& ll);

            void vizualizeNewRoute(new_route_msgs::msg::RouteStamped &routeMsgs);

            double lengthOfNavMsgs(nav_msgs::msg::Path & path);

            LaneletMapPtr findNearbyLanelets(double radiusMeters) const;

            void segmentCreationLoop(const ConstLanelet & lanelet, new_route_msgs::msg::RouteStamped & new_route_out, std::unordered_map<long, __int16_t> & idToSegmentIndexMap);

            void calculateCenterlinesForSegments(new_route_msgs::msg::RouteStamped &new_route_out, const LaneletLayer& testLanelets);

            static int testNewRouteMsgs(const new_route_msgs::msg::RouteStamped &stamped);
        };
    }  // lanelet2_route_planner
}  // namespace FHAC
#endif  // COMPOSITION__ROUTE_PLANNING_COMPONENT_HPP_
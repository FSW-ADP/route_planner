cmake_minimum_required(VERSION 3.5)

project(route_planner)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# if CMAKE_BUILD_TYPE is not specified, take 'Release' as default
IF(NOT CMAKE_BUILD_TYPE)
    SET(CMAKE_BUILD_TYPE Release)
ENDIF(NOT CMAKE_BUILD_TYPE)



##########################################################
#######             INCLUDES AND LIBS            #########
##########################################################
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(example_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rcutils REQUIRED)
find_package(std_msgs REQUIRED)
find_package(new_route_msgs REQUIRED)
find_package(adp_core_msgs REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(class_loader REQUIRED)
find_package(rmw_implementation REQUIRED)
find_package(no_stop_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(lanelet_map_msgs REQUIRED)
find_package(lanelet2_core REQUIRED)
find_package(lanelet2_projection REQUIRED)
find_package(lanelet2_routing REQUIRED)
find_package(lanelet2_traffic_rules REQUIRED)
##########################################################


##########################################################
#######             INCLUDES AND LIBS            #########
##########################################################
include_directories(
        include
        ${CMAKE_CURRENT_SOURCE_DIR}/src
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${rclcpp_lifecycle_INCLUDE_DIRS}
        ${lifecycle_msgs_INCLUDE_DIRS}
        ${rclcpp_INCLUDE_DIRS}
        ${class_loader_INCLUDE_DIRS}
        ${rmw_implementation_INCLUDE_DIRS}
        ${std_msgs_INCLUDE_DIRS}
        ${geometry_msgs_INCLUDE_DIRS}
        ${sensor_msgs_INCLUDE_DIRS}
)

##########################################################


##########################################################
#######         Component and Executable         #########
##########################################################
# create ament index resource which references the libraries in the binary dir
set(node_plugins "")

add_library(route_planner_component SHARED ${CMAKE_CURRENT_SOURCE_DIR}/src/route_planner_component.cpp)
target_compile_definitions(route_planner_component PRIVATE "ROUTE_PLANNER_BUILDING_DLL")
target_link_libraries(route_planner_component
        ${rclcpp_lifecycle_LIBRARIES}
        )

ament_target_dependencies(
        route_planner_component
        "rclcpp_lifecycle"
        "rclcpp"
        "std_msgs"
        "class_loader"
        "rclcpp_components"
        "geometry_msgs"
        "sensor_msgs"
        "nav_msgs"
        "visualization_msgs"
        "lanelet2_core"
        "lanelet2_projection"
        "lanelet2_routing"
        "adp_core_msgs"
        "lanelet_map_msgs"
        "no_stop_msgs"
        "new_route_msgs"
)

rclcpp_components_register_nodes(route_planner_component "FHAC::route_planner")
set(node_plugins "${node_plugins}FHAC::route_planner;$<TARGET_FILE:route_planner_component>\n")

# since the package installs libraries without exporting them
# it needs to make sure that the library path is being exported
if(NOT WIN32)
    ament_environment_hooks(
            "${ament_cmake_package_templates_ENVIRONMENT_HOOK_LIBRARY_PATH}")
endif()


add_executable(route_planner_composition ${CMAKE_CURRENT_SOURCE_DIR}/src/route_planner_composition.cpp)
target_link_libraries(
        route_planner_composition
        route_planner_component
)

ament_target_dependencies(route_planner_composition
        "rclcpp"
        "lanelet2_projection"
        )
##########################################################


##########################################################
##############         INSTALLS         ##################
##########################################################
#install executable 
install(TARGETS
        route_planner_composition
        DESTINATION lib/${PROJECT_NAME}
        )

# install plugins
install(
        TARGETS route_planner_component
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin
)

# install header files
install(
        DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/include/
        DESTINATION include/${PROJECT_NAME}/
)

##########################################################


##########################################################
###########      Register package       ##################
##########################################################
ament_package()
##########################################################

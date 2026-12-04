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

#ifndef ROUTE_PLANNING__VISIBILITY_CONTROL_H_
#define ROUTE_PLANNING__VISIBILITY_CONTROL_H_

#ifdef __cplusplus
extern "C"
{
#endif

// This logic was borrowed (then namespaced) from the examples on the gcc wiki:
//     https://gcc.gnu.org/wiki/Visibility

#if defined _WIN32 || defined __CYGWIN__
  #ifdef __GNUC__
    #define ROUTE_PLANNING_EXPORT __attribute__ ((dllexport))
    #define ROUTE_PLANNING_IMPORT __attribute__ ((dllimport))
  #else
    #define ROUTE_PLANNING_EXPORT __declspec(dllexport)
    #define ROUTE_PLANNING_IMPORT __declspec(dllimport)
  #endif
  #ifdef ROUTE_PLANNING_BUILDING_DLL
    #define ROUTE_PLANNING_PUBLIC ROUTE_PLANNING_EXPORT
  #else
    #define ROUTE_PLANNING_PUBLIC ROUTE_PLANNING_IMPORT
  #endif
  #define ROUTE_PLANNING_PUBLIC_TYPE ROUTE_PLANNING_PUBLIC
  #define ROUTE_PLANNING_LOCAL
#else
  #define ROUTE_PLANNING_ROUTE_PLANNING __attribute__ ((visibility("default")))
  // #define ROUTE_PLANNING_ROUTE_PLANNING
  #if __GNUC__ >= 4
    #define ROUTE_PLANNING_PUBLIC __attribute__ ((visibility("default")))
    #define ROUTE_PLANNING_LOCAL  __attribute__ ((visibility("hidden")))
  #else
    #define ROUTE_PLANNING_PUBLIC
    #define ROUTE_PLANNING_LOCAL
  #endif
  #define ROUTE_PLANNING_PUBLIC_TYPE
#endif

#ifdef __cplusplus
}
#endif

#endif  // ROUTE_PLANNING__VISIBILITY_CONTROL_H_

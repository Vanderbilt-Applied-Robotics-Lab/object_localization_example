cmake_minimum_required(VERSION 3.8)
project(object_localization)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(OpenCV REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(kdl_parser REQUIRED)

## INCLUDE(S)
include_directories(include)

# executables
add_executable(object_localization src/object_localization.cpp)

# dependencies
ament_target_dependencies(object_localization
  rclcpp
  OpenCV
  ament_index_cpp
  kdl_parser
)

install(
  DIRECTORY images
  DESTINATION share/${PROJECT_NAME}
)
install(TARGETS object_localization
  DESTINATION lib/${PROJECT_NAME})

ament_package()


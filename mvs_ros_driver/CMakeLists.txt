cmake_minimum_required(VERSION 3.8)
project(mvs_ros_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-std=c++17)
endif()

# Platform-specific MVS library path
if(CMAKE_HOST_SYSTEM_PROCESSOR MATCHES "aarch64")
  link_directories(/opt/MVS/lib/aarch64/)
  message(STATUS "MVS: ARM64 detected")
elseif(CMAKE_HOST_SYSTEM_PROCESSOR MATCHES "x86_64")
  link_directories(/opt/MVS/lib/64/)
  message(STATUS "MVS: x86_64 detected")
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(OpenCV REQUIRED)

include_directories(
  /opt/MVS/include
  ${OpenCV_INCLUDE_DIRS}
)

add_executable(grabImgWithTrigger src/grab_trigger.cpp)

target_link_libraries(grabImgWithTrigger
  MvCameraControl
  ${OpenCV_LIBRARIES}
)

ament_target_dependencies(grabImgWithTrigger
  rclcpp
  sensor_msgs
  std_msgs
  cv_bridge
  image_transport
)

install(TARGETS grabImgWithTrigger
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch rviz_cfg
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

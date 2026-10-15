cmake_minimum_required(VERSION 3.5)
project(mrta_gazebo_text)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(gazebo_dev REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(OGRE REQUIRED OGRE)   # gazebo/rendering/MovableText.hh includes Ogre headers

add_library(mrta_text_label SHARED src/text_label.cpp)
target_include_directories(mrta_text_label PUBLIC ${OGRE_INCLUDE_DIRS})
target_link_libraries(mrta_text_label ${OGRE_LIBRARIES})
ament_target_dependencies(mrta_text_label gazebo_ros rclcpp std_msgs)

install(TARGETS mrta_text_label LIBRARY DESTINATION lib)

ament_package()

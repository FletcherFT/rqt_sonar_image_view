cmake_minimum_required(VERSION 3.10)
project(rqt_sonar_image_view)

# C++ + Qt automagic
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTORCC ON)

find_package(ament_cmake REQUIRED)
find_package(rqt_gui_cpp REQUIRED)
find_package(pluginlib REQUIRED)
find_package(class_loader REQUIRED)
find_package(Qt5Widgets REQUIRED)
find_package(image_transport REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(marine_acoustic_msgs REQUIRED)
find_package(Boost REQUIRED COMPONENTS filesystem system)
find_package(rclcpp_components REQUIRED)
find_package(sonar_image_proc REQUIRED)

# Headers / sources
set(rqt_sonar_image_view_SRCS
  src/rqt_sonar_image_view/image_view.cpp
  src/rqt_sonar_image_view/ratio_layouted_frame.cpp
)

set(rqt_sonar_image_view_HDRS
  include/rqt_sonar_image_view/image_view.h
  include/rqt_sonar_image_view/ratio_layouted_frame.h
)

set(CMAKE_AUTOUIC_SEARCH_PATHS "${CMAKE_CURRENT_SOURCE_DIR}/resource")

set(rqt_sonar_image_view_UIS
  resource/image_view.ui
)

add_library(${PROJECT_NAME} SHARED
  ${rqt_sonar_image_view_SRCS}
  ${rqt_sonar_image_view_HDRS}
  ${rqt_sonar_image_view_UIS}
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# Link Qt + ROS deps
target_link_libraries(${PROJECT_NAME}
  Qt5::Widgets
  ${geometry_msgs_TARGETS}
  ${marine_acoustic_msgs_TARGETS}
  class_loader::class_loader
  cv_bridge::cv_bridge
  image_transport::image_transport
  pluginlib::pluginlib
  rqt_gui_cpp::rqt_gui_cpp
  sonar_image_proc::sonar_image_proc
  sonar_image_proc::sonar_image_proc_components
)

# ament_target_dependencies(${PROJECT_NAME}
#   rqt_gui_cpp
#   pluginlib
#   class_loader
#   image_transport
#   cv_bridge
#   geometry_msgs
#   marine_acoustic_msgs
#   sonar_image_proc
# )

# Hide symbols (same as in ROS1)
class_loader_hide_library_symbols(${PROJECT_NAME})

# Export plugin description for rqt
pluginlib_export_plugin_description_file(rqt_gui plugin.xml)

# Install
install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION include/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.h" PATTERN "*.hpp"
)

install(FILES plugin.xml
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY resource
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/rqt_sonar_image_view
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

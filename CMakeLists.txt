cmake_minimum_required(VERSION 3.8)
project(cio_lio_rviz)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(cio_lio_msgs REQUIRED)
find_package(rviz_common REQUIRED)
find_package(rviz_rendering REQUIRED)
find_package(pluginlib REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(ament_index_cpp REQUIRED)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_AUTOMOC ON)
qt5_wrap_cpp(MOC_FILES
  include/cio_lio_rviz/cio_lio_map_display.hpp
)
add_library(cio_lio_map_display SHARED src/cio_lio_map_display.cpp ${MOC_FILES})
target_include_directories(cio_lio_map_display PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(cio_lio_map_display
  PUBLIC
    rviz_common
    rviz_rendering
    pluginlib
    cio_lio_msgs
    ament_index_cpp
    Eigen3
)
install(TARGETS cio_lio_map_display
        EXPORT export_cio_lio_rviz
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin
)
install(DIRECTORY include/
        DESTINATION include
)
install(FILES cio_lio_rviz.xml
        DESTINATION share/${PROJECT_NAME}
)


ament_export_include_directories(include)
ament_export_targets(export_cio_lio_rviz)
pluginlib_export_plugin_description_file(rviz_common cio_lio_rviz.xml)
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

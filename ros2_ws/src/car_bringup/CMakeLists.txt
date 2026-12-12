cmake_minimum_required(VERSION 3.16)
project(car_bringup)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

foreach(directory launch)
  if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/${directory}")
    install(DIRECTORY ${directory} DESTINATION share/${PROJECT_NAME})
  endif()
endforeach()

# Track new nested YAML/config files so an incremental colcon build installs them.
file(GLOB_RECURSE CAR_BRINGUP_CONFIG_FILES CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/config/*")
install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config)

find_package(gz_transport_vendor REQUIRED)
find_package(gz_msgs_vendor REQUIRED)
find_package(gz-transport13 REQUIRED)
find_package(gz-msgs10 REQUIRED)
find_package(gz_gui_vendor REQUIRED)
find_package(gz_rendering_vendor REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-gui8 REQUIRED)
find_package(gz-rendering8 REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)
find_package(Qt5 REQUIRED COMPONENTS Quick)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
set_source_files_properties(gui/SensorPanel.hh PROPERTIES SKIP_AUTOMOC ON)
add_library(CircuitView SHARED gui/CircuitView.cc gui/CircuitView.qrc gui/SensorPanel.cc)
ament_target_dependencies(CircuitView PUBLIC rclcpp sensor_msgs std_msgs)
set_target_properties(CircuitView PROPERTIES AUTOMOC ON AUTORCC ON)
target_compile_features(CircuitView PRIVATE cxx_std_17)
target_link_libraries(CircuitView PRIVATE
  gz-gui8::gz-gui8 gz-rendering8::gz-rendering8 gz-plugin2::register Qt5::Quick
  gz-transport13::gz-transport13 gz-msgs10::gz-msgs10)
install(TARGETS CircuitView LIBRARY DESTINATION lib/${PROJECT_NAME})
install(FILES gui/circuit.config DESTINATION share/${PROJECT_NAME}/gui)

ament_package()

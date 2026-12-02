cmake_minimum_required(VERSION 3.8)
project(intelligent_arm_grasp_planner)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(Eigen3 REQUIRED)

add_library(kinematics_reference src/kinematics_reference.cpp)
target_compile_features(kinematics_reference PUBLIC cxx_std_17)
target_include_directories(kinematics_reference PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(kinematics_reference PUBLIC Eigen3::Eigen)

ament_python_install_package(${PROJECT_NAME})
install(TARGETS kinematics_reference EXPORT export_kinematics_reference
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_kinematics_reference HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3)
ament_package()

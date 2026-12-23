cmake_minimum_required(VERSION 3.8)
project(test_pipeline)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(OpenCV REQUIRED)
find_package(utils REQUIRED)
find_package(app_config REQUIRED)
find_package(serial REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(autoaim_msgs REQUIRED)
find_package(deveice REQUIRED)
find_package(auto_aim REQUIRED)
find_package(auto_buff REQUIRED)
find_package(auto_base REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(Threads REQUIRED)

# Reuse the simulator's debug protocol companion without copying its implementation.
set(RM_AIM_SIM_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../rm_aim_sim" CACHE PATH
  "rm_aim_sim checkout containing examples/cpp/sim_debug.hpp")
if(NOT EXISTS "${RM_AIM_SIM_ROOT}/examples/cpp/sim_debug.hpp")
  message(FATAL_ERROR "Set RM_AIM_SIM_ROOT to the updated rm_aim_sim checkout")
endif()
add_executable(sim_standard3_node src/sim_standard3_node.cpp)
target_include_directories(sim_standard3_node PRIVATE include "${RM_AIM_SIM_ROOT}/examples/cpp")
target_compile_definitions(sim_standard3_node PRIVATE
  SIM_DEFAULT_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/../config/sim_standard3.yaml")
ament_target_dependencies(sim_standard3_node rclcpp Eigen3 utils app_config autoaim_msgs)
# Link components once; mixing them with libauto_aim.so duplicates the global logger.
target_link_libraries(sim_standard3_node
  auto_aim::auto_aim_detected auto_aim::auto_aim_tracker
  auto_aim::auto_aim_planner auto_aim::auto_aim_shooter ${OpenCV_LIBS}
  yaml-cpp nlohmann_json::nlohmann_json Threads::Threads)

add_executable(deep_node
  src/test_node_deep.cpp
)

add_executable(video_node
  src/video_node.cpp
)

add_executable(base_hit_node
  src/base_hit_node.cpp
)

add_library(base_hit_node_core STATIC
  src/base_hit_node_app.cpp
)

add_executable(camera_input_node
  src/camera_input_node.cpp
)

add_executable(dart_full_pipeline_node
  src/dart_full_pipeline_node.cpp
)

add_executable(cv_node
  src/test_node_cv.cpp
)

add_executable(aimer_node
  src/test_node_aimer.cpp
)

add_executable(capture_node
  src/capture_node.cpp
)

add_executable(gimbal_comm_test
  src/gimbal_comm_test.cpp
)

add_executable(camera_calib_node
  src/camera_calib_node.cpp
)

add_executable(handeye_calib_node
  src/handeye_calib_node.cpp
)

target_include_directories(deep_node PRIVATE
  include
)

target_include_directories(video_node PRIVATE
  include
)

target_include_directories(base_hit_node PRIVATE
  include
)

target_include_directories(base_hit_node_core PUBLIC
  include
)

target_include_directories(camera_input_node PRIVATE
  include
)

target_include_directories(dart_full_pipeline_node PRIVATE
  include
)

target_include_directories(cv_node PRIVATE
  include
)

target_include_directories(capture_node PRIVATE
  include
)

target_include_directories(camera_calib_node PRIVATE
  include
)

target_include_directories(handeye_calib_node PRIVATE
  include
)

target_include_directories(aimer_node  PRIVATE
  include
)

ament_target_dependencies(deep_node
  rclcpp
  Eigen3
  deveice
  auto_aim
  utils
  app_config
  serial
  autoaim_msgs
)

ament_target_dependencies(video_node
  Eigen3
  utils
  app_config
  deveice
  auto_aim
  auto_buff
)

ament_target_dependencies(base_hit_node
  rclcpp
  autoaim_msgs
  utils
  app_config
  deveice
  auto_base
)

ament_target_dependencies(base_hit_node_core
  rclcpp
  autoaim_msgs
  utils
  app_config
  deveice
  auto_base
)

ament_target_dependencies(camera_input_node
  utils
  app_config
  deveice
  auto_base
)

ament_target_dependencies(dart_full_pipeline_node
  rclcpp
  autoaim_msgs
  utils
  app_config
  deveice
  auto_base
)

ament_target_dependencies(cv_node
  rclcpp
  Eigen3
  deveice
  auto_aim
  utils
  app_config
  serial
  autoaim_msgs
)

ament_target_dependencies(capture_node
  rclcpp
  Eigen3
  deveice
  utils
  app_config
  serial
)

ament_target_dependencies(gimbal_comm_test
  utils
  serial
)

ament_target_dependencies(camera_calib_node
  utils
)

ament_target_dependencies(handeye_calib_node
  utils
  app_config
)

ament_target_dependencies(aimer_node
  rclcpp
  Eigen3
  deveice
  auto_aim
  utils
  app_config
  serial
  autoaim_msgs
)

target_link_libraries(deep_node
  ${OpenCV_LIBS}
  deveice::deveice
  auto_aim::auto_aim
)

target_link_libraries(video_node
  ${OpenCV_LIBS}
  deveice::deveice
  auto_aim::auto_aim
  auto_buff::auto_buff
)

target_link_libraries(base_hit_node
  ${OpenCV_LIBS}
  deveice::deveice
  auto_base::auto_base
  base_hit_node_core
)

target_link_libraries(base_hit_node_core
  ${OpenCV_LIBS}
  deveice::deveice
  auto_base::auto_base
)

target_link_libraries(camera_input_node
  ${OpenCV_LIBS}
  deveice::deveice
  auto_base::auto_base
)

target_link_libraries(dart_full_pipeline_node
  ${OpenCV_LIBS}
  deveice::deveice
  auto_base::auto_base
  base_hit_node_core
)

target_link_libraries(cv_node
  ${OpenCV_LIBS}
  deveice::deveice
  auto_aim::auto_aim
)

target_link_libraries(capture_node
  ${OpenCV_LIBS}
  deveice::deveice
)

target_link_libraries(camera_calib_node
  ${OpenCV_LIBS}
  yaml-cpp
)

target_link_libraries(handeye_calib_node
  ${OpenCV_LIBS}
  yaml-cpp
)

target_link_libraries(aimer_node
  ${OpenCV_LIBS}
  deveice::deveice
  auto_aim::auto_aim
)

install(TARGETS
  sim_standard3_node
  deep_node
  video_node
  base_hit_node
  camera_input_node
  dart_full_pipeline_node
  cv_node
  capture_node
  camera_calib_node
  handeye_calib_node
  aimer_node
  gimbal_comm_test
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(FILES ../config/sim_standard3.yaml DESTINATION share/${PROJECT_NAME}/config)

if(BUILD_TESTING)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_executable(sim_client_test test/sim_client_test.cpp)
  target_include_directories(sim_client_test PRIVATE include "${RM_AIM_SIM_ROOT}/examples/cpp")
  target_link_libraries(sim_client_test ${OpenCV_LIBS} nlohmann_json::nlohmann_json Threads::Threads)
  add_test(NAME sim_mailbox_roundtrip
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/sim_integration.py
      --client $<TARGET_FILE:sim_client_test>)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

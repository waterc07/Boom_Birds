# ******************************************************************************
# @file           : CMakeLists.txt
# @brief          : 安装任务编排 Python 包及其实机启动文件和配置。
# ******************************************************************************
# @author         : water_c
# ******************************************************************************

cmake_minimum_required(VERSION 3.8)
project(boom_birds_bringup)

find_package(ament_cmake REQUIRED)
find_package(Python3 COMPONENTS Interpreter REQUIRED)

# Python 构建文件写入本包的 CMake binary 目录。
set(BB_INSTALL_SCRIPT "${CMAKE_CURRENT_BINARY_DIR}/install_${PROJECT_NAME}.cmake")
file(GENERATE OUTPUT "${BB_INSTALL_SCRIPT}" CONTENT
"execute_process(
  COMMAND bash \"${CMAKE_CURRENT_SOURCE_DIR}/../../cmake/install_python_package.sh\" \"${Python3_EXECUTABLE}\" \"${CMAKE_CURRENT_SOURCE_DIR}\" \"${CMAKE_INSTALL_PREFIX}\" \"${CMAKE_CURRENT_BINARY_DIR}\" \"${PROJECT_NAME}\"
  RESULT_VARIABLE _bbResult
  OUTPUT_VARIABLE _bbOutput
  ERROR_VARIABLE _bbOutput
)
if(NOT _bbResult EQUAL 0)
  message(FATAL_ERROR \"${PROJECT_NAME} 安装失败：\${_bbOutput}\")
endif()
")
install(SCRIPT "${BB_INSTALL_SCRIPT}")

# 运行配置随它的属主模块一起安装（各包的 config/ 由本包安装）。
install(DIRECTORY config launch
        DESTINATION share/${PROJECT_NAME}
        PATTERN "__pycache__" EXCLUDE PATTERN "*.pyc" EXCLUDE)

# 航点进程单独加入 Python 路径，避免 config、control 等短包名影响其他 ROS 节点。
set(FLIGHT_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../flight")
set(FLIGHT_INSTALL "lib/${PROJECT_NAME}/flight")
install(PROGRAMS "${FLIGHT_ROOT}/scripts/waypoint_flight" DESTINATION lib/${PROJECT_NAME})
foreach(module config control maps mission navigation onboard perception planning)
  install(DIRECTORY "${FLIGHT_ROOT}/${module}" DESTINATION "${FLIGHT_INSTALL}"
          FILES_MATCHING PATTERN "*.py" PATTERN "*.json"
          PATTERN "__pycache__" EXCLUDE PATTERN "test_*" EXCLUDE
          PATTERN "rmuc2027_global_index.py" EXCLUDE PATTERN "rmuc2027_scene_vision.py" EXCLUDE)
endforeach()
install(FILES "${FLIGHT_ROOT}/assets/rmuc2027_plates.json" DESTINATION "${FLIGHT_INSTALL}/assets")
add_library(waypoint_ray SHARED "${FLIGHT_ROOT}/native/rmuc2027_raymap.cpp")
target_compile_features(waypoint_ray PRIVATE cxx_std_17)
set_target_properties(waypoint_ray PROPERTIES PREFIX "" OUTPUT_NAME "ray")
install(TARGETS waypoint_ray LIBRARY DESTINATION "${FLIGHT_INSTALL}/onboard")

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(boom_birds_bringup_unit test
    APPEND_ENV PYTHONPATH="${CMAKE_INSTALL_PREFIX}/lib/python3.12/site-packages")
endif()

ament_package()

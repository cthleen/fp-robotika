cmake_minimum_required(VERSION 3.16)
project(fp_robotika_b2w LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim8 REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

add_library(b2w_gazebo SHARED gazebo/controller.cc)
target_link_libraries(b2w_gazebo PRIVATE gz-sim8::gz-sim8)
target_compile_features(b2w_gazebo PRIVATE cxx_std_17)

set(requirements "${CMAKE_CURRENT_SOURCE_DIR}/gazebo/requirements.txt")
set(venv "${CMAKE_CURRENT_BINARY_DIR}/.gazebo-venv")
set(venv_ready "${venv}/.requirements-installed")
add_custom_command(
  OUTPUT "${venv_ready}"
  COMMAND "${Python3_EXECUTABLE}" -m venv --system-site-packages "${venv}"
  COMMAND "${venv}/bin/python" -m pip install --disable-pip-version-check -r "${requirements}"
  COMMAND "${CMAKE_COMMAND}" -E touch "${venv_ready}"
  DEPENDS "${requirements}"
  VERBATIM
)
add_custom_target(b2w_policy_dependencies ALL DEPENDS "${venv_ready}")

set(workspace "share/${PROJECT_NAME}")
install(TARGETS b2w_gazebo LIBRARY DESTINATION "${workspace}/.gazebo-build")
install(FILES env.yaml policy.onnx DESTINATION "${workspace}")
install(DIRECTORY robot DESTINATION "${workspace}")
install(
  FILES gazebo/model.py gazebo/run_policy.py gazebo/requirements.txt
  DESTINATION "${workspace}/gazebo"
)
# Copy the prepared environment with its Python symlinks and executable permissions.
install(CODE "
  file(COPY \"${venv}\"
    DESTINATION \"\$ENV{DESTDIR}\${CMAKE_INSTALL_PREFIX}/${workspace}\"
    USE_SOURCE_PERMISSIONS)
")

ament_package()

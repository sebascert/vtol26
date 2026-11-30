cmake_minimum_required(VERSION 3.22)
project(vtol_dynamics LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
find_package(Python3 3.10 REQUIRED COMPONENTS Interpreter)

add_library(dynamics src/dynamics.cpp src/pso/pso_environment.cpp
            src/pso/vehicle_model.cpp)
target_include_directories(dynamics PUBLIC src src/pso)

set(config_dir "$ENV{HOME}/.local/share/vtol26/config")
set(vehicle "${config_dir}/vehicle.json")
set(validator "${config_dir}/validate_vehicle.py")
set(schema "${config_dir}/vehicle.schema.json")
set(config_python "${config_dir}/venv/bin/python3")
foreach(
  required
  IN
  ITEMS
  "${vehicle}"
  "${validator}"
  "${schema}"
  "${config_python}")
  if(NOT EXISTS "${required}")
    message(
      FATAL_ERROR
        "Missing ${required}. Run ./config/install.sh from the VTOL26 checkout.")
  endif()
endforeach()

set(profile ${CMAKE_CURRENT_BINARY_DIR}/model_profile.hpp)
add_custom_command(
  OUTPUT ${profile}
  COMMAND "${config_python}" -I "${validator}" "${vehicle}"
  COMMAND
    ${Python3_EXECUTABLE} -I ${CMAKE_CURRENT_SOURCE_DIR}/model_config.py
    "${vehicle}" ${CMAKE_CURRENT_SOURCE_DIR}/data/tuning.json ${profile}
  DEPENDS
    model_config.py "${vehicle}" "${validator}" "${schema}" data/tuning.json
  VERBATIM)
add_executable(vtol_dynamics src/main.cpp ${profile})
target_include_directories(vtol_dynamics PRIVATE ${CMAKE_CURRENT_BINARY_DIR})
target_link_libraries(vtol_dynamics PRIVATE dynamics)

include(CTest)
if(BUILD_TESTING)
  add_executable(dynamics_test tests/dynamics_test.cpp)
  target_link_libraries(dynamics_test PRIVATE dynamics)
  add_test(NAME rigid_body COMMAND dynamics_test)
  add_test(
    NAME compiled_profile
    COMMAND
      ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/profile_test.py
      $<TARGET_FILE:vtol_dynamics> "${vehicle}")
  add_test(
    NAME paths_and_comparison
    COMMAND
      ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/trace_test.py
      $<TARGET_FILE:vtol_dynamics>)
endif()

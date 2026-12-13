cmake_minimum_required(VERSION 3.8)
project(lf_core)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(Python3 COMPONENTS Interpreter Development REQUIRED)
find_package(pybind11 REQUIRED)

# 1. Pure C++ static library (reusable directly on STM32)
add_library(lf_core_lib STATIC
  src/lf_core/filter.cpp
  src/lf_core/pid.cpp
)
target_include_directories(lf_core_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
set_target_properties(lf_core_lib PROPERTIES POSITION_INDEPENDENT_CODE ON)

# 2. Python extension module (.so)
pybind11_add_module(lf_core_py src/bindings.cpp)
target_link_libraries(lf_core_py PRIVATE lf_core_lib)

# Install Python module into ROS 2 Python site-packages and register PYTHONPATH hook
ament_get_python_install_dir(PYTHON_INSTALL_DIR)
set(AMENT_CMAKE_ENVIRONMENT_HOOKS_DESC_pythonpath
  "prepend-non-duplicate;PYTHONPATH;${PYTHON_INSTALL_DIR}")
ament_environment_hooks(
  "${ament_cmake_package_templates_ENVIRONMENT_HOOK_PYTHONPATH}")
install(TARGETS lf_core_py DESTINATION "${PYTHON_INSTALL_DIR}")

ament_package()

cmake_minimum_required(VERSION 3.16.3)

find_package(pybind11 REQUIRED)
find_package(Threads REQUIRED)
find_package(Python3 COMPONENTS Interpreter Development)
find_package(Eigen3 REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(fmt REQUIRED)
find_package(spdlog REQUIRED)
find_package(Boost REQUIRED COMPONENTS container)

pybind11_add_module(arx5_interface
    arx5_pybind.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../src/app/joint_controller.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../src/app/cartesian_controller.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../src/app/controller_base.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../src/utils.cpp
)

include_directories(${CMAKE_CURRENT_SOURCE_DIR}/../include)
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/../include/libcan)
add_compile_options(-pthread)

if(CMAKE_SYSTEM_PROCESSOR MATCHES "arm.*|arm|aarch64")
    set(LIB_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../lib/aarch64)

elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "(x86_64)|(AMD64)|(^i686)")
    set(LIB_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../lib/x86_64)
endif()

# The wheel's runtime libraries do not depend on a separately installed
# libsoem. Override this cache path when rebuilding against an installed wheel
# on another host; the upstream source-tree libraries remain the default.
set(ARX5_RUNTIME_LIB_DIR "${LIB_DIR}" CACHE PATH
    "Directory containing the libhardware.so and libsolver.so used by the Python module")
foreach(ARX5_RUNTIME_LIB libhardware.so libsolver.so)
    if(NOT EXISTS "${ARX5_RUNTIME_LIB_DIR}/${ARX5_RUNTIME_LIB}")
        message(FATAL_ERROR "Missing ${ARX5_RUNTIME_LIB_DIR}/${ARX5_RUNTIME_LIB}")
    endif()
endforeach()

target_link_libraries(arx5_interface PRIVATE
    ${ARX5_RUNTIME_LIB_DIR}/libhardware.so
    ${ARX5_RUNTIME_LIB_DIR}/libsolver.so
    spdlog::spdlog
    Eigen3::Eigen
    Threads::Threads
    kdl_parser::kdl_parser
    orocos-kdl
    pthread
)
target_include_directories(arx5_interface PUBLIC ${EIGEN3_INCLUDE_DIRS})
set_target_properties(arx5_interface PROPERTIES
    # The module lives in arx5_interface/python both in the source layout and
    # in the installed package, so this relative path works in both places.
    # Link against ARX5_RUNTIME_LIB_DIR at build time without embedding that
    # host-specific absolute path in the deployed ELF.
    BUILD_WITH_INSTALL_RPATH TRUE
    INSTALL_RPATH "$ORIGIN/../lib/x86_64;/opt/ros/humble/lib"
)

# Hack for py310 (conda environment is slightly different from other python versions)
# Fallback to /opt/ros/humble/include when CONDA_PREFIX is not set
if(DEFINED ENV{CONDA_PREFIX})
    target_include_directories(arx5_interface PUBLIC $ENV{CONDA_PREFIX}/include/kdl_parser $ENV{CONDA_PREFIX}/include/urdfdom_headers)
else()
    target_include_directories(arx5_interface PUBLIC /opt/ros/humble/include/kdl_parser /opt/ros/humble/include /opt/ros/humble/include/urdfdom_headers)
endif()

# Keep the historical source-tree output by default, while allowing isolated
# reproducibility builds to protect an already deployed/source-tree artifact.
set(ARX5_PYTHON_OUTPUT_DIR "${CMAKE_CURRENT_SOURCE_DIR}" CACHE PATH
    "Output directory for the arx5_interface Python extension")
set_target_properties(arx5_interface PROPERTIES
    LIBRARY_OUTPUT_DIRECTORY "${ARX5_PYTHON_OUTPUT_DIR}")
set_target_properties(arx5_interface PROPERTIES PREFIX "")
set_target_properties(arx5_interface PROPERTIES OUTPUT_NAME "arx5_interface")

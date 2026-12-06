cmake_minimum_required(VERSION 3.16.3)

project(arx5-sdk)

set(CMAKE_BUILD_TYPE Debug)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_POSITION_INDEPENDENT_CODE ON) # global PIC

find_package(Threads REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(fmt REQUIRED)
find_package(spdlog REQUIRED)
find_package(Boost REQUIRED COMPONENTS container)

add_compile_definitions(SDK_ROOT="${CMAKE_BINARY_DIR}/..")
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(CMAKE_SYSTEM_PROCESSOR MATCHES "arm.*|arm|aarch64")
    set(LIB_DIR ${CMAKE_CURRENT_SOURCE_DIR}/lib/aarch64)

elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "(x86_64)|(AMD64)|(^i686)")
    set(LIB_DIR ${CMAKE_CURRENT_SOURCE_DIR}/lib/x86_64)
endif()

# The upstream source-tree runtime libraries remain the default.  Packaged
# arx5-interface installations may provide rebuilt libhardware/libsolver
# binaries (for example, a libhardware without the legacy libsoem runtime
# dependency), so allow one runtime directory to be selected consistently for
# every controller, example and Python target.
set(ARX5_RUNTIME_LIB_DIR "${LIB_DIR}" CACHE PATH
    "Directory containing the libhardware.so and libsolver.so used by all SDK targets")
foreach(ARX5_RUNTIME_LIB libhardware.so libsolver.so)
    if(NOT EXISTS "${ARX5_RUNTIME_LIB_DIR}/${ARX5_RUNTIME_LIB}")
        message(FATAL_ERROR "Missing ${ARX5_RUNTIME_LIB_DIR}/${ARX5_RUNTIME_LIB}")
    endif()
endforeach()

# auditwheel-style Python packages keep transitive shared-library dependencies
# beside the package in an <distribution>.libs directory.  GNU ld does not use
# a dependency's runtime RPATH while linking our executables, so give it the
# matching directory explicitly when that packaged layout is selected.
set(ARX5_RUNTIME_DEPENDENCY_DIR "" CACHE PATH
    "Directory containing transitive dependencies of the selected runtime libraries")
if(NOT ARX5_RUNTIME_DEPENDENCY_DIR)
    set(ARX5_PACKAGED_DEPENDENCY_DIR
        "${ARX5_RUNTIME_LIB_DIR}/../../../arx5_interface.libs")
    if(IS_DIRECTORY "${ARX5_PACKAGED_DEPENDENCY_DIR}")
        get_filename_component(ARX5_RUNTIME_DEPENDENCY_DIR
            "${ARX5_PACKAGED_DEPENDENCY_DIR}" REALPATH)
    endif()
endif()
if(ARX5_RUNTIME_DEPENDENCY_DIR)
    if(NOT IS_DIRECTORY "${ARX5_RUNTIME_DEPENDENCY_DIR}")
        message(FATAL_ERROR
            "ARX5_RUNTIME_DEPENDENCY_DIR is not a directory: ${ARX5_RUNTIME_DEPENDENCY_DIR}")
    endif()
    message(STATUS
        "Using ARX5 runtime dependency directory: ${ARX5_RUNTIME_DEPENDENCY_DIR}")
    add_link_options("-Wl,-rpath-link,${ARX5_RUNTIME_DEPENDENCY_DIR}")
endif()

include_directories(${CMAKE_SOURCE_DIR}/include)
include_directories(${EIGEN3_INCLUDE_DIRS})
include_directories(
    $ENV{CONDA_PREFIX}/include/
    $ENV{CONDA_PREFIX}/include/urdfdom_headers
    /opt/ros/humble/include/kdl_parser
    /opt/ros/humble/include
    /opt/ros/humble/include/urdfdom_headers
)

add_library(ArxJointController SHARED
    src/app/joint_controller.cpp
    src/app/controller_base.cpp
    src/utils.cpp
)
target_link_libraries(ArxJointController
    ${ARX5_RUNTIME_LIB_DIR}/libhardware.so
    ${ARX5_RUNTIME_LIB_DIR}/libsolver.so
    Eigen3::Eigen
    Threads::Threads
    spdlog::spdlog
    kdl_parser::kdl_parser
    orocos-kdl
)
add_library(ArxCartesianController SHARED
    src/app/cartesian_controller.cpp
    src/app/controller_base.cpp
    src/utils.cpp
)
target_link_libraries(ArxCartesianController
    ${ARX5_RUNTIME_LIB_DIR}/libhardware.so
    ${ARX5_RUNTIME_LIB_DIR}/libsolver.so
    Eigen3::Eigen
    Threads::Threads
    spdlog::spdlog
    kdl_parser::kdl_parser
    orocos-kdl
)

# Hack for py310 (conda environment is slightly different from other python versions)
# Fallback to /opt/ros/humble/include when CONDA_PREFIX is not set
if(DEFINED ENV{CONDA_PREFIX})
    target_include_directories(ArxJointController PUBLIC $ENV{CONDA_PREFIX}/include/kdl_parser $ENV{CONDA_PREFIX}/include/urdfdom_headers)
    target_include_directories(ArxCartesianController PUBLIC $ENV{CONDA_PREFIX}/include/kdl_parser $ENV{CONDA_PREFIX}/include/urdfdom_headers)
else()
    target_include_directories(ArxJointController PUBLIC /opt/ros/humble/include)
    target_include_directories(ArxCartesianController PUBLIC /opt/ros/humble/include)
endif()


add_executable(test_joint_controller examples/test_joint_controller.cpp)
target_link_libraries(test_joint_controller
    ${ARX5_RUNTIME_LIB_DIR}/libhardware.so
    ${ARX5_RUNTIME_LIB_DIR}/libsolver.so
    ArxJointController
    Eigen3::Eigen
    Threads::Threads
    spdlog::spdlog
    kdl_parser::kdl_parser
    orocos-kdl
)

add_executable(test_cartesian_controller examples/test_cartesian_controller.cpp)
target_link_libraries(test_cartesian_controller
    ${ARX5_RUNTIME_LIB_DIR}/libhardware.so
    ${ARX5_RUNTIME_LIB_DIR}/libsolver.so
    ArxCartesianController
    spdlog::spdlog
    Eigen3::Eigen
    Threads::Threads
    kdl_parser::kdl_parser
    orocos-kdl
)

enable_testing()
add_executable(test_joint_state_interpolator
    test/test_joint_state_interpolator.cpp
    src/utils.cpp
)
target_link_libraries(test_joint_state_interpolator
    Eigen3::Eigen
    Threads::Threads
    ${CMAKE_DL_LIBS}
)
add_test(NAME joint_state_interpolator COMMAND test_joint_state_interpolator)

add_executable(test_gripper_position_compensation
    test/test_gripper_position_compensation.cpp
)
add_test(NAME gripper_position_compensation COMMAND test_gripper_position_compensation)

add_subdirectory(python)

install(DIRECTORY ${CMAKE_SOURCE_DIR}/include/
    DESTINATION ${CMAKE_INSTALL_PREFIX}/include/${PROJECT_NAME}
)

install(FILES ${ARX5_RUNTIME_LIB_DIR}/libhardware.so ${ARX5_RUNTIME_LIB_DIR}/libsolver.so
    DESTINATION ${CMAKE_INSTALL_PREFIX}/lib/${PROJECT_NAME}
)

install(TARGETS ArxJointController ArxCartesianController
    LIBRARY DESTINATION ${CMAKE_INSTALL_PREFIX}/lib/${PROJECT_NAME}
)

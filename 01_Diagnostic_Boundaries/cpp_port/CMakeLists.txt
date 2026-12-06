cmake_minimum_required(VERSION 3.25)
project(4DoF_Arm_RTC LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

include(FetchContent)
FetchContent_Declare(
    eigen
    GIT_REPOSITORY https://gitlab.com/libeigen/eigen.git
    GIT_TAG 3.4.0
)
set(EIGEN_BUILD_DOC OFF CACHE BOOL "" FORCE)
set(EIGEN_BUILD_PKGCONFIG OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(eigen)

# --- OSQP (v1.0.0) ---
set(OSQP_BUILD_UNITTESTS OFF CACHE BOOL "" FORCE)
set(OSQP_BUILD_DEMO_EXE OFF CACHE BOOL "" FORCE)
set(OSQP_BUILD_SHARED_LIB OFF CACHE BOOL "" FORCE)
set(OSQP_BUILD_STATIC_LIB ON CACHE BOOL "" FORCE)

FetchContent_Declare(
    osqp
    GIT_REPOSITORY https://github.com/osqp/osqp.git
    GIT_TAG        v1.0.0
    GIT_SHALLOW    TRUE
)
FetchContent_MakeAvailable(osqp)

add_executable(test_kinematics
    src/kinematics.cpp
    src/test_kinematics.cpp
    src/nmpc_controller.cpp
)
target_link_libraries(test_kinematics PRIVATE Eigen3::Eigen osqpstatic)

# --- MuJoCo C SDK ---
set(MUJOCO_DIR "D:/MuJoCo" CACHE PATH "Path to MuJoCo C SDK root (containing include/, lib/, bin/)")
find_path(MUJOCO_INCLUDE_DIR
    NAMES mujoco/mujoco.h
    HINTS "${MUJOCO_DIR}/include" "$ENV{MUJOCO_DIR}/include"
)
find_library(MUJOCO_LIBRARY
    NAMES mujoco
    HINTS "${MUJOCO_DIR}/lib" "$ENV{MUJOCO_DIR}/lib"
)

if(MUJOCO_INCLUDE_DIR AND MUJOCO_LIBRARY)
    add_executable(arm_rt_sim
        src/main.cpp
        src/kinematics.cpp
        src/filter.cpp
        src/nmpc_controller.cpp
    )
    target_include_directories(arm_rt_sim PRIVATE "${MUJOCO_INCLUDE_DIR}")
    target_link_libraries(arm_rt_sim PRIVATE Eigen3::Eigen osqpstatic "${MUJOCO_LIBRARY}")

    if(WIN32 AND EXISTS "${MUJOCO_DIR}/bin/mujoco.dll")
        add_custom_command(TARGET arm_rt_sim POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                "${MUJOCO_DIR}/bin/mujoco.dll"
                "$<TARGET_FILE_DIR:arm_rt_sim>/mujoco.dll"
        )
    endif()
else()
    message(WARNING "MuJoCo SDK not found (set -DMUJOCO_DIR=...). Skipping arm_rt_sim target.")
endif()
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

# --- Threading (pthreads on Linux, Win32 threads on Windows) ---
find_package(Threads REQUIRED)

# --- MuJoCo C SDK ---
if(WIN32)
    set(MUJOCO_DIR "D:/MuJoCo" CACHE PATH "Path to MuJoCo C SDK root (containing include/, lib/, bin/)")
else()
    set(MUJOCO_DIR "$ENV{HOME}/mujoco" CACHE PATH "Path to MuJoCo C SDK root (containing include/, lib/)")
endif()
find_path(MUJOCO_INCLUDE_DIR
    NAMES mujoco/mujoco.h
    HINTS "${MUJOCO_DIR}/include" "$ENV{MUJOCO_DIR}/include" "/usr/local/include"
)
find_library(MUJOCO_LIBRARY
    NAMES mujoco
    HINTS "${MUJOCO_DIR}/lib" "$ENV{MUJOCO_DIR}/lib" "/usr/local/lib"
)

if(MUJOCO_INCLUDE_DIR AND MUJOCO_LIBRARY)
    add_executable(arm_rt_sim
        src/main.cpp
        src/kinematics.cpp
        src/filter.cpp
        src/nmpc_controller.cpp
        src/diagnostics.cpp
    )
    target_include_directories(arm_rt_sim PRIVATE "${MUJOCO_INCLUDE_DIR}")
    target_link_libraries(arm_rt_sim PRIVATE Eigen3::Eigen osqpstatic "${MUJOCO_LIBRARY}")

    add_executable(arm_rt_sched
        src/rt_scheduler_main.cpp
        src/kinematics.cpp
        src/filter.cpp
        src/nmpc_controller.cpp
        src/diagnostics.cpp
    )
    target_include_directories(arm_rt_sched PRIVATE "${MUJOCO_INCLUDE_DIR}")
    target_link_libraries(arm_rt_sched PRIVATE Eigen3::Eigen osqpstatic "${MUJOCO_LIBRARY}" Threads::Threads)
    if(WIN32)
        target_link_libraries(arm_rt_sched PRIVATE winmm)
    elseif(UNIX)
        # Embed MuJoCo's lib directory in RPATH so `sudo ./build/arm_rt_sched`
        # resolves libmujoco.so even when sudo strips LD_LIBRARY_PATH.
        get_filename_component(MUJOCO_LIB_DIR "${MUJOCO_LIBRARY}" DIRECTORY)
        set_target_properties(arm_rt_sim arm_rt_sched PROPERTIES
            BUILD_RPATH "${MUJOCO_LIB_DIR}"
            INSTALL_RPATH "${MUJOCO_LIB_DIR}"
        )
    endif()

    if(WIN32 AND EXISTS "${MUJOCO_DIR}/bin/mujoco.dll")
        foreach(tgt arm_rt_sim arm_rt_sched)
            add_custom_command(TARGET ${tgt} POST_BUILD
                COMMAND ${CMAKE_COMMAND} -E copy_if_different
                    "${MUJOCO_DIR}/bin/mujoco.dll"
                    "$<TARGET_FILE_DIR:${tgt}>/mujoco.dll"
            )
        endforeach()
    endif()
else()
    message(WARNING "MuJoCo SDK not found (set -DMUJOCO_DIR=...). Skipping arm_rt_sim and arm_rt_sched targets.")
endif()
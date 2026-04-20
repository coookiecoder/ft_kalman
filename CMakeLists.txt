cmake_minimum_required(VERSION 3.14)

project(ft_kalman VERSION 0.0.1 LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POLICY_VERSION_MINIMUM 3.5)

include(FetchContent)

message(STATUS "Fetching Dependencies...")

# --- cookie library ---
FetchContent_Declare(cookie GIT_REPOSITORY https://gitlab.cookie-coder.com/cookiecoder/cookie.git)
FetchContent_MakeAvailable(cookie)

# --- eigen library ---
FetchContent_Declare(eigen GIT_REPOSITORY https://gitlab.com/libeigen/eigen.git GIT_TAG 5.0.0)
FetchContent_MakeAvailable(eigen)

FetchContent_Declare(raylib GIT_REPOSITORY https://github.com/raysan5/raylib.git GIT_TAG 5.0)
set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(raylib)

set(SOURCES_CLIENT src/main.cpp)
set(HEADERS_CLIENT src/KalmanFilter3D.hpp)

add_executable(ft_kalman ${SOURCES_CLIENT} ${HEADERS_CLIENT})

target_link_libraries(ft_kalman PRIVATE cookie Eigen3::Eigen raylib)

cmake_minimum_required(VERSION 3.16)

project(RACG-Ground LANGUAGES CXX)

# Use C++17 for filesystem and other standard library features.
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# External dependencies.
find_package(PCL REQUIRED COMPONENTS common)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(OpenMP REQUIRED COMPONENTS CXX)

# Build the standalone implementation.
add_executable(RACG-Ground
    src/RACG-Ground.cpp
)

# PCL headers and compile definitions.
target_include_directories(RACG-Ground SYSTEM PRIVATE
    ${PCL_INCLUDE_DIRS}
)

target_link_directories(RACG-Ground PRIVATE
    ${PCL_LIBRARY_DIRS}
)

target_compile_options(RACG-Ground PRIVATE
    ${PCL_DEFINITIONS}
)

# Link PCL, Eigen3 and OpenMP.
target_link_libraries(RACG-Ground PRIVATE
    ${PCL_LIBRARIES}
    Eigen3::Eigen
    OpenMP::OpenMP_CXX
)

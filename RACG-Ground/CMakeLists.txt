cmake_minimum_required(VERSION 3.16)
project(RACGGround VERSION 0.1.0 LANGUAGES C CXX)

if(NOT CMAKE_CONFIGURATION_TYPES AND NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
option(RACG_NATIVE_ARCH "Compile for this CPU (-march=native); disable for redistribution of binaries" OFF)
option(RACG_BUILD_TOOLS "Build single-frame example and dataset evaluator" ON)
option(RACG_BUILD_TESTS "Build data-independent API/state checks" ON)

find_package(PCL 1.10 REQUIRED COMPONENTS common)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(OpenMP REQUIRED COMPONENTS CXX)
find_package(Threads REQUIRED)

add_library(racg_ground src/racg_ground.cpp)
add_library(racg_ground::racg_ground ALIAS racg_ground)
set_target_properties(racg_ground PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(racg_ground PUBLIC cxx_std_17)
target_include_directories(racg_ground PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_include_directories(racg_ground SYSTEM PUBLIC ${PCL_INCLUDE_DIRS})
target_link_libraries(racg_ground PUBLIC ${PCL_LIBRARIES} Eigen3::Eigen OpenMP::OpenMP_CXX)
target_link_libraries(racg_ground PRIVATE Threads::Threads)
target_compile_options(racg_ground PRIVATE ${PCL_DEFINITIONS})
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  # 不允许fast-math改变数值判定；本机优化与公开源码均使用相同乘加约束。
  target_compile_options(racg_ground PRIVATE -ffp-contract=off)
  if(RACG_NATIVE_ARCH)
    # PCL/Eigen的对齐分配器出现在公开类型中；库与使用方必须使用同一ISA设置。
    target_compile_options(racg_ground PUBLIC -march=native)
  endif()
endif()

if(RACG_BUILD_TOOLS)
  add_executable(racg_run_bin examples/run_bin.cpp)
  target_link_libraries(racg_run_bin PRIVATE racg_ground)
  add_executable(racg_evaluate tools/evaluate.cpp)
  target_link_libraries(racg_evaluate PRIVATE racg_ground)
endif()

if(RACG_BUILD_TESTS)
  enable_testing()
  add_executable(racg_api_test tests/api_test.cpp)
  target_link_libraries(racg_api_test PRIVATE racg_ground Threads::Threads)
  add_test(NAME racg_api_state COMMAND racg_api_test)
endif()

include(GNUInstallDirs)
install(TARGETS racg_ground EXPORT RACGGroundTargets
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(EXPORT RACGGroundTargets NAMESPACE racg_ground:: DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/RACGGround)
include(CMakePackageConfigHelpers)
configure_package_config_file(cmake/RACGGroundConfig.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/RACGGroundConfig.cmake
  INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/RACGGround)
write_basic_package_version_file(${CMAKE_CURRENT_BINARY_DIR}/RACGGroundConfigVersion.cmake
  VERSION ${PROJECT_VERSION} COMPATIBILITY SameMajorVersion)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/RACGGroundConfig.cmake
  ${CMAKE_CURRENT_BINARY_DIR}/RACGGroundConfigVersion.cmake
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/RACGGround)

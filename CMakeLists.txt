cmake_minimum_required(VERSION 3.16)
project(lume3dof VERSION 0.8.0 LANGUAGES C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

option(LUME3DOF_BUILD_SHARED "Build shared library" ON)
option(LUME3DOF_BUILD_EXAMPLES "Build C99 examples" ON)

if(LUME3DOF_BUILD_SHARED)
  add_library(lume3dof SHARED src/lume3dof.c src/lume3dof_hid.c src/lume3dof_wear.c src/lume3dof_tracker.c)
else()
  add_library(lume3dof STATIC src/lume3dof.c src/lume3dof_hid.c src/lume3dof_wear.c src/lume3dof_tracker.c)
  target_compile_definitions(lume3dof PUBLIC LUME3DOF_STATIC)
endif()

target_include_directories(lume3dof PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
set_target_properties(lume3dof PROPERTIES C_VISIBILITY_PRESET hidden)

if(NOT MSVC)
  target_compile_options(lume3dof PRIVATE -Wall -Wextra -Wpedantic -Werror)
  target_link_libraries(lume3dof PRIVATE m)
endif()

# Optional screen-space policies stay separate from the raw tracker ABI.
add_library(lume3dof_view STATIC extras/viewport/lumi_view.c extras/viewport/lumi_pose_view.c
    extras/viewport/lumi_center.c extras/viewport/lumi_horizon.c)
target_include_directories(lume3dof_view PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/extras/viewport>
  $<INSTALL_INTERFACE:include>)
if(NOT MSVC)
  target_compile_options(lume3dof_view PRIVATE -Wall -Wextra -Wpedantic -Werror)
  target_link_libraries(lume3dof_view PUBLIC m)
endif()

include(CTest)
if(BUILD_TESTING)
  add_executable(lume3dof_selftest tests/main.c tests/selftest.c)
  target_link_libraries(lume3dof_selftest PRIVATE lume3dof)
  if(NOT MSVC)
    target_compile_options(lume3dof_selftest PRIVATE -Wall -Wextra -Wpedantic -Werror)
    target_link_libraries(lume3dof_selftest PRIVATE m)
  endif()
  add_test(NAME lume3dof.selftest COMMAND lume3dof_selftest)

  add_executable(lume3dof_contract tests/stream_contract.c)
  target_link_libraries(lume3dof_contract PRIVATE lume3dof)
  if(NOT MSVC)
    target_compile_options(lume3dof_contract PRIVATE -Wall -Wextra -Wpedantic -Werror)
    target_link_libraries(lume3dof_contract PRIVATE m)
  endif()
  add_test(NAME lume3dof.contract COMMAND lume3dof_contract)

  add_executable(lume3dof_startup_test tests/startup_contract.c)
  target_link_libraries(lume3dof_startup_test PRIVATE lume3dof)
  if(NOT MSVC)
    target_compile_options(lume3dof_startup_test PRIVATE -Wall -Wextra -Wpedantic -Werror)
  endif()
  add_test(NAME lume3dof.startup COMMAND lume3dof_startup_test)

  # Optional screen-space example. Keep it independent of the IMU library ABI.
  add_executable(lume3dof_view_test tests/viewport_contract.c)
  target_link_libraries(lume3dof_view_test PRIVATE lume3dof_view)
  add_executable(lume3dof_pose_test tests/pose_view_contract.c)
  target_link_libraries(lume3dof_pose_test PRIVATE lume3dof_view lume3dof)
  add_test(NAME lume3dof.pose_view COMMAND lume3dof_pose_test)
  if(NOT MSVC)
    target_compile_options(lume3dof_view_test PRIVATE -Wall -Wextra -Wpedantic -Werror)
    target_compile_options(lume3dof_pose_test PRIVATE -Wall -Wextra -Wpedantic -Werror)
  endif()
  add_test(NAME lume3dof.viewport COMMAND lume3dof_view_test)
  add_executable(lume3dof_center_test tests/center_contract.c)
  target_link_libraries(lume3dof_center_test PRIVATE lume3dof_view)
  if(NOT MSVC)
    target_compile_options(lume3dof_center_test PRIVATE -Wall -Wextra -Wpedantic -Werror)
  endif()
  add_test(NAME lume3dof.center COMMAND lume3dof_center_test)
  add_executable(lume3dof_horizon_test tests/horizon_contract.c)
  target_link_libraries(lume3dof_horizon_test PRIVATE lume3dof_view)
  if(NOT MSVC)
    target_compile_options(lume3dof_horizon_test PRIVATE -Wall -Wextra -Wpedantic -Werror)
  endif()
  add_test(NAME lume3dof.horizon COMMAND lume3dof_horizon_test)
  add_executable(lume3dof_steady_test tests/steady_contract.c)
  target_link_libraries(lume3dof_steady_test PRIVATE lume3dof_view)
  if(NOT MSVC)
    target_compile_options(lume3dof_steady_test PRIVATE -Wall -Wextra -Wpedantic -Werror)
  endif()
  add_test(NAME lume3dof.steady COMMAND lume3dof_steady_test)

  find_package(Python3 COMPONENTS Interpreter QUIET)
  if(Python3_Interpreter_FOUND)
    add_test(NAME lume3dof.offline_helper COMMAND "${Python3_EXECUTABLE}" -B "${CMAKE_CURRENT_SOURCE_DIR}/tests/helper_test.py")
  endif()
  if(LUME3DOF_BUILD_EXAMPLES)
    foreach(duration IN ITEMS 5 60)
      add_test(NAME lume3dof.replay_${duration}s COMMAND lume3dof_replay_agm_uncal
        "${CMAKE_CURRENT_SOURCE_DIR}/firmware/evidence/agm-uncal-report7-${duration}s.log")
    endforeach()
  endif()
  if(UNIX)
    add_executable(lume3dof_replay tests/replay_binary.c)
    target_compile_options(lume3dof_replay PRIVATE -Wall -Wextra -Wpedantic -Werror)
    target_link_libraries(lume3dof_replay PRIVATE lume3dof m)
  endif()
endif()

if(LUME3DOF_BUILD_EXAMPLES)
  add_executable(lume3dof_5251_example examples/5251_fixed_view/example.c)
  target_link_libraries(lume3dof_5251_example PRIVATE lume3dof)
  if(NOT MSVC)
    target_compile_options(lume3dof_5251_example PRIVATE -Wall -Wextra -Wpedantic -Werror)
    target_link_libraries(lume3dof_5251_example PRIVATE m)
  endif()
  if(BUILD_TESTING)
    add_test(NAME lume3dof.report7_formats COMMAND lume3dof_5251_example)
  endif()

  add_executable(lume3dof_basic_example examples/basic_c.c)
  target_link_libraries(lume3dof_basic_example PRIVATE lume3dof)
  if(NOT MSVC)
    target_compile_options(lume3dof_basic_example PRIVATE -Wall -Wextra -Wpedantic -Werror)
    target_link_libraries(lume3dof_basic_example PRIVATE m)
  endif()

  # Replay a timestamped Report-7 hex capture exported by firmware/aoc_aca5251_hid.py.
  add_executable(lume3dof_replay_agm_uncal examples/replay_agm_uncal.c)
  target_link_libraries(lume3dof_replay_agm_uncal PRIVATE lume3dof)
  if(NOT MSVC)
    target_compile_options(lume3dof_replay_agm_uncal PRIVATE -Wall -Wextra -Wpedantic -Werror)
    target_link_libraries(lume3dof_replay_agm_uncal PRIVATE m)
  endif()
endif()

install(FILES LICENSE README.md DESTINATION share/lume3dof)
install(FILES examples/5251_fixed_view/example.c examples/5251_fixed_view/README.md examples/5251_fixed_view/format.md
        DESTINATION share/lume3dof/examples/5251_fixed_view)
install(TARGETS lume3dof_view ARCHIVE DESTINATION lib)
install(FILES extras/viewport/lumi_view.h extras/viewport/lumi_pose_view.h extras/viewport/lumi_center.h extras/viewport/lumi_horizon.h DESTINATION include)
install(FILES extras/viewport/lumi_view.h extras/viewport/lumi_view.c
        extras/viewport/lumi_pose_view.h extras/viewport/lumi_pose_view.c extras/viewport/pose.md extras/viewport/README.md extras/viewport/integration.md
        extras/viewport/lumi_center.h extras/viewport/lumi_center.c extras/viewport/center.md
        extras/viewport/lumi_horizon.h extras/viewport/lumi_horizon.c extras/viewport/horizon.md
        DESTINATION share/lume3dof/extras/viewport)
install(TARGETS lume3dof LIBRARY DESTINATION lib RUNTIME DESTINATION bin ARCHIVE DESTINATION lib)
install(FILES include/lume3dof.h include/lume3dof_hid.h include/lume3dof_wear.h include/lume3dof_tracker.h DESTINATION include)

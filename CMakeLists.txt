cmake_minimum_required(VERSION 3.16)
project(lume3dof VERSION 0.2.0 LANGUAGES C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

option(LUME3DOF_BUILD_SHARED "Build shared library" ON)
option(LUME3DOF_BUILD_EXAMPLES "Build C99 examples" ON)

if(LUME3DOF_BUILD_SHARED)
  add_library(lume3dof SHARED src/lume3dof.c src/lume3dof_hid.c src/lume3dof_wear.c)
else()
  add_library(lume3dof STATIC src/lume3dof.c src/lume3dof_hid.c src/lume3dof_wear.c)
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

include(CTest)
if(BUILD_TESTING)
  add_executable(lume3dof_selftest tests/main.c tests/selftest.c)
  target_link_libraries(lume3dof_selftest PRIVATE lume3dof)
  if(NOT MSVC)
    target_compile_options(lume3dof_selftest PRIVATE -Wall -Wextra -Wpedantic -Werror)
    target_link_libraries(lume3dof_selftest PRIVATE m)
  endif()
  add_test(NAME lume3dof.selftest COMMAND lume3dof_selftest)

  if(UNIX)
    add_executable(lume3dof_replay tests/replay_binary.c)
    target_compile_options(lume3dof_replay PRIVATE -Wall -Wextra -Wpedantic -Werror)
    target_link_libraries(lume3dof_replay PRIVATE lume3dof m)
  endif()
endif()

if(LUME3DOF_BUILD_EXAMPLES)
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

install(TARGETS lume3dof LIBRARY DESTINATION lib RUNTIME DESTINATION bin ARCHIVE DESTINATION lib)
install(FILES include/lume3dof.h include/lume3dof_hid.h include/lume3dof_wear.h DESTINATION include)

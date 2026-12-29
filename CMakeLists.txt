cmake_minimum_required(VERSION 3.16)
project(pid_control_embedded C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)

add_library(pid STATIC src/pid.c)
target_include_directories(pid PUBLIC include)
if(NOT MSVC)
  target_compile_options(pid PRIVATE -Wall -Wextra -Werror)
  target_link_libraries(pid PUBLIC m)
endif()

enable_testing()
add_executable(test_pid tests/test_pid.c)
target_link_libraries(test_pid PRIVATE pid)
add_test(NAME test_pid COMMAND test_pid)

add_executable(thermal_loop examples/thermal_loop.c)
target_link_libraries(thermal_loop PRIVATE pid)

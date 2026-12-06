cmake_minimum_required(VERSION 3.16)
project(diy_fpv_fc LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(flight_core STATIC
  lib/flight_core/filters.cpp
  lib/flight_core/dynamic_notch.cpp
  lib/flight_core/fault_tolerant.cpp
  lib/flight_core/blackbox.cpp
  lib/flight_core/trajectory.cpp
  lib/flight_core/autotune.cpp
  lib/flight_core/pid.cpp
  lib/flight_core/mixer.cpp
  lib/flight_core/crsf.cpp
  lib/flight_core/safety.cpp
)

target_include_directories(flight_core PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/lib/flight_core
)

if(MSVC)
  target_compile_options(flight_core PRIVATE /W4 /WX)
else()
  target_compile_options(flight_core PRIVATE -Wall -Wextra -Werror)
endif()

enable_testing()
add_executable(test_flight_core test/test_flight_core.cpp)
target_link_libraries(test_flight_core PRIVATE flight_core)
if(MSVC)
  target_compile_options(test_flight_core PRIVATE /W4 /WX)
else()
  target_compile_options(test_flight_core PRIVATE -Wall -Wextra -Werror)
endif()

add_test(NAME flight_core_tests COMMAND test_flight_core)

add_executable(quad_sim sim/quad_sim.cpp)
target_link_libraries(quad_sim PRIVATE flight_core)
if(MSVC)
  target_compile_options(quad_sim PRIVATE /W4 /WX)
else()
  target_compile_options(quad_sim PRIVATE -Wall -Wextra -Werror)
endif()

add_library(flight_core_sim SHARED sim/flight_sim_capi.cpp)
target_link_libraries(flight_core_sim PRIVATE flight_core)
if(MSVC)
  target_compile_options(flight_core_sim PRIVATE /W4 /WX)
else()
  target_compile_options(flight_core_sim PRIVATE -Wall -Wextra -Werror)
endif()

add_executable(sim_stress_test sim/sim_stress_test.cpp)
target_link_libraries(sim_stress_test PRIVATE flight_core)
if(MSVC)
  target_compile_options(sim_stress_test PRIVATE /W4 /WX)
else()
  target_compile_options(sim_stress_test PRIVATE -Wall -Wextra -Werror)
endif()
add_test(NAME sim_gauntlet_tests COMMAND sim_stress_test)

add_executable(sim_scenarios sim/sim_scenarios.cpp)
target_link_libraries(sim_scenarios PRIVATE flight_core)
if(MSVC)
  target_compile_options(sim_scenarios PRIVATE /W4 /WX)
else()
  target_compile_options(sim_scenarios PRIVATE -Wall -Wextra -Werror)
endif()

add_executable(sim_advanced_scenarios sim/sim_advanced_scenarios.cpp)
target_link_libraries(sim_advanced_scenarios PRIVATE flight_core)
if(MSVC)
  target_compile_options(sim_advanced_scenarios PRIVATE /W4 /WX)
else()
  target_compile_options(sim_advanced_scenarios PRIVATE -Wall -Wextra -Werror)
endif()


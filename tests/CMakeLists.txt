cmake_minimum_required(VERSION 3.16)
project(flydragon_host_tests C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

enable_testing()

add_library(flydragon_app
    ../Algo/gyro_cal.c
    ../Algo/mixer.c
    ../Algo/pid.c
    ../App/fc_ctrl.c
    ../App/fc_state.c
    ../App/fc_telemetry.c
    ../App/rc_map.c
    ../App/rc_parser.c
    ../App/scheduler.c
)
target_include_directories(flydragon_app PUBLIC ../Algo ../App)

if(MSVC)
    target_compile_options(flydragon_app PRIVATE /W4 /WX)
else()
    target_compile_options(flydragon_app PRIVATE -Wall -Wextra -Werror)
endif()

add_executable(test_app test_app.c)
target_link_libraries(test_app PRIVATE flydragon_app)
if(NOT MSVC)
    target_link_libraries(test_app PRIVATE m)
endif()

add_executable(replay_baseline replay_baseline.c)
target_link_libraries(replay_baseline PRIVATE flydragon_app)
if(NOT MSVC)
    target_link_libraries(replay_baseline PRIVATE m)
endif()

add_test(NAME app_unit COMMAND test_app)
add_test(
    NAME baseline_replay
    COMMAND replay_baseline
            ${CMAKE_CURRENT_SOURCE_DIR}/fixtures/baseline_replay.csv
)

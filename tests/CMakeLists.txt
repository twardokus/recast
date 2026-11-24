# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

include(Catch)

function(add_custom_test target)
    add_executable(${target} ${ARGN})

    target_link_libraries(${target} PRIVATE
            Catch2::Catch2WithMain
    )

    catch_discover_tests(${target}
            TEST_PREFIX "${target}:"
    )
endfunction()

# Config

add_custom_test(config_tests
        config/config_tests.cpp)

target_link_libraries(config_tests PRIVATE config)
target_compile_definitions(config_tests PRIVATE
        CONFIG_FIXTURE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/fixtures/config"
)

# V2V

add_custom_test(v2v_tests
    v2v/basic_tests.cpp
    v2v/timeline_tests.cpp
    v2v/alert_tests.cpp)

target_link_libraries(v2v_tests PRIVATE v2v)
target_compile_definitions(v2v_tests PRIVATE
    V2V_FIXTURE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/fixtures/v2v"
    SUMO_FIXTURE_SCENARIO="${CMAKE_CURRENT_SOURCE_DIR}/fixtures/config/sumo_test_scenario/osm.sumocfg"
)


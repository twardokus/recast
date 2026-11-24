# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari

set(SOURCE_FILES
        src/Log.cpp
)

set(LIB_NAME logger)

add_library(${LIB_NAME} ${SOURCE_FILES})

target_include_directories(logger PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
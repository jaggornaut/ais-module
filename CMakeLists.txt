cmake_minimum_required(VERSION 3.10)
project(ais-module CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_subdirectory(libs/ais-cpp-lib)

add_executable(ais-module
        src/main.cpp
        src/RTLSDRDevice.cpp
        src/AISProcessor.cpp
        src/MQTTPublisher.cpp
        include/DataQueue.hpp
)

target_include_directories(ais-module PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

find_library(PAHO_MQTT_CPP_LIBRARY
        NAMES paho-mqttpp3
        HINTS /usr/lib
        REQUIRED
)

find_library(PAHO_MQTT_C_LIBRARY
        NAMES paho-mqtt3a
        HINTS /usr/lib
        REQUIRED
)

target_link_libraries(ais-module PRIVATE
        yaml-cpp
        ais-lib
        rtlsdr
        pthread
        m
        ssl
        crypto
        ${PAHO_MQTT_CPP_LIBRARY}
        ${PAHO_MQTT_C_LIBRARY}
)

add_executable(ais-replay
        tools/replay.cpp
        tools/ReplayPublisher.cpp
        src/AISProcessor.cpp
)

target_include_directories(ais-replay PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
        ${CMAKE_CURRENT_SOURCE_DIR}/tools
)

target_link_libraries(ais-replay PRIVATE
        ais-lib
        pthread
        m
        ${PAHO_MQTT_CPP_LIBRARY}
        ${PAHO_MQTT_C_LIBRARY}
)

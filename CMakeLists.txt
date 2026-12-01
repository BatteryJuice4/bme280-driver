# bme280-driver — a small, MCU-independent C driver for the Bosch BME280 sensor.
cmake_minimum_required(VERSION 3.13)
project(bme280_driver C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

# The library: pure C, no platform dependencies. Implement the bme280_bus_t I2C callback
# for your MCU; see README.md.
add_library(bme280 STATIC src/bme280.c)
target_include_directories(bme280 PUBLIC include)

# Host unit test against a fake chip. Opt out with -DBME280_BUILD_TESTS=OFF.
option(BME280_BUILD_TESTS "Build the host unit test" ON)
if(BME280_BUILD_TESTS)
    enable_testing()
    add_executable(test_bme280 test/test_bme280.c)
    target_link_libraries(test_bme280 PRIVATE bme280)
    target_include_directories(test_bme280 PRIVATE test)
    if(NOT MSVC)
        target_compile_options(test_bme280 PRIVATE -Wall -Wextra -Wpedantic)
    endif()
    add_test(NAME test_bme280 COMMAND test_bme280)
endif()

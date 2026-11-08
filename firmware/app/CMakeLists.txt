# Zephyr wrapper for the orchard rover MCU safety core.
# west build -b nucleo_g474re firmware/app
cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(orchard_mcu C)

set(CORE ${CMAKE_CURRENT_SOURCE_DIR}/../core)
target_include_directories(app PRIVATE ${CORE}/include)
target_sources(app PRIVATE
  src/main.c
  ${CORE}/src/orc_safety.c
  ${CORE}/src/orc_log.c
  ${CORE}/src/orc_codec.c
  ${CORE}/src/orc_gateway.c
)

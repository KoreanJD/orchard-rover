# Zephyr wrapper for the orchard rover MCU safety core.
#   1st stage bench:  west build -b nucleo_g474re firmware/app   (boards/nucleo_g474re.overlay)
#   real MCB:         west build -b orchard_mcb firmware/app     (firmware/boards/orchard/orchard_mcb,
#                                                                  boards/orchard_mcb.overlay + .conf)
cmake_minimum_required(VERSION 3.20.0)
# out-of-tree board definitions (firmware/boards/<vendor>/<board>)
list(APPEND BOARD_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/..)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(orchard_mcu C)

set(CORE ${CMAKE_CURRENT_SOURCE_DIR}/../core)
target_include_directories(app PRIVATE ${CORE}/include)
# build phase (Kconfig ORC_PHASE, default 1 = weeder): west build ... -- -DCONFIG_ORC_PHASE=2 for the arm build
target_compile_definitions(app PRIVATE ORC_PHASE=${CONFIG_ORC_PHASE})
target_sources(app PRIVATE
  src/main.c
  ${CORE}/src/orc_safety.c
  ${CORE}/src/orc_log.c
  ${CORE}/src/orc_codec.c
  ${CORE}/src/orc_gateway.c
  ${CORE}/src/orc_indicator.c
)

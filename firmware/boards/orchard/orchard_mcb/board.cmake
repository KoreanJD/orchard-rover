# SPDX-License-Identifier: Apache-2.0
# SWD on J2 (Cortex Debug 10P). Same runners as nucleo_g474re.
board_runner_args(stm32cubeprogrammer "--port=swd" "--reset-mode=hw")
board_runner_args(pyocd "--target=stm32g474retx")
board_runner_args(jlink "--device=STM32G474RE" "--speed=4000")

include(${ZEPHYR_BASE}/boards/common/stm32cubeprogrammer.board.cmake)
include(${ZEPHYR_BASE}/boards/common/pyocd.board.cmake)
include(${ZEPHYR_BASE}/boards/common/jlink.board.cmake)

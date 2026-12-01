# Set the minimum version of CMake that can be used
cmake_minimum_required(VERSION 3.20)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)
set(CMAKE_C_COMPILER_FORCED TRUE)
set(CMAKE_CXX_COMPILER_FORCED TRUE)

# Set target definition variables required by the toolchain file
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/target.cmake)

# Set the toolchain file for cross-compilation
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/gcc-arm-none-eabi.cmake)

# Project definition
project(examen_oled)

# Repositorio del STM32CubeF4: de aqui salen los .h y los .c de la HAL.
# Se puede cambiar desde fuera con -DCMSIS_ROOT=... sin tocar este archivo.
set(CMSIS_ROOT "/home/valentina/STM32Cube/Repository/STM32Cube_FW_F4_V1.28.0" CACHE PATH "STM32CubeF4 repository")
set(HAL_SRC ${CMSIS_ROOT}/Drivers/STM32F4xx_HAL_Driver/Src)

# Enable CMake support for ASM and C/CPP languages
enable_language(C ASM)

set(PROJECT_NAME examen_oled)

# Create an executable object type
add_executable(${PROJECT_NAME})

# Include additional CMake files for flags, components, and files
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/flags.cmake)
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/components.cmake)
include(${CMAKE_CURRENT_SOURCE_DIR}/cmake/files.cmake)

# Add sources to executable/library
target_sources(${PROJECT_NAME} PRIVATE
  # Project files (main.c, startup, syscall.c, sysmem.c are in cmake/files.cmake)
  ${CMAKE_SOURCE_DIR}/Core/Src/stm32f4xx_it.c
  ${CMAKE_SOURCE_DIR}/Core/Src/system_stm32f4xx.c

  # La aplicacion del examen
  ${CMAKE_SOURCE_DIR}/Core/app/app.c

  # Modulos (los cuatro primeros vienen de la tarea 3)
  ${CMAKE_SOURCE_DIR}/Core/common/system.c
  ${CMAKE_SOURCE_DIR}/Core/common/heartbeat.c
  ${CMAKE_SOURCE_DIR}/Core/common/cmd_parser.c
  ${CMAKE_SOURCE_DIR}/Core/common/commands.c
  ${CMAKE_SOURCE_DIR}/Core/common/uart2.c
  ${CMAKE_SOURCE_DIR}/Core/common/i2c1.c
  ${CMAKE_SOURCE_DIR}/Core/common/oled.c
  ${CMAKE_SOURCE_DIR}/Core/common/font5x7.c
  ${CMAKE_SOURCE_DIR}/Core/common/ds1307.c
  ${CMAKE_SOURCE_DIR}/Core/common/mpu6050.c
  ${CMAKE_SOURCE_DIR}/Core/common/ws2812.c
  ${CMAKE_SOURCE_DIR}/Core/common/adc1.c

  # HAL drivers (directo del repositorio de STM32Cube)
  ${HAL_SRC}/stm32f4xx_hal.c
  ${HAL_SRC}/stm32f4xx_hal_rcc.c
  ${HAL_SRC}/stm32f4xx_hal_gpio.c
  ${HAL_SRC}/stm32f4xx_hal_tim.c
  ${HAL_SRC}/stm32f4xx_hal_tim_ex.c
  ${HAL_SRC}/stm32f4xx_hal_dma.c
  ${HAL_SRC}/stm32f4xx_hal_cortex.c
  ${HAL_SRC}/stm32f4xx_hal_flash.c
  ${HAL_SRC}/stm32f4xx_hal_pwr.c
  ${HAL_SRC}/stm32f4xx_hal_uart.c
  ${HAL_SRC}/stm32f4xx_hal_adc.c
  ${HAL_SRC}/stm32f4xx_hal_adc_ex.c
  ${HAL_SRC}/stm32f4xx_hal_i2c.c
  ${HAL_SRC}/stm32f4xx_hal_spi.c
)

# Add include directories
target_include_directories(${PROJECT_NAME} PRIVATE
  # User defined include directories
  ${CMAKE_SOURCE_DIR}/Core/Inc
  ${CMAKE_SOURCE_DIR}/Core/common
  ${CMSIS_ROOT}/Drivers/STM32F4xx_HAL_Driver/Inc
  ${CMSIS_ROOT}/Drivers/CMSIS/Core/Include
  ${CMSIS_ROOT}/Drivers/CMSIS/Device/ST/STM32F4xx/Include
)

# Compiler options
target_compile_options(${PROJECT_NAME} PRIVATE
  # User defined compiler options
)

# Add additional defined symbols
target_compile_definitions(${PROJECT_NAME} PRIVATE
  STM32F411xE
)

# Linker options
target_link_options(${PROJECT_NAME} PRIVATE
  # User defined linker options
)

# Add additional linker search directories
target_link_directories(${PROJECT_NAME} PRIVATE
  # Add additional linker search directories here
)

# Add additional linker libraries
target_link_libraries(${PROJECT_NAME} PRIVATE
  # Add additional linker libraries here
)

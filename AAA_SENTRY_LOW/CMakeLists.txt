cmake_minimum_required(VERSION 3.20)

# CMake migration: select the GNU Arm compilers before project() through
# cmake/arm-none-eabi-gcc.cmake; the Keil project remains the source inventory.
project(Soilder LANGUAGES C CXX ASM)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS ON)

set(PROJECT_ROOT "${CMAKE_CURRENT_SOURCE_DIR}")
set(SOURCE_DIR "${PROJECT_ROOT}/Soilder")

# CMake migration: every architecture flag is shared by C, C++, assembly, and
# link steps so the application and the hard-float CMSIS-DSP archive use one ABI.
set(TARGET_FLAGS
    -mcpu=cortex-m4
    -mthumb
    -mfpu=fpv4-sp-d16
    -mfloat-abi=hard
)

# CMake migration: explicit module lists mirror the active Keil target groups;
# alternate vendor examples and inactive sources cannot enter the build by glob.
set(CORE_SOURCES
    ${SOURCE_DIR}/Core/Src/main.c
    ${SOURCE_DIR}/Core/Src/gpio.c
    ${SOURCE_DIR}/Core/Src/can.c
    ${SOURCE_DIR}/Core/Src/crc.c
    ${SOURCE_DIR}/Core/Src/dma.c
    ${SOURCE_DIR}/Core/Src/i2c.c
    ${SOURCE_DIR}/Core/Src/spi.c
    ${SOURCE_DIR}/Core/Src/tim.c
    ${SOURCE_DIR}/Core/Src/usart.c
    ${SOURCE_DIR}/Core/Src/stm32f4xx_it.c
    ${SOURCE_DIR}/Core/Src/stm32f4xx_hal_msp.c
    ${SOURCE_DIR}/Core/Src/system_stm32f4xx.c
)

set(USB_SOURCES
    ${SOURCE_DIR}/USB_DEVICE/App/usb_device.c
    ${SOURCE_DIR}/USB_DEVICE/App/usbd_desc.c
    ${SOURCE_DIR}/USB_DEVICE/App/usbd_cdc_if.c
    ${SOURCE_DIR}/USB_DEVICE/Target/usbd_conf.c
    ${SOURCE_DIR}/Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_core.c
    ${SOURCE_DIR}/Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ctlreq.c
    ${SOURCE_DIR}/Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ioreq.c
    ${SOURCE_DIR}/Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Src/usbd_cdc.c
)

set(HAL_SOURCES
    ${SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pcd.c
    ${SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pcd_ex.c
    ${SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_ll_usb.c
    ${SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc.c
    ${SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc_ex.c
    ${SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash.c
    ${SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash_ex.c
    ${SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash_ramfunc.c
    ${SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_gpio.c
    ${SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma_ex.c
    ${SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma.c
    ${SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr.c
    ${SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr_ex.c
    ${SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_cortex.c
    ${SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal.c
    ${SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_exti.c
    ${SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_can.c
    ${SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_crc.c
    ${SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_i2c.c
    ${SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_i2c_ex.c
    ${SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_spi.c
    ${SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim.c
    ${SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim_ex.c
    ${SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_uart.c
)

set(USER_MIDDLEWARE_SOURCES
    ${SOURCE_DIR}/User_File/1_Middleware/1_Driver/CAN/drv_can.cpp
    ${SOURCE_DIR}/User_File/1_Middleware/1_Driver/Math/drv_math.cpp
    ${SOURCE_DIR}/User_File/1_Middleware/1_Driver/TIM/drv_tim.cpp
    ${SOURCE_DIR}/User_File/1_Middleware/1_Driver/UART/drv_uart.cpp
    ${SOURCE_DIR}/User_File/1_Middleware/1_Driver/SPI/drv_spi.cpp
    ${SOURCE_DIR}/User_File/1_Middleware/1_Driver/IIC/drv_iic.cpp
    ${SOURCE_DIR}/User_File/1_Middleware/2_Algorithm/PID/alg_pid.cpp
    ${SOURCE_DIR}/User_File/1_Middleware/2_Algorithm/Queue/alg_queue.cpp
    ${SOURCE_DIR}/User_File/1_Middleware/2_Algorithm/Slope/alg_slope.cpp
    ${SOURCE_DIR}/User_File/1_Middleware/2_Algorithm/Timer/alg_timer.cpp
    ${SOURCE_DIR}/User_File/1_Middleware/2_Algorithm/Filter/alg_filter.cpp
    ${SOURCE_DIR}/User_File/1_Middleware/3_Debug/debug_log.cpp
    ${SOURCE_DIR}/User_File/1_Middleware/3_Debug/debug_cmd.cpp
    ${SOURCE_DIR}/User_File/1_Middleware/3_Debug/debug_fifo.cpp
    ${SOURCE_DIR}/User_File/1_Middleware/3_Debug/debug_cmd_interface.cpp
)

set(USER_DEVICE_SOURCES
    ${SOURCE_DIR}/User_File/2_Device/Motor/Motor_DJI/dvc_motor_dji.cpp
    ${SOURCE_DIR}/User_File/2_Device/Motor/Motor_DM/dvc_motor_dm.cpp
    ${SOURCE_DIR}/User_File/2_Device/DR16/dvc_dr16.cpp
    ${SOURCE_DIR}/User_File/2_Device/IMU/dm_imu.cpp
    ${SOURCE_DIR}/User_File/2_Device/BMI088/imu.cpp
    ${SOURCE_DIR}/User_File/2_Device/BMI088/kalman_filter.c
    ${SOURCE_DIR}/User_File/2_Device/BMI088/QuaternionEKF.c
    ${SOURCE_DIR}/User_File/2_Device/BMI088/BMI088_Driver.cpp
    ${SOURCE_DIR}/User_File/2_Device/Referee/dvc_referee.cpp
)

set(USER_APPLICATION_SOURCES
    ${SOURCE_DIR}/User_File/3_Chariot/1_Module/Chassis/crt_chassis.cpp
    ${SOURCE_DIR}/User_File/3_Chariot/1_Module/Nav/naivgation.cpp
    ${SOURCE_DIR}/User_File/3_Chariot/1_Module/Nav/intercation.cpp
    ${SOURCE_DIR}/User_File/4_Interaction/ita_robot.cpp
    ${SOURCE_DIR}/User_File/5_Task/tsk_config_and_callback.cpp
)

# CMake migration: replace the Arm assembler startup and ArmClang retarget file
# with repository-provided GNU startup code and the local newlib UART/syscall port.
set(GNU_PORT_SOURCES
    ${SOURCE_DIR}/Drivers/CMSIS/Device/ST/STM32F4xx/Source/Templates/gcc/startup_stm32f407xx.s
    ${PROJECT_ROOT}/cmake/syscalls.c
)

set(PROJECT_SOURCES
    ${CORE_SOURCES}
    ${USB_SOURCES}
    ${HAL_SOURCES}
    ${USER_MIDDLEWARE_SOURCES}
    ${USER_DEVICE_SOURCES}
    ${USER_APPLICATION_SOURCES}
    ${GNU_PORT_SOURCES}
)

add_executable(Soilder.elf ${PROJECT_SOURCES})

set(LINKER_SCRIPT "${PROJECT_ROOT}/cmake/stm32f407ighx_flash.ld")
set_property(TARGET Soilder.elf PROPERTY LINK_DEPENDS ${LINKER_SCRIPT})

target_include_directories(Soilder.elf PRIVATE
    ${SOURCE_DIR}/Core/Inc
    ${SOURCE_DIR}/USB_DEVICE/App
    ${SOURCE_DIR}/USB_DEVICE/Target
    ${SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Inc
    ${SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Inc/Legacy
    ${SOURCE_DIR}/Middlewares/ST/STM32_USB_Device_Library/Core/Inc
    ${SOURCE_DIR}/Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc
    ${SOURCE_DIR}/Drivers/CMSIS/Device/ST/STM32F4xx/Include
    ${SOURCE_DIR}/Drivers/CMSIS/Include
    ${SOURCE_DIR}/Middlewares/ST/ARM/DSP/Inc
    ${SOURCE_DIR}/User_Third_Party/eigen-3.3.9
    ${SOURCE_DIR}/User_File
)

target_compile_definitions(Soilder.elf PRIVATE
    USE_HAL_DRIVER
    STM32F407xx
)

target_compile_options(Soilder.elf PRIVATE
    ${TARGET_FLAGS}
    -O2
    -ffunction-sections
    -fdata-sections
    -fno-common
    -Wall
    $<$<COMPILE_LANGUAGE:CXX>:-fno-use-cxa-atexit>
    $<$<COMPILE_LANGUAGE:ASM>:-x>
    $<$<COMPILE_LANGUAGE:ASM>:assembler-with-cpp>
)

# CMake migration: preserve the selected Keil target's per-file optimization
# overrides; these -O0 options follow the target-wide -O2 in compile commands.
set(KEIL_O0_SOURCES
    ${SOURCE_DIR}/Core/Src/dma.c
    ${SOURCE_DIR}/Core/Src/i2c.c
    ${SOURCE_DIR}/Core/Src/spi.c
    ${SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_i2c.c
    ${SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_i2c_ex.c
    ${SOURCE_DIR}/Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_spi.c
    ${SOURCE_DIR}/User_File/2_Device/Referee/dvc_referee.cpp
    ${SOURCE_DIR}/User_File/4_Interaction/ita_robot.cpp
)
set_source_files_properties(${KEIL_O0_SOURCES} PROPERTIES COMPILE_OPTIONS -O0)

target_link_options(Soilder.elf PRIVATE
    ${TARGET_FLAGS}
    -T${LINKER_SCRIPT}
    --specs=nano.specs
    --specs=nosys.specs
    -Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/Soilder.map
    -Wl,--cref
    -Wl,--gc-sections
    -Wl,--print-memory-usage
    -Wl,-u,_printf_float
)

# CMake migration: use the hard-float GNU archive that accompanies the original
# ArmClang DSP library; the archive attributes were verified as VFP-register ABI.
set(CMSIS_DSP_LIBRARY
    ${SOURCE_DIR}/Middlewares/ST/ARM/DSP/Lib/libarm_cortexM4lf_math.a
)
target_link_libraries(Soilder.elf PRIVATE ${CMSIS_DSP_LIBRARY} m)

set(ELF_FILE ${CMAKE_CURRENT_BINARY_DIR}/Soilder.elf)
set(BIN_FILE ${CMAKE_CURRENT_BINARY_DIR}/Soilder.bin)
set(HEX_FILE ${CMAKE_CURRENT_BINARY_DIR}/Soilder.hex)

# CMake migration: produce the same flashable formats as Keil plus a raw binary
# and print deterministic size information after every successful link.
add_custom_command(TARGET Soilder.elf POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:Soilder.elf> ${BIN_FILE}
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:Soilder.elf> ${HEX_FILE}
    COMMAND ${CMAKE_SIZE} --format=berkeley $<TARGET_FILE:Soilder.elf>
    BYPRODUCTS ${BIN_FILE} ${HEX_FILE}
    COMMENT "Generating Soilder.bin, Soilder.hex, and size report"
    VERBATIM
)

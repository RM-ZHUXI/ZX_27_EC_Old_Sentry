# CMake migration: define the GNU Arm cross toolchain before project() so CMake
# never caches a host compiler for this bare-metal STM32 target.
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

set(TOOLCHAIN_PREFIX arm-none-eabi CACHE STRING "GNU Arm Embedded toolchain prefix")

set(CMAKE_C_COMPILER ${TOOLCHAIN_PREFIX}-gcc)
set(CMAKE_CXX_COMPILER ${TOOLCHAIN_PREFIX}-g++)
set(CMAKE_ASM_COMPILER ${TOOLCHAIN_PREFIX}-gcc)
set(CMAKE_AR ${TOOLCHAIN_PREFIX}-ar CACHE FILEPATH "Archiver executable")
set(CMAKE_OBJCOPY ${TOOLCHAIN_PREFIX}-objcopy CACHE FILEPATH "Firmware converter executable")
set(CMAKE_OBJDUMP ${TOOLCHAIN_PREFIX}-objdump CACHE FILEPATH "Object inspector executable")
set(CMAKE_NM ${TOOLCHAIN_PREFIX}-nm CACHE FILEPATH "Symbol inspector executable")
set(CMAKE_READELF ${TOOLCHAIN_PREFIX}-readelf CACHE FILEPATH "ELF inspector executable")
set(CMAKE_SIZE ${TOOLCHAIN_PREFIX}-size CACHE FILEPATH "Firmware size executable")

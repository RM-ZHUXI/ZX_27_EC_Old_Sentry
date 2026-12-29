# 27全向哨兵

RoboMaster 全向哨兵的上下板固件。两块板分别使用 STM32F407，各自编译，通过 CAN2 交换控制指令和反馈。

| 工程 | 主要职责 | 文档 |
| --- | --- | --- |
| [上板 · AAA_SENTRY_HIGH](AAA_SENTRY_HIGH/C_Board_v1.2.0/) | 遥控输入、上位机通信、小 YAW、PITCH 和发射机构 | [工程说明](AAA_SENTRY_HIGH/C_Board_v1.2.0/README.md) · [导航接口](AAA_SENTRY_HIGH/C_Board_v1.2.0/NUC_NAVIGATION_INTERFACE.md) |
| [下板 · AAA_SENTRY_LOW](AAA_SENTRY_LOW/) | 全向底盘、大 YAW 和裁判系统数据回传 | [构建说明](AAA_SENTRY_LOW/CMAKE_BUILD.md) · [底盘控制](AAA_SENTRY_LOW/CHASSIS_BODY_PID.md) · [串口调试](AAA_SENTRY_LOW/CHASSIS_UART1.md) |

## 编译

需要 CMake 3.22 或更高版本、Ninja 和 GNU Arm Embedded 工具链。请先确认命令行能找到 `arm-none-eabi-gcc` 和 `arm-none-eabi-g++`。在仓库根目录执行以下命令。

### 上板

```powershell
cd AAA_SENTRY_HIGH/C_Board_v1.2.0
cmake --preset Debug
cmake --build --preset Debug
cd ../..
```

生成的固件为 `AAA_SENTRY_HIGH/C_Board_v1.2.0/build/Debug/C_Board.elf`。

### 下板

```powershell
cd AAA_SENTRY_LOW
cmake -S . -B build -G Ninja "-DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi-gcc.cmake" "-DCMAKE_BUILD_TYPE=Debug"
cmake --build build
cd ..
```

固件位于 `AAA_SENTRY_LOW/build/`，包括 `Soilder.elf`、`Soilder.bin` 和 `Soilder.hex`。下板也保留了 [Keil 工程](AAA_SENTRY_LOW/Soilder/MDK-ARM/Soilder.uvprojx)。

## 使用说明

两个工程的测试分别放在 [上板 tests](AAA_SENTRY_HIGH/C_Board_v1.2.0/tests/) 和 [下板 tests](AAA_SENTRY_LOW/tests/)。上板和下板固件不能混用。编译通过仅说明工程可以生成固件，上车前仍需核对硬件接线、CAN ID、机械零位与限位参数。

工程内的第三方库保留各自的版权声明和许可文件。

# CMake 构建说明 / CMake Build Guide

## 状态 / Status

- 中文：目标 `Soilder`，状态为 **已生成、未通过技能校验器**。环境检查、全新 CMake 配置、编译、链接和固件产物生成均成功；转换校验器把 Keil 中 30 个仅供浏览的头文件和 1 个链接库误判为独立编译单元，因此按技能的严格规则不标记为“已验证”。
- English: Target `Soilder`; status: **generated, unverified by the conversion validator**. The environment check, clean CMake configure, compile, link, and firmware artifact generation succeeded. The conversion validator incorrectly treated 30 IDE-only header entries and one linked library as standalone compilation units, so the migration is not labelled "validated" under the skill's strict rule.

## 环境检查 / Environment Check

中文：在本目录执行以下命令。检查器只报告工具状态，不安装软件、不修改 `PATH`。

English: Run this command from this directory. The checker only reports tool status; it does not install software or modify `PATH`.

```powershell
python check_build_env.py
```

已确认 CMake 3.28.1、Ninja 1.11.1、GNU Arm C/C++ 14.3.1 及所需 binutils 可用。

CMake 3.28.1, Ninja 1.11.1, GNU Arm C/C++ 14.3.1, and the required binutils were confirmed available.

## 编译 / Build

中文：在 `AAA_SENTRY_LOW` 根目录依次执行：

English: Run these commands from the `AAA_SENTRY_LOW` root:

```powershell
cmake -S . -B build -G Ninja "-DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi-gcc.cmake"
cmake --build build
```

## 编译产物 / Build Outputs

| 文件 / File | 简介 / Description |
| --- | --- |
| `build/Soilder.elf` | 可调试固件与符号 / Debuggable firmware and symbols |
| `build/Soilder.bin` | 原始烧录镜像 / Raw programming image |
| `build/Soilder.hex` | Intel HEX 烧录镜像 / Intel HEX programming image |
| `build/Soilder.map` | 链接映射与内存分布 / Link map and memory layout |

## 验证结果与边界 / Validation Results and Limits

- 中文：干净构建成功；75 个真实 C/C++/汇编编译单元与 Keil 目标一致（含 GNU 启动文件和 newlib syscall 两项明确替换），缺失 0、额外 0。所有编译命令均使用 Cortex-M4F、VFPv4-D16、硬浮点 ABI。
- English: The clean build succeeded. All 75 real C/C++/assembly compilation units match the Keil target, including the explicit GNU startup and newlib syscall substitutions; zero are missing or extra. Every compile command uses Cortex-M4F, VFPv4-D16, and the hard-float ABI.
- 中文：GNU 镜像使用 Flash 88,240 B；静态及保留 RAM 共 36,816 B，其中装载到 RAM 的 `.data` 为 880 B，`.bss` 加预留堆栈为 35,936 B。Keil 参考值为 Flash 148,972 B、RW/ZI RAM 39,120 B；不同编译器和标准库导致尺寸不可直接等同。
- English: The GNU image uses 88,240 B of Flash and 36,816 B of static/reserved RAM: 880 B of RAM-loaded `.data` and 35,936 B of `.bss` plus reserved heap/stack. The Keil reference is 148,972 B of Flash and 39,120 B of RW/ZI RAM; compiler and runtime differences make the raw sizes non-equivalent.
- 中文：未执行烧录和实机启动/外设验证。GCC 还暴露了原应用中的潜在未初始化变量、严格别名和 `printf` 格式告警；构建系统没有屏蔽这些告警，也没有修改应用逻辑。
- English: Flashing and on-hardware startup/peripheral checks were not performed. GCC also exposes pre-existing possible-uninitialized, strict-aliasing, and `printf` format warnings; the build does not suppress them, and application logic was not changed.

# Cortex-M3 bare-metal 交叉编译工具链配置；优先使用 CubeCLT，缺省回退到 PATH。
# @author hajihong
# @date 2026-11
set(CMAKE_SYSTEM_NAME               Generic)
set(CMAKE_SYSTEM_PROCESSOR          arm)

set(CMAKE_C_COMPILER_ID GNU)
set(CMAKE_CXX_COMPILER_ID GNU)

# GCC 工具链路径解析（2026-11-29 修复）
# 原版只写裸命令名 arm-none-eabi-gcc（依赖 PATH），VS Code 的 CMake Tools
# 不注入 CubeCLT 的 PATH，导致 "spawn cube-cmake ENOENT" / 找不到编译器。
# 三级回退：① 环境变量 CUBE_BUNDLE_PATH（ST 扩展注入）
#           ② 本机 CubeCLT bundles 绝对路径（命令行/VS Code 都可用）
#           ③ 裸命令名（仅当 PATH 里确实有 arm-none-eabi-gcc 时）
set(_CUBE_BUNDLE "")
if(DEFINED ENV{CUBE_BUNDLE_PATH} AND NOT "$ENV{CUBE_BUNDLE_PATH}" STREQUAL "")
    set(_CUBE_BUNDLE "$ENV{CUBE_BUNDLE_PATH}")
elseif(EXISTS "C:/Users/admin/AppData/Local/stm32cube/bundles/gnu-tools-for-stm32/15.3.1+st.1/bin/arm-none-eabi-gcc.exe")
    set(_CUBE_BUNDLE "C:/Users/admin/AppData/Local/stm32cube/bundles")
endif()

if(NOT "${_CUBE_BUNDLE}" STREQUAL "")
    set(TOOLCHAIN_BIN "${_CUBE_BUNDLE}/gnu-tools-for-stm32/15.3.1+st.1/bin")
    set(CMAKE_C_COMPILER   "${TOOLCHAIN_BIN}/arm-none-eabi-gcc.exe")
    set(CMAKE_CXX_COMPILER "${TOOLCHAIN_BIN}/arm-none-eabi-g++.exe")
    set(CMAKE_ASM_COMPILER "${TOOLCHAIN_BIN}/arm-none-eabi-gcc.exe")
    set(CMAKE_LINKER       "${TOOLCHAIN_BIN}/arm-none-eabi-g++.exe")
    set(CMAKE_OBJCOPY      "${TOOLCHAIN_BIN}/arm-none-eabi-objcopy.exe")
    set(CMAKE_SIZE         "${TOOLCHAIN_BIN}/arm-none-eabi-size.exe")
else()
    set(TOOLCHAIN_PREFIX   arm-none-eabi-)
    set(CMAKE_C_COMPILER   ${TOOLCHAIN_PREFIX}gcc)
    set(CMAKE_CXX_COMPILER ${TOOLCHAIN_PREFIX}g++)
    set(CMAKE_ASM_COMPILER ${CMAKE_C_COMPILER})
    set(CMAKE_LINKER       ${TOOLCHAIN_PREFIX}g++)
    set(CMAKE_OBJCOPY      ${TOOLCHAIN_PREFIX}objcopy)
    set(CMAKE_SIZE         ${TOOLCHAIN_PREFIX}size)
endif()

set(CMAKE_EXECUTABLE_SUFFIX_ASM     ".elf")
set(CMAKE_EXECUTABLE_SUFFIX_C       ".elf")
set(CMAKE_EXECUTABLE_SUFFIX_CXX     ".elf")

set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

# MCU specific flags
set(TARGET_FLAGS "-mcpu=cortex-m3 ")

set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${TARGET_FLAGS}")
set(CMAKE_ASM_FLAGS "${CMAKE_C_FLAGS} -x assembler-with-cpp -MMD -MP")
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -Wall -fdata-sections -ffunction-sections -fstack-usage")

# The cyclomatic-complexity parameter must be defined for the Cyclomatic complexity feature in STM32CubeIDE to work.
# However, most GCC toolchains do not support this option, which causes a compilation error; for this reason, the feature is disabled by default.
# set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -fcyclomatic-complexity")

set(CMAKE_C_FLAGS_DEBUG "-O0 -g3")
set(CMAKE_C_FLAGS_RELEASE "-Os -g0")
set(CMAKE_CXX_FLAGS_DEBUG "-O0 -g3")
set(CMAKE_CXX_FLAGS_RELEASE "-Os -g0")

set(CMAKE_CXX_FLAGS "${CMAKE_C_FLAGS} -fno-rtti -fno-exceptions -fno-threadsafe-statics")

set(CMAKE_EXE_LINKER_FLAGS "${TARGET_FLAGS}")
set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -T \"${CMAKE_SOURCE_DIR}/STM32F103xx_FLASH.ld\"")
set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} --specs=nano.specs")
set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -Wl,-Map=${CMAKE_PROJECT_NAME}.map -Wl,--gc-sections")
set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -Wl,--print-memory-usage")
set(TOOLCHAIN_LINK_LIBRARIES "m")

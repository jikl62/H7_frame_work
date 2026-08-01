cmake_minimum_required(VERSION 3.22)

# ============================================================
# 项目基本配置
# ============================================================

# STM32 交叉编译时，测试编译只生成静态库，
# 避免 CMake 尝试生成并运行 Windows 可执行程序。
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

set(CMAKE_PROJECT_NAME H7_Framework)

project(${CMAKE_PROJECT_NAME}
        C
        CXX
        ASM
)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)


# ============================================================
# Cortex-M7 硬件架构配置
# ============================================================

set(CPU_FLAGS
        -mcpu=cortex-m7
        -mthumb
        -mfpu=fpv5-d16
        -mfloat-abi=hard
)


# ============================================================
# 收集 User 公共代码
#
# 注意：
# User/App 目录必须排除。
# 具体启用哪个 App，由 ACTIVE_APP 和 App 自己的
# CMakeLists.txt 负责。
# ============================================================

file(GLOB_RECURSE ALL_USER_SOURCES CONFIGURE_DEPENDS
        "User/*.c"
        "User/*.cpp"
        "User/*.s"
)

set(USER_SOURCES ${ALL_USER_SOURCES})

list(FILTER USER_SOURCES
        EXCLUDE
        REGEX "/User/App/"
)


# ============================================================
# 自动递归收集公共头文件目录
#
# 同样排除 User/App，防止不同机器人 App 的头文件互相污染。
# ============================================================

file(GLOB_RECURSE ALL_H_FILES CONFIGURE_DEPENDS
        "User/*.h"
        "User/*.hpp"
        "Core/*.h"
)

set(ALL_INCLUDE_DIRS "")

foreach(FILE_PATH ${ALL_H_FILES})
    get_filename_component(DIR_PATH
            ${FILE_PATH}
            DIRECTORY
    )

    list(APPEND ALL_INCLUDE_DIRS
            ${DIR_PATH}
    )
endforeach()

list(REMOVE_DUPLICATES ALL_INCLUDE_DIRS)

list(FILTER ALL_INCLUDE_DIRS
        EXCLUDE
        REGEX "/User/App/"
)


# ============================================================
# 收集 CMSIS-DSP 主源文件
# ============================================================

file(GLOB_RECURSE CMSIS_DSP_ALL_SOURCES CONFIGURE_DEPENDS
        "Middlewares/Third_Party/CMSIS-DSP/Source/*/*.c"
)

set(CMSIS_DSP_SOURCES "")

foreach(SOURCE_FILE ${CMSIS_DSP_ALL_SOURCES})

    # 取得源文件名，例如 arm_abs_f32.c
    get_filename_component(FILE_NAME
            ${SOURCE_FILE}
            NAME
    )

    # 取得源文件所在目录
    get_filename_component(DIR_PATH
            ${SOURCE_FILE}
            DIRECTORY
    )

    # 取得最末级目录名
    get_filename_component(DIR_NAME
            ${DIR_PATH}
            NAME
    )

    # 只保留和目录同名的聚合源文件
    if(FILE_NAME STREQUAL "${DIR_NAME}.c")
        list(APPEND CMSIS_DSP_SOURCES
                ${SOURCE_FILE}
        )
    endif()

endforeach()


# ============================================================
# 创建主固件目标
#
# 此处只加入：
# 1. User 公共源文件
# 2. CMSIS-DSP 源文件
#
# 不允许手动添加 User/App/6_Fly_Robot 中的文件。
# ============================================================

add_executable(${CMAKE_PROJECT_NAME}
        ${USER_SOURCES}
        ${CMSIS_DSP_SOURCES}
)


# ============================================================
# 主工程公共头文件目录
# ============================================================

target_include_directories(${CMAKE_PROJECT_NAME} PUBLIC
        ${ALL_INCLUDE_DIRS}

        Core/Inc

        Drivers/CMSIS/Include
        Drivers/CMSIS/Device/ST/STM32H7xx/Include

        Drivers/STM32H7xx_HAL_Driver/Inc

        Middlewares/Third_Party/CMSIS-DSP/Include
        Middlewares/Third_Party/CMSIS-DSP/PrivateInclude
)


# ============================================================
# 编译宏定义
# ============================================================

target_compile_definitions(${CMAKE_PROJECT_NAME} PUBLIC
        STM32H723xx
        USE_HAL_DRIVER
        ARM_MATH_CM7
        __FPU_PRESENT=1U

        HAL_ASSERT_DISABLE=1
        ARM_MATH_MATRIX_CHECK=0
        ARM_MATH_ROUNDING=0

        $<$<CONFIG:Debug>:DEBUG_MODE>
        $<$<CONFIG:Release>:RELEASE_MODE>
)


# ============================================================
# 编译选项
# ============================================================

target_compile_options(${CMAKE_PROJECT_NAME} PUBLIC
        ${CPU_FLAGS}

        -Wall
        -Wextra
        -Wno-comment
        -Wno-unused-parameter
        -Wno-unused-but-set-variable

        -Werror=implicit-function-declaration
        -Werror=incompatible-pointer-types

        -fdata-sections
        -ffunction-sections

        $<$<CONFIG:Debug>:-Og>
        $<$<CONFIG:Debug>:-g3>
        $<$<CONFIG:Debug>:-fno-omit-frame-pointer>
        $<$<CONFIG:Debug>:-fno-lto>

        $<$<CONFIG:Release>:-O3>
        $<$<CONFIG:Release>:-g3>
        $<$<CONFIG:Release>:-funroll-loops>
)


# ============================================================
# 链接选项
# ============================================================

target_link_options(${CMAKE_PROJECT_NAME} PUBLIC
        ${CPU_FLAGS}

        -Wl,--gc-sections
        -Wl,--print-memory-usage
        -Wl,--relax

        $<$<CONFIG:Release>:-flto=auto>
)


# ============================================================
# 选择当前启用的机器人 App
#
# 同一时间只能启用一个。
# ============================================================

#set(ACTIVE_APP "1_Catapult_Hero")
#set(ACTIVE_APP "2_Engineer")

set(ACTIVE_APP "6_Fly_Robot")

#set(ACTIVE_APP "7_Sentry_Master")
#set(ACTIVE_APP "7_Sentry_Slave")


# ============================================================
# 加入 CubeMX 和当前 App
# ============================================================

add_subdirectory(cmake/stm32cubemx)

add_subdirectory(User/App/${ACTIVE_APP})


# ============================================================
# 主工程链接库
# ============================================================

target_link_libraries(${CMAKE_PROJECT_NAME}
        stm32cubemx
        m
)


# ============================================================
# 生成 HEX 和 BIN 文件
# ============================================================

set(HEX_FILE
        ${PROJECT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.hex
)

set(BIN_FILE
        ${PROJECT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.bin
)

add_custom_command(
        TARGET ${CMAKE_PROJECT_NAME}
        POST_BUILD

        COMMAND ${CMAKE_OBJCOPY}
        -O ihex
        $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
        "${HEX_FILE}"

        COMMAND ${CMAKE_OBJCOPY}
        -O binary
        $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
        "${BIN_FILE}"

        COMMENT "Generating Output Files..."
)
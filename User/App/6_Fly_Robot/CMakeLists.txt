cmake_minimum_required(VERSION 3.22)

# ============================================================
# 6_Fly_Robot App 构建配置
# ============================================================

# 1. 递归搜索 6_Fly_Robot 目录下的全部源文件
file(GLOB_RECURSE APP_SOURCES CONFIGURE_DEPENDS
            "*c"
            "*.cpp"
            "*.s"
)

# 旧的单电机开环测试不进入正式云台固件，但保留源码供台架参考。
list(FILTER APP_SOURCES EXCLUDE REGEX "/Motor_Test/")

# 2. 把 Fly Robot 的源文件编译成静态库
add_library(App_Module STATIC ${APP_SOURCES})

# 3. 递归搜索 6_Fly_Robot 目录下的全部头文件
file(GLOB_RECURSE APP_HEADER_FILES CONFIGURE_DEPENDS
        "*.h"
        "*.hpp"

)


# 4. 从头文件路径中提取头文件所在目录
set(APP_INCLUDE_DIRS "")

foreach(HEADER_FILE ${APP_HEADER_FILES})
    get_filename_component(HEADER_DIR ${HEADER_FILE} DIRECTORY)
    list(APPEND APP_INCLUDE_DIRS ${HEADER_DIR})
endforeach()

# 删除重复的头文件目录
if(APP_INCLUDE_DIRS)
    list(REMOVE_DUPLICATES APP_INCLUDE_DIRS)
endif()

# 5. 添加 Fly Robot 自己的头文件搜索路径
target_include_directories(App_Module PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}
        ${APP_INCLUDE_DIRS}
)

# 6. 添加 Cortex-M7 编译参数
if(CPU_FLAGS)
    target_compile_options(App_Module PRIVATE
            ${CPU_FLAGS}
    )
endif()

# 7. 添加通用编译选项
target_compile_options(App_Module PRIVATE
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

# 8. 添加 STM32H723 工程所需的宏定义
target_compile_definitions(App_Module PRIVATE
        STM32H723xx
        USE_HAL_DRIVER
        ARM_MATH_CM7
        __FPU_PRESENT=1U

        $<$<CONFIG:Debug>:DEBUG_MODE>
        $<$<CONFIG:Release>:RELEASE_MODE>
)

# 9. 链接 CubeMX 生成的 HAL、CMSIS 和外设代码
target_link_libraries(App_Module PRIVATE
        stm32cubemx
)

# 10. 获取主工程已经配置好的公共头文件路径
get_target_property(
        FRAMEWORK_INCLUDE_DIRS
        ${CMAKE_PROJECT_NAME}
        INCLUDE_DIRECTORIES
)

if(FRAMEWORK_INCLUDE_DIRS)
    target_include_directories(App_Module PRIVATE
            ${FRAMEWORK_INCLUDE_DIRS}
    )
endif()

# 11. 强制把 App_Module 中的全部目标文件链接进主程序
#
# 必须使用 whole-archive。
# All_Task.c 中后续会提供 FreeRTOS 弱函数的强实现；
# 如果不强制链接，链接器可能不会从静态库中提取这些目标文件。
target_link_libraries(${CMAKE_PROJECT_NAME}
        -Wl,--whole-archive
        App_Module
        -Wl,--no-whole-archive
)




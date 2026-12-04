# ============================================================================
# AFC-7 A35 侧 CMake 构建脚本当 (适配 OpenSTLinux Yocto SDK & 预编译 MAVSDK 架构)
# ============================================================================

# 要求 CMake 的最低版本
cmake_minimum_required(VERSION 3.16)

# ----------------------------------------------------------------------------
# 1. 自动提取当前文件夹名称作为项目名称
# ----------------------------------------------------------------------------
get_filename_component(DIR_NAME ${CMAKE_CURRENT_SOURCE_DIR} NAME)
project(${DIR_NAME} C CXX)

# 设置 C/C++ 标准
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_C_STANDARD 11)

# ============================================================================
# 【核心重构】：MAVSDK 源码与预编译库解耦架构
# ============================================================================
# 定义系统预编译库统一路径
set(AFC7_SYSLIB_DIR "${CMAKE_CURRENT_SOURCE_DIR}/AFCSysLib")
set(MAVSDK_SYS_PATH "${AFC7_SYSLIB_DIR}/MAVSDK")

# 强制劫持 CMake Install 路径：当执行源码编译时，产物将直接输出到 MAVSDK_SYS_PATH
set(CMAKE_INSTALL_PREFIX "${MAVSDK_SYS_PATH}" CACHE PATH "Force install to AFCSysLib" FORCE)

# 定义预编译库编译开关（默认 OFF，绝不参与日常业务代码编译）
option(BUILD_MAVSDK "Rebuild MAVSDK from source" OFF)

if(BUILD_MAVSDK)
    message(STATUS "*** [AFC-7] 开启 MAVSDK 源码重编，编译完成后将自动安装至: ${MAVSDK_SYS_PATH}")
    
    # MAVSDK 源码编译参数配置
    set(BUILD_MAVSDK_SERVER OFF CACHE BOOL "Build mavsdk_server" FORCE)
    set(BUILD_SHARED_LIBS OFF CACHE BOOL "Build static MAVSDK" FORCE)
    set(BUILD_TESTS OFF CACHE BOOL "Build MAVSDK tests" FORCE)
    set(ENABLED_PLUGINS "telemetry_server" "action_server" "param_server" CACHE STRING
        "MAVSDK 服务器插件列表 (Task 0 通过 -D 覆盖为全量大满贯)")
    set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE BOTH)
    
    # 引入源码进行全量编译
    add_subdirectory(third_party/MAVSDK/cpp)
else()
    message(STATUS "*** [AFC-7] 🚀 跳过 MAVSDK 源码编译，直接链接预编译库")
endif()

# 全局引入 MAVSDK 预编译库的头文件与静态库目录
include_directories(${MAVSDK_SYS_PATH}/Inc)
include_directories(${MAVSDK_SYS_PATH}/Inc/mavsdk)  # 👈 新增这一行
link_directories(${MAVSDK_SYS_PATH}/Lib)

# ----------------------------------------------------------------------------
# 3. 自动扫描本地源码与引入 Common 共享目录
# ----------------------------------------------------------------------------
file(GLOB LOCAL_SRCS CONFIGURE_DEPENDS "*.cpp" "*.c")

# 引入与 M33 共享的公共目录
set(COMMON_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../Common")
set(ALL_SRCS ${LOCAL_SRCS})

# ----------------------------------------------------------------------------
# 4. 定义可执行文件目标
# ----------------------------------------------------------------------------
add_executable(${PROJECT_NAME} ${ALL_SRCS})

# ----------------------------------------------------------------------------
# 5. 配置头文件路径与链接库
# ----------------------------------------------------------------------------
target_include_directories(${PROJECT_NAME} PRIVATE 
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${COMMON_DIR}
)

# 显式链接库文件。由于已经设定了 link_directories，编译器会直接在 AFCSysLib/MAVSDK/lib 里寻找
# （v2.12.6 插件已折叠至 mavsdk 核心库中，补充其底层第三方依赖防止符号缺失）
file(GLOB MAVSDK_ALL_LIBS "${MAVSDK_SYS_PATH}/Lib/*.a")
target_link_libraries(${PROJECT_NAME} PRIVATE
    mavsdk
    curl
    z
    lzma
    pthread
    m
    
    # --- MAVSDK 终极依赖闭环 ---
    -Wl,--start-group
    ${MAVSDK_ALL_LIBS}
    -Wl,--end-group
    pthread dl m atomic
)

# ----------------------------------------------------------------------------
# 6. 编译选项优化与自定义打印
# ----------------------------------------------------------------------------
target_compile_options(${PROJECT_NAME} PRIVATE
    -Wall
    -g
    -O0
    -mcpu=cortex-a35+crc
    -Wno-address-of-packed-member
)

add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E echo "=================================================="
    COMMAND ${CMAKE_COMMAND} -E echo " ✅ 代码编译成功！预编译库已完美隔离。"
    COMMAND ${CMAKE_COMMAND} -E echo " 🎯 实体文件已生成: $<TARGET_FILE:${PROJECT_NAME}>"
    COMMAND ${CMAKE_COMMAND} -E echo " 🚀 您现在可以安全地进行部署或按下 F5 启动联机调试！"
    COMMAND ${CMAKE_COMMAND} -E echo "=================================================="
)
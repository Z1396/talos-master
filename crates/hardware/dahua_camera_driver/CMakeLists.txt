# ============================================================================
# 大华/华睿 IMVApi 工业相机驱动
#
# 说明：
#   1. 新版大华 SDK 使用纯 C 接口（IMVApi.h），不再依赖旧版 Dahua::GenICam
#      C++ 类，因此可以直接在 talos 的 C++23 工程中编译。
#   2. 默认优先使用仓库内 3dparty/dahua_sdk，其次使用官方默认安装路径
#      /opt/HuarayTech/MVviewer。
#   3. 非 x86_64 平台或找不到 SDK 时自动退化为 stub，保证 talos 仍可编译，
#      切换回海康相机不受影响。
# ============================================================================

option(DAHUA_FORCE_STUB "Force building dahua camera driver with stub" OFF)

set(DAHUA_SDK_ROOT "${CMAKE_SOURCE_DIR}/3dparty/dahua_sdk"
    CACHE PATH "Dahua/IRAYPLE IMVApi SDK root directory")

if(NOT EXISTS "${DAHUA_SDK_ROOT}/include/IMVApi.h")
    if(EXISTS "/opt/HuarayTech/MVviewer/include/IMVApi.h")
        set(DAHUA_SDK_ROOT "/opt/HuarayTech/MVviewer")
    endif()
endif()

set(DAHUA_SDK_LIB_DIR "")
if(EXISTS "${DAHUA_SDK_ROOT}/lib/amd64/libMVSDK.so")
    set(DAHUA_SDK_LIB_DIR "${DAHUA_SDK_ROOT}/lib/amd64")
elseif(EXISTS "${DAHUA_SDK_ROOT}/lib/m64x86/libMVSDK.so")
    set(DAHUA_SDK_LIB_DIR "${DAHUA_SDK_ROOT}/lib/m64x86")
elseif(EXISTS "${DAHUA_SDK_ROOT}/lib/libMVSDK.so")
    set(DAHUA_SDK_LIB_DIR "${DAHUA_SDK_ROOT}/lib")
endif()

if(DAHUA_SDK_LIB_DIR
   AND EXISTS "${DAHUA_SDK_ROOT}/include/IMVApi.h"
   AND CMAKE_SYSTEM_NAME STREQUAL "Linux"
   AND CMAKE_SYSTEM_PROCESSOR STREQUAL "x86_64"
   AND NOT DAHUA_FORCE_STUB)
    set(DAHUA_USE_SDK TRUE)
else()
    set(DAHUA_USE_SDK FALSE)
endif()

if(DAHUA_USE_SDK)
    message(STATUS "Building dahuacamera with IMVApi SDK: ${DAHUA_SDK_ROOT}")

    crate(
        NAME dahuacamera
        TYPE SHARED
        SOURCES
            src/dahua_camera.cpp
        PUBLIC_DEPS
            opencv_core
            fmt::fmt
        PRIVATE_DEPS
            talos_log
            opencv_imgproc
    )

    target_include_directories(dahuacamera SYSTEM PRIVATE "${DAHUA_SDK_ROOT}/include")

    # 运行时优先加载仓库内这一份 libMVSDK，避免软链缺失时误用 /opt 旧版 SDK
    target_compile_definitions(dahuacamera PRIVATE
        DAHUA_SDK_LIBMVSDK_PATH="${DAHUA_SDK_LIB_DIR}/libMVSDK.so")

    # 关键：不直接链接 libMVSDK，而是在代码里 dlopen(RTLD_LOCAL)。
    # 大华 libImageSave.so 自带一份 libjpeg/zlib 并全局导出，直接链接会把
    # jpeg_CreateCompress 等符号注入全局命名空间，抢占 OpenCV/Foxglove 的 JPEG 编码。
    target_link_libraries(dahuacamera PRIVATE ${CMAKE_DL_LIBS})

    # 使用 DT_RPATH 而不是 DT_RUNPATH，保证 dlopen("libMVSDK.so") 能通过
    # RPATH 找到 SDK 目录及其 GenICam 依赖，运行时不依赖 LD_LIBRARY_PATH。
    target_link_options(dahuacamera PRIVATE "-Wl,--disable-new-dtags")

    set(DAHUA_GENICAM_LIB_DIR "${DAHUA_SDK_LIB_DIR}/GenICam/bin/Linux64_x64")
    set_target_properties(dahuacamera PROPERTIES
        BUILD_RPATH "${DAHUA_SDK_LIB_DIR};${DAHUA_GENICAM_LIB_DIR};${CMAKE_INSTALL_RPATH}"
        INSTALL_RPATH "${TALOS_INSTALL_RPATH};${DAHUA_SDK_LIB_DIR};${DAHUA_GENICAM_LIB_DIR}"
        BUILD_WITH_INSTALL_RPATH FALSE
    )

    crate_silence_warnings(dahuacamera)
else()
    message(STATUS "Building dahuacamera with stub (Dahua IMVApi SDK unavailable)")

    crate(
        NAME dahuacamera
        TYPE SHARED
        SOURCES
            src/dahua_camera_stub.cpp
        PUBLIC_DEPS
            opencv_core
            fmt::fmt
        PRIVATE_DEPS
            talos_log
    )
endif()

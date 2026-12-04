crate(
    NAME scheduler
    TYPE SHARED
    PUBLIC_DEPS
        primitive
        talos_log
        fmt::fmt
        spdlog::spdlog
    PRIVATE_DEPS
        magic_enum
        TBB::tbb
        nlohmann_json::nlohmann_json
)

# rclcompat 测试需要额外的 include 目录
if(TARGET rclcompat_test)
    target_include_directories(rclcompat_test PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
    )
endif()

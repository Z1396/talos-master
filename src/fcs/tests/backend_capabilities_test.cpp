#include <gtest/gtest.h>

#include "runtime/l1_l2_setup.hpp"

namespace {

using fcs::hardware::DaedalusConfig;
using fcs::hardware::DirectConfig;
using fcs::hardware::HardwareBackendConfig;
using fcs::runtime::backend_capabilities;

TEST(BackendCapabilitiesTest, DirectEnablesCameraMcuAndWeaponAlgorithm) {
    const HardwareBackendConfig backend = DirectConfig{.camera_only = false, .transport = fcs::hardware::Direct};
    const auto caps = backend_capabilities(backend);
    EXPECT_TRUE(caps.camera_enabled);
    EXPECT_TRUE(caps.mcu_enabled);
    EXPECT_TRUE(caps.weapon_algorithm_enabled);
    EXPECT_FALSE(caps.imu_only);
}

TEST(BackendCapabilitiesTest, CameraOnlyDisablesMcuButKeepsAlgorithm) {
    const HardwareBackendConfig backend = DirectConfig{.camera_only = true, .transport = fcs::hardware::Direct};
    const auto caps = backend_capabilities(backend);
    EXPECT_TRUE(caps.camera_enabled);
    EXPECT_FALSE(caps.mcu_enabled);
    EXPECT_TRUE(caps.weapon_algorithm_enabled);
    EXPECT_FALSE(caps.imu_only);
}

TEST(BackendCapabilitiesTest, ImuOnlySkipsCameraAndWeaponAlgorithm) {
    DirectConfig direct{
        .camera_only = false, .imu_only = true, .transport = fcs::hardware::Direct};
    const HardwareBackendConfig backend = direct;
    const auto caps = backend_capabilities(backend);
    EXPECT_FALSE(caps.camera_enabled);
    EXPECT_TRUE(caps.mcu_enabled);
    EXPECT_FALSE(caps.weapon_algorithm_enabled);
    EXPECT_TRUE(caps.imu_only);
}

TEST(BackendCapabilitiesTest, DaedalusUsesFullSimulationPipeline) {
    const HardwareBackendConfig backend = DaedalusConfig{};
    const auto caps = backend_capabilities(backend);
    EXPECT_TRUE(caps.camera_enabled);
    EXPECT_TRUE(caps.mcu_enabled);
    EXPECT_TRUE(caps.weapon_algorithm_enabled);
    EXPECT_FALSE(caps.imu_only);
}

} // namespace

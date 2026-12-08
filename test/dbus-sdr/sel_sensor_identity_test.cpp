// SPDX-License-Identifier: Apache-2.0
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES.
#include "dbus-sdr/sel_sensor_identity.hpp"

#include <gtest/gtest.h>

namespace
{
using ipmi::sel::remapSensorIdentity;

TEST(SelSensorIdentity, RecoversLunZero)
{
    const auto identity = remapSensorIdentity(0x0020, 0x0025);
    EXPECT_EQ(identity.generator, 0x0020);
    EXPECT_EQ(identity.number, 0x25);
}

TEST(SelSensorIdentity, RecoversLunOneSensorZero)
{
    const auto identity = remapSensorIdentity(0x0020, 0x0100);
    EXPECT_EQ(identity.generator, 0x0120);
    EXPECT_EQ(identity.number, 0x00);
}

TEST(SelSensorIdentity, RecoversLunThreeWithNonzeroSensorNumber)
{
    const auto identity = remapSensorIdentity(0x0020, 0x0342);
    EXPECT_EQ(identity.generator, 0x0320);
    EXPECT_EQ(identity.number, 0x42);
}

TEST(SelSensorIdentity, ReplacesStaleLunAndPreservesOtherGeneratorBits)
{
    const auto identity = remapSensorIdentity(0xaeb0, 0x0142);
    EXPECT_EQ(identity.generator, 0xadb0);
    EXPECT_EQ(identity.number, 0x42);
}

TEST(SelSensorIdentity, CanMoveBackToLunZero)
{
    const auto identity = remapSensorIdentity(0x0320, 0x0025);
    EXPECT_EQ(identity.generator, 0x0020);
    EXPECT_EQ(identity.number, 0x25);
}

TEST(SelSensorIdentity, InvalidMappingPreservesGeneratorAndReturnsUnknown)
{
    const auto identity = remapSensorIdentity(0xaeb0, 0xffff);
    EXPECT_EQ(identity.generator, 0xaeb0);
    EXPECT_EQ(identity.number, 0xff);
}

TEST(SelSensorIdentity, SoftwareGeneratorCanRepresentLunZero)
{
    const auto identity = remapSensorIdentity(0xa5b1, 0x0025);
    EXPECT_EQ(identity.generator, 0xa5b1);
    EXPECT_EQ(identity.number, 0x25);
}

TEST(SelSensorIdentity, SoftwareGeneratorCannotRepresentNonzeroLun)
{
    for (const auto number : {0x0100, 0x0342})
    {
        const auto identity = remapSensorIdentity(0xa5b1, number);
        EXPECT_EQ(identity.generator, 0xa5b1);
        EXPECT_EQ(identity.number, 0xff);
    }
}
} // namespace

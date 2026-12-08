// SPDX-License-Identifier: Apache-2.0
// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES.
#pragma once

#include <cstdint>

namespace ipmi::sel
{
struct SensorIdentity
{
    uint16_t generator;
    uint8_t number;
};

constexpr SensorIdentity remapSensorIdentity(uint16_t generator,
                                             uint16_t mappedNumber)
{
    constexpr uint16_t invalidNumber = 0xffff;
    constexpr uint16_t lunMask = 0x0300;
    constexpr uint16_t softwareGeneratorMask = 0x0001;
    constexpr uint8_t unknownNumber = 0xff;

    if (mappedNumber == invalidNumber)
    {
        return {generator, unknownNumber};
    }
    const auto lun = mappedNumber & lunMask;
    if (generator & softwareGeneratorMask)
    {
        // Software generator IDs do not carry an IPMB LUN.
        if (lun != 0)
        {
            return {generator, unknownNumber};
        }
    }
    else
    {
        generator = (generator & ~lunMask) | lun;
    }
    return {generator, static_cast<uint8_t>(mappedNumber)};
}
} // namespace ipmi::sel

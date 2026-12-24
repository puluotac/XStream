#pragma once

namespace ct::s5
{
inline constexpr auto host = "10.30.90.151";
inline constexpr int port = 12321;
inline constexpr int table = 0;

struct Axis
{
    const char *name, *function, *model;
    int axis;
    const char *channel, *unit;
    double pulsePerUnit, defaultStep, softMin, softMax;
    int startPps, topPps, rampTicks;
    bool calibrated;
};

// BL13HB S5 five-axis commissioning snapshot. RTB0 values were read from
// ARIES on 2026-12-24 and are kept as the controller-owned motion profile.
inline constexpr Axis axes[] = {
    {"V", "Arc tilt", "Model / ID unknown", 5, "CH3_1", "deg", 1.0 / 0.00060, 0.1, -5, 5, 1333, 3333, 50, true},
    {"U", "Arc tilt", "Model / ID unknown", 4, "CH2_2", "deg", 1.0 / 0.00071, 0.1, -5, 5, 1133, 2833, 50, true},
    {"Y", "Horizontal translation", "XA16F_L2201 / 6211 0232", 6, "CH3_2", "um", 1.0 / 5.0, 100, -150000, 150000, 100, 600, 100, true},
    {"Z", "Lift stage", "ZA16A-32F01 / 6105 0484", 17, "CH9-1", "um", 1.0 / 0.1, 100, -25000, 25000, 1600, 5000, 50, true},
    // caget reports 0.00008 deg/step. The EPICS motor display rounds this to
    // 0.0001, which caused the previous 10000 step/deg conversion to undershoot.
    {"R", "Rotation", "RA16A-WH01 / 6511 2506", 18, "CH9_2", "deg", 1.0 / 0.00008, 0.1, -361, 361, 25000, 125000, 50, true}
};

inline constexpr const Axis* find(int number)
{
    for (const auto& axis : axes)
        if (number == axis.axis) return &axis;
    return nullptr;
}
}

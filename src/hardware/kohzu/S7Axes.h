#pragma once

namespace ct::s7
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

// BL13HB cabinet 1. RTB0 values are the commissioning snapshot. The
// Controller RTB0 values are distinct from the four-decimal EPICS MRES.
inline constexpr Axis axes[] = {
    {"X90","Sample trim","XA04A-R102 / 6208 1150",22,"CH11-2","um",2,1,-5000,5000,800,4000,10,true},
    {"X0", "Sample trim","XA04A-R102 / 6208 1149",21,"CH11-1","um",2,1,-5000,5000,800,4000,10,true},
    {"R", "CT rotation","SRM-052 (?) / 2308-0543",9,"CH5_1","deg",400,1,-361,361,800,4000,50,true},
    {"U", "Tilt / collimator adjustment","SA10A-RB01 (tentative) / ID unknown",7,"CH4_1","deg",1250,1,-1,1,476,952,10,true},
    {"V", "Tilt / collimator adjustment","SA10A-RB01 / 6001 1371",8,"CH4_2","deg",1/.0007,.5,-1,1,597,1194,10,true},
    {"Z", "Sample height","KAR-27 / 1212222",19,"CH10_1","um",10,1200,-25000,25000,1600,8000,10,true},
    {"Y", "Sample translation","Model and ID unknown",20,"CH10_2","um",.2,10000,-150000,150000,40,200,10,true}
};

inline constexpr const Axis* find(int number)
{
    for (const auto& axis : axes)
        if (number == axis.axis) return &axis;
    return nullptr;
}
}

// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2016-2023 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2016-08-26

#ifndef _sawRobotIO1394ForwardDeclarations_h
#define _sawRobotIO1394ForwardDeclarations_h

#include <chrono>
#include <cisstCommon/cmnUnits.h>

class AmpIO;
class BasePort;

namespace sawRobotIO1394 {

    class mtsRobot1394;
    class mtsDigitalInput1394;
    class mtsDigitalOutput1394;
    class mtsDallasChip1394;

    using namespace std::chrono_literals;

    const std::chrono::steady_clock::duration WatchdogTimeout = 30ms;

    const std::chrono::steady_clock::duration MaximumTimeForMVGood = 200ms;
    const std::chrono::steady_clock::duration MaximumTimeToPower = 3s;

    const std::chrono::steady_clock::duration TimeBetweenPotentiometerMissingErrors = 5s;

    const double TimingMaxRatio = 2.0;
    const std::chrono::steady_clock::duration TimeBetweenTimingWarnings = 120s;

    //! Temperature thresholds
    const double TemperatureWarningThreshold = 60.0;
    const double TemperatureErrorThreshold = 65.0;
    const std::chrono::steady_clock::duration TimeBetweenTemperatureWarnings = 120s;

} // namespace sawRobotIO1394

#endif // _sawRobotIO1394ForwardDeclarations_h

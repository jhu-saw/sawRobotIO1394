// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2014-2025 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2014-11-06

#ifndef _mtsDigitalOutput1394_h
#define _mtsDigitalOutput1394_h

#include <cisstCommon/cmnLog.h>
#include <cisstParameterTypes/prmEventButton.h>
#include <sawRobotIO1394/osaConfiguration1394.h>

#include <sawRobotIO1394/sawRobotIO1394ForwardDeclarations.h> 

// Always include last
#include <sawRobotIO1394/sawRobotIO1394Export.h>

namespace sawRobotIO1394 {

    class mtsDigitalOutput1394Data;

    class CISST_EXPORT mtsDigitalOutput1394 {
    public:
        inline const std::shared_ptr<spdlog::logger> & Logger(void) const {
            return m_logger;
        }

        explicit mtsDigitalOutput1394(std::shared_ptr<spdlog::logger> logger);
        ~mtsDigitalOutput1394();

        void SetupStateTable(mtsStateTable & stateTable);
        void SetupProvidedInterface(mtsInterfaceProvided * interfaceProvided, mtsStateTable & stateTable);

        /*! Check state and trigger events as needed. */
        void CheckState(void);

        void Configure(const osaDigitalOutput1394Configuration & config);
        void SetBoard(AmpIO * board);

        void PollState(void);

        const osaDigitalOutput1394Configuration & Configuration(void) const;
        const std::string & Name(void) const;
        const bool & Value(void) const;
        void SetValue(const bool & newValue);
        void SetPWMDutyCycle(const double & dutyCycle);


    protected:
        std::shared_ptr<spdlog::logger> m_logger;
    // mtsFunctionWrite m_button;    // The event function for button, will return prmEventButton
        AmpIO * m_board;             // Board Assignment
        mtsDigitalOutput1394Data * m_data; // Internal data using AmpIO types
        osaDigitalOutput1394Configuration m_configuration;
        // State data
        bool m_value;                // Current read value
    };

} // namespace sawRobotIO1394

#endif // _mtsDigitalOutput1394_h

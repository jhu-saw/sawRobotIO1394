// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2011-2025 Johns Hopkins University

// Authors: Zihan Chen, Peter Kazanzides, Jonathan Bohren
// Created on: 2011-06-10

#ifndef _mtsDigitalInput1394_h
#define _mtsDigitalInput1394_h

#include <cisstCommon/cmnLog.h>
#include <cisstMultiTask/mtsFunctionWrite.h>
#include <cisstParameterTypes/prmEventButton.h>
#include <sawRobotIO1394/osaConfiguration1394.h>

#include <sawRobotIO1394/sawRobotIO1394ForwardDeclarations.h>

// Always include last
#include <sawRobotIO1394/sawRobotIO1394Export.h>

namespace sawRobotIO1394 {

    class mtsDigitalInput1394Data;

    class CISST_EXPORT mtsDigitalInput1394 {
    public:
        inline const std::shared_ptr<spdlog::logger> & Logger(void) const {
            return m_logger;
        }

        explicit mtsDigitalInput1394(std::shared_ptr<spdlog::logger> logger);
        ~mtsDigitalInput1394();

        void SetupStateTable(mtsStateTable & stateTable);
        void SetupProvidedInterface(mtsInterfaceProvided * interfaceProvided, mtsStateTable & stateTable);

        /*! Check state and trigger events as needed. */
        void CheckState(void);

        void Configure(const osaDigitalInput1394Configuration & config);
        void SetBoard(AmpIO * board);

        void PollState(void);

        const osaDigitalInput1394Configuration & Configuration(void) const;

        const std::string & Name(void) const;
        const bool & Value(void) const;
        const bool & PreviousValue(void) const;

    protected:
        std::shared_ptr<spdlog::logger> m_logger;
        mtsFunctionWrite m_button;    // The event function for button, will return prmEventButton
        AmpIO * m_board = nullptr;   // Board Assignment
        mtsDigitalInput1394Data * m_data = nullptr; // Internal data using AmpIO types
        osaDigitalInput1394Configuration m_configuration;

        // State data
        bool m_first_run = true;
        bool m_value;                     // Current read value
        bool m_transition_value;          // For debouncing
        bool m_previous_value = false;    // Saved value from the previous read
        double m_debounce_counter = -1.0; // time in seconds with constant value
        mtsStateTable * m_state_table = nullptr;

        struct {
            prmEventButton pressed;
            prmEventButton released;
            prmEventButton clicked;
        } m_event_payloads;
    };

} // namespace sawRobotIO1394

#endif // _mtsDigitalInput1394_h

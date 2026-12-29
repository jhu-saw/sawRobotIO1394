// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2019-2022 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2019-05-23

#ifndef _mtsDallasChip1394_h
#define _mtsDallasChip1394_h

#include <cisstCommon/cmnLog.h>
#include <cisstMultiTask/mtsForwardDeclarations.h>
#include <cisstMultiTask/mtsFunctionWrite.h>
#include <cisstParameterTypes/prmEventButton.h>
#include <sawRobotIO1394/osaConfiguration1394.h>

#include <sawRobotIO1394/sawRobotIO1394ForwardDeclarations.h>

// Always include last
#include <sawRobotIO1394/sawRobotIO1394Export.h>

namespace sawRobotIO1394 {

    class CISST_EXPORT mtsDallasChip1394 {
    public:
        inline const std::shared_ptr<spdlog::logger> & Logger(void) const {
            return m_logger;
        }

        explicit mtsDallasChip1394(std::shared_ptr<spdlog::logger> logger);
        ~mtsDallasChip1394();

        const std::string ToolTypeUndefined = "UNDEFINED";
        const std::string ToolTypeError = "ERROR";

        void SetupStateTable(mtsStateTable & stateTable);
        void SetupProvidedInterface(mtsInterfaceProvided * interfaceProvided, mtsStateTable & stateTable);

        /*! Check state and trigger events as needed. */
        void CheckState(void);

        void Configure(const osaDallasChip1394Configuration & config);
        void SetBoard(AmpIO * board);

        void PollState(void);

        const osaDallasChip1394Configuration & Configuration(void) const;
        const std::string & Name(void) const;
        const std::string & ToolType(void) const;
        void TriggerRead(void);


    protected:
        std::shared_ptr<spdlog::logger> m_logger;
        void TriggerToolTypeEvent(const unsigned int & model,
                                  const unsigned int & version,
                                  const std::string & name);
        mtsInterfaceProvided * m_interface = nullptr;
        mtsFunctionWrite m_tool_type_event;
        AmpIO * m_board = nullptr;
        osaDallasChip1394Configuration m_configuration;
        std::string m_name;
        std::string m_tool_type = ToolTypeUndefined;
        bool m_waiting = false;
    };

} // namespace sawRobotIO1394

#endif // _mtsDallasChip1394_h

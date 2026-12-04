// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2022-2025 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2022-10-12

#ifndef _mts_ros_crtk_robot_io_bridge_h
#define _mts_ros_crtk_robot_io_bridge_h

#include <cisstMultiTask/mtsComponent.h>
#include <cisst_ros_crtk/mts_ros_crtk_bridge_provided.h>

class CISST_EXPORT mts_ros_crtk_robot_io_bridge: public mtsComponent
{
    CMN_DECLARE_SERVICES(CMN_NO_DYNAMIC_CREATION, CMN_LOG_ALLOW_DEFAULT);

public:
    mts_ros_crtk_robot_io_bridge(const std::string & name,
                                 cisst_ral::node_ptr_t node_handle,
                                 const std::string & ros_prefix,
                                 const double & ros_period
                                 = cisst_ros_crtk::bridge_provided_default_publish_period,
                                 const double & tf_period
                                 = cisst_ros_crtk::bridge_provided_default_tf_period,
                                 const bool read_write
                                 = true,
                                 const bool perform_spin
                                 = true);

    inline ~mts_ros_crtk_robot_io_bridge(void) {}

    void Configure(const std::string & filename = "") override;
    void Startup(void) override;

protected:
    void bridge_all(void);
    bool already_bridged = false;
    mtsInterfaceRequired * m_configuration_interface;
    std::string m_io_component_name;
    std::string m_ros_prefix;
    mts_ros_crtk_bridge_provided * m_bridge = nullptr;
    double m_ros_period, m_tf_period;
    bool m_read_write;
    mtsROSBridge * m_pub_bridge_extra;
    mtsDelayedConnections m_connections;

    struct ConfigStruct {
        mtsFunctionRead GetRobotNames;
        mtsFunctionRead GetDigitalInputNames;
        mtsFunctionRead GetName;
    } m_configuration;

};

CMN_DECLARE_SERVICES_INSTANTIATION(mts_ros_crtk_robot_io_bridge);

#endif // _mts_ros_crtk_robot_io_bridge_h

// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2013-2022 Johns Hopkins University

// Authors: Kwang Young Lee
// Created on: 2013-04-11

#ifndef _mtsRobotIO1394QtManager_h
#define _mtsRobotIO1394QtManager_h

#include <cisstMultiTask/mtsComponent.h>
#include <cisstParameterTypes/prmEventButtonQtWidget.h>
#include <sawRobotIO1394/mtsRobotIO1394.h>

#include <QtCore>
#include <QtGui>

#include <sawRobotIO1394/mtsRobot1394QtWidget.h>
#include <sawRobotIO1394/sawRobotIO1394ExportQt.h>

class CISST_EXPORT mtsRobotIO1394QtWidgetFactory: public mtsComponent
{
    CMN_DECLARE_SERVICES(CMN_DYNAMIC_CREATION_ONEARG, CMN_LOG_ALLOW_DEFAULT);

public:
    mtsRobotIO1394QtWidgetFactory(const std::string & name);
    inline ~mtsRobotIO1394QtWidgetFactory(void) {}

    void Configure(const std::string & filename = "") override;
    void Startup(void) override;

    typedef std::map<std::string, mtsRobot1394QtWidget *> WidgetListType;
    const WidgetListType & Widgets(void) const;

    inline prmEventButtonQtWidgetComponent * ButtonsWidget(void) {
        return mButtonsWidget;
    }

protected:
    WidgetListType mWidgets;
    prmEventButtonQtWidgetComponent * mButtonsWidget;

    void BuildWidgets(void);
    bool BuildWidgetsCalled;
    mtsInterfaceRequired * RobotConfigureInterface;
    std::string NameOfRobotIO1394;
    std::vector<std::string> RobotNames;
    std::vector<std::string> DigitalInputNames;

    size_t NumberOfRobots;
    size_t NumberOfDigitalInputs;

    Eigen::ArrayXi NumberOfActuatorsPerRobot;
    Eigen::ArrayXi NumberOfBrakesPerRobot;
    Eigen::ArrayXi NumberOfSUJSiJointsPerRobot;

    struct ConfigStruct {
        mtsFunctionRead GetNumberOfRobots;
        mtsFunctionRead GetNumberOfDigitalInputs;

        mtsFunctionRead GetRobotNames;
        mtsFunctionRead GetNumbersOfActuators;
        mtsFunctionRead GetNumbersOfBrakes;
        mtsFunctionRead GetNumbersOfSUJSiJoints;

        mtsFunctionRead GetDigitalInputNames;
        mtsFunctionRead GetName;
    } Configuration;

};

CMN_DECLARE_SERVICES_INSTANTIATION(mtsRobotIO1394QtWidgetFactory);

#endif // _mtsRobotIO1394QtManager_h

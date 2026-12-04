// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2013 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2013-03-01

#include <cppunit/TestCase.h>
#include <cppunit/extensions/HelperMacros.h>
#include <sawRobotIO1394/mtsRobotIO1394.h>
#include <cisstVector/vctDynamicVectorTypes.h>
#include <cisstCommon/cmnPath.h>


const double MINIMUM_THRESHOLD_DOUBLE = 0.000001;
const long MINIMUM_THRESHOLD_LONG = 0.00001;


class mtsRobotIO1394Test : public CppUnit::TestFixture
{
protected:
    cmnPath cmn_path;

    CPPUNIT_TEST_SUITE(mtsRobotIO1394Test);
    {
        CPPUNIT_TEST(TestCreate);
    }
    CPPUNIT_TEST_SUITE_END();

public:

    void setUp(void) {
        cmn_path.AddRelativeToCisstShare("/sawRobotIO1394");
    }

    void tearDown(void) {
    }

    /*! Test constructor */
    void TestCreate(void);
};

CPPUNIT_TEST_SUITE_REGISTRATION(mtsRobotIO1394Test);

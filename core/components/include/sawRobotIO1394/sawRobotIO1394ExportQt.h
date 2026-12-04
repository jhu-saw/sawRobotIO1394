// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2015 Johns Hopkins University

// check if this module is build as a DLL
#ifdef sawRobotIO1394Qt_EXPORTS
#define CISST_THIS_LIBRARY_AS_DLL
#endif

// include common defines
#include <cisstCommon/cmnExportMacros.h>

// avoid impact on other modules
#undef CISST_THIS_LIBRARY_AS_DLL

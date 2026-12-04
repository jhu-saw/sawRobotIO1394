# SPDX-License-Identifier: MIT OR LicenseRef-CISST
# Copyright (c) 2013-2026 Johns Hopkins University

# find cisst and make sure the required libraries have been compiled
find_package (cisst 1.5 REQUIRED COMPONENTS cisstCommon)

set (FILES_TO_COPY saw-robot-io.schema.json saw-robot-io-suj-si.schema.json)

install (FILES ${FILES_TO_COPY}
         DESTINATION share/sawRobotIO1394)

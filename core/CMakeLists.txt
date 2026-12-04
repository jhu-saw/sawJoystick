# SPDX-License-Identifier: MIT OR LicenseRef-CISST
# Copyright (c) 2021-2026 Johns Hopkins University

cmake_minimum_required (VERSION 3.16)
project (sawJoystickCore VERSION 1.2.0)

find_package (cisst 1.5 REQUIRED)
cisst_cpack_settings (
  VENDOR "JHU"
  MAINTAINER "anton.deguet@jhu.edu")

add_subdirectory (components)

set (sawJoystick_DIR "${sawJoystickCore_BINARY_DIR}/components")
add_subdirectory (examples)
add_subdirectory (share)

include (CPack)
cpack_add_component (sawJoystick)
cpack_add_component (sawJoystick-dev
                     DEPENDS sawJoystick)
cpack_add_component (sawJoystick-Examples
                     DEPENDS sawJoystick)
cpack_add_component (sawJoystick-Share
                     DEPENDS sawJoystick)

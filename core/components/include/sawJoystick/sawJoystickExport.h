// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2021 Johns Hopkins University

// Authors: Anton Deguet, Ali Uneri
// Created on: 2020-01-06

// check if this module is build as a DLL
#ifdef sawJoystick_EXPORTS
#define CISST_THIS_LIBRARY_AS_DLL
#endif

// include common defines
#include <cisstCommon/cmnExportMacros.h>

// avoid impact on other modules
#undef CISST_THIS_LIBRARY_AS_DLL

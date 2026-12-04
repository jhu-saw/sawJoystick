// SPDX-License-Identifier: MIT OR LicenseRef-CISST
// Copyright (c) 2021 Johns Hopkins University

// Authors: Anton Deguet
// Created on: 2021-01-06

#ifndef _mtsJoystick_h
#define _mtsJoystick_h

#include <cisstCommon/cmnPath.h>

#include <cisstMultiTask/mtsTaskContinuous.h>
#include <cisstParameterTypes/prmInputData.h>

#include <sawJoystick/sawJoystickConfig.h>
#include <sawJoystick/sawJoystickExport.h>  // always include last

struct mtsJoystickInternals;
class prmInputDataConverter;

class CISST_EXPORT mtsJoystick : public mtsTaskContinuous
{
    CMN_DECLARE_SERVICES(CMN_DYNAMIC_CREATION_ONEARG, CMN_LOG_ALLOW_DEFAULT);

 protected:


 public:
    mtsJoystick(const std::string & componentName);
    mtsJoystick(const mtsTaskContinuousConstructorArg & arg);
    ~mtsJoystick(void);

    void SetDevice(const std::string & device);

    /*! Configure the joystick using a JSON file. */
    void Configure(const std::string & filename = "");
    inline void Startup(void);
    void Run(void);
    void Cleanup(void);

    inline prmInputDataConverter * Converter(void) {
        return mConverter;
    }
    
 protected:
    void Init(void);
    void OpenDevice(void);
    void CloseDevice(void);

    std::string mDeviceName;
    mtsInterfaceProvided * mControllerInterface;

    prmInputData mInputData;
    mtsFunctionWrite InputDataEvent;

    mtsJoystickInternals * mInternals;
    prmInputDataConverter * mConverter;
};

CMN_DECLARE_SERVICES_INSTANTIATION(mtsJoystick);

#endif  // _mtsJoystick_h

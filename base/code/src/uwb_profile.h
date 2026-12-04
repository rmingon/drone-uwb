#pragma once

#include <DW1000NgConfiguration.hpp>
#include <DW1000NgConstants.hpp>

#define UWB_PROFILE_LONG_RANGE 1
#define UWB_PROFILE_FAST       0

#if UWB_PROFILE_LONG_RANGE == UWB_PROFILE_FAST
#error "pick exactly one UWB profile"
#endif

#if UWB_PROFILE_LONG_RANGE

#define UWB_PROFILE_NAME "long range"
#define UWB_PROFILE_KEY "lr"

static const device_configuration_t UWB_RADIO_CONFIG = {
    false,
    true,
    true,
    true,
    false,
    SFDMode::DECAWAVE_SFD,
    Channel::CHANNEL_5,
    DataRate::RATE_110KBPS,
    PulseFrequency::FREQ_64MHZ,
    PreambleLength::LEN_2048,
    PreambleCode::CODE_9
};

#define UWB_PREAMBLE_DETECTION_TIMEOUT 128

#define UWB_SFD_DETECTION_TIMEOUT 2049

#define UWB_RECEIVE_FRAME_TIMEOUT_US 25000

#else

#define UWB_PROFILE_NAME "fast"
#define UWB_PROFILE_KEY "fast"

static const device_configuration_t UWB_RADIO_CONFIG = {
    false,
    true,
    true,
    true,
    false,
    SFDMode::STANDARD_SFD,
    Channel::CHANNEL_5,
    DataRate::RATE_850KBPS,
    PulseFrequency::FREQ_16MHZ,
    PreambleLength::LEN_256,
    PreambleCode::CODE_3
};

#define UWB_PREAMBLE_DETECTION_TIMEOUT 64

#define UWB_SFD_DETECTION_TIMEOUT 273

#define UWB_RECEIVE_FRAME_TIMEOUT_US 5000

#endif

#define UWB_FINAL_MESSAGE_DELAY_US 3000

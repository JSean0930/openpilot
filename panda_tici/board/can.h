#pragma once

#define PANDA_CAN_CNT 3U

#include "opendbc/safety/can.h"

// opendbc and panda now use a hash of the header as version. here it's pinned, SConscript checks
// that the header didn't change. must match python/__init__.py
#define CAN_PACKET_VERSION 4

#define CANPACKET_HEAD_SIZE 6U

// bxCAN has no CAN FD
#define BXCAN_DATA_SIZE_MAX 8U

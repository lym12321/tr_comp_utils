#pragma once

#include "bsp/usb.h"

#ifndef LOG_DISK_LABEL
#define LOG_DISK_LABEL "TROBOT"
#endif

#ifndef LOG_DISK_FILENAME
#define LOG_DISK_FILENAME "FLASH.LOG"
#endif

namespace logger {
    // Prepare once on maintenance boot before starting USB. The disk lives until reset.
    const bsp_usb_disk_t* prepare_log_disk();
}

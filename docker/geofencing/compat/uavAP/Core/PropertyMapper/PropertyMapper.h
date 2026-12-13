// Compatibility shim (replication): maps the 2019 include path to its current location.
#pragma once
#include <cpsCore/Configuration/PropertyMapper.hpp>
#include <cpsCore/Logging/CPSLogger.h>
#ifndef APLOG_DEBUG
#define APLOG_DEBUG CPSLOG_DEBUG
#endif

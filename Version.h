#pragma once

#define SPACECAL_VERSION_STRING "1.4-bd_-af-r7 + jb-lock"

// CI writes BuildId.h with the commit and run number.
#if __has_include("BuildId.h")
#include "BuildId.h"
#endif

#ifndef SPACECAL_BUILD_ID
#define SPACECAL_BUILD_ID "local build"
#endif

/*
 * SOEM OS abstraction types for RepRapFirmware. The functions are in EtherCatPort.cpp.
 */

#ifndef _osal_defs_
#define _osal_defs_

#include <time.h>				// struct timespec

#define EC_PRINT(...) do { } while (0)

#ifndef OSAL_PACKED
# define OSAL_PACKED_BEGIN
# define OSAL_PACKED __attribute__((__packed__))
# define OSAL_PACKED_END
#endif

#define ec_timet				struct timespec

#define OSAL_THREAD_HANDLE		void *
#define OSAL_THREAD_FUNC		void
#define OSAL_THREAD_FUNC_RT		void

#define osal_mutext				void *

#endif /* _osal_defs_ */

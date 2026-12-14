/*
 * SOEM build options for RepRapFirmware on the STM32H7. Upstream generates this file with CMake from ec_options.h.in.
 * The sizes are cut down to suit a microcontroller driving a handful of servo drives.
 */

#ifndef _ec_options_
#define _ec_options_

#define EC_BUFSIZE				(EC_MAXECATFRAME)	// standard frame buffer size in bytes
#define EC_MAXBUF				(4)					// number of frame buffers per channel
#define EC_MAXEEPBITMAP			(128)				// size of EEPROM bitmap cache
#define EC_MAXEEPBUF			(EC_MAXEEPBITMAP << 5)
#define EC_LOGGROUPOFFSET		(16)				// default group size in 2^x
#define EC_MAXELIST				(8)					// max. entries in EtherCAT error list
#define EC_MAXNAME				(40)
#define EC_MAXSLAVE				(10)				// max. number of slaves, plus one for the master
#define EC_MAXGROUP				(1)
#define EC_MAXIOSEGMENTS		(4)					// each segment is one frame of process data
#define EC_MAXMBX				(1486)				// max. mailbox size
#define EC_MBXPOOLSIZE			(8)					// number of mailboxes in pool
#define EC_MAXEEPDO				(0x200)
#define EC_MAXSM				(8)
#define EC_MAXFMMU				(4)
#define EC_MAXLEN_ADAPTERNAME	(8)
#define EC_MAX_MAPT				(1)					// map the slaves one at a time, without extra threads
#define EC_MAXODLIST			(16)
#define EC_MAXOELIST			(16)
#define EC_SOE_MAXNAME			(60)
#define EC_SOE_MAXMAPPING		(64)

// Timeouts in microseconds, and retries
#define EC_TIMEOUTRET			(2000)				// for a transmitted frame to come back
#define EC_TIMEOUTRET3			(EC_TIMEOUTRET * 3)
#define EC_TIMEOUTSAFE			(20000)
#define EC_TIMEOUTEEP			(20000)
#define EC_TIMEOUTTXM			(20000)
#define EC_TIMEOUTRXM			(700000)
#define EC_TIMEOUTSTATE			(2000000)
#define EC_DEFAULTRETRIES		(3)

// Source addresses of EtherCAT frames. EtherCAT ignores them; SOEM uses them to tell the redundant paths apart.
#define EC_PRIMARY_MAC_ARRAY	{ 0x0101, 0x0101, 0x0101 }
#define EC_SECONDARY_MAC_ARRAY	{ 0x0404, 0x0404, 0x0404 }

#endif /* _ec_options_ */

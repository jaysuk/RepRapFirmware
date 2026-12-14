/*
 * EtherCAT master for CiA 402 servo drives in cyclic synchronous position mode.
 */

#ifndef SRC_HARDWARE_TGBTC_ETHERCAT_ETHERCAT_H_
#define SRC_HARDWARE_TGBTC_ETHERCAT_ETHERCAT_H_

#include <RepRapFirmware.h>

#if SUPPORT_ETHERCAT

class GCodeBuffer;

namespace EtherCat
{
	GCodeResult Configure(GCodeBuffer& gb, const StringRef& reply) THROWS(GCodeException);	// M7300
	void EmergencyStop() noexcept;															// disable all drives
}

#endif

#endif /* SRC_HARDWARE_TGBTC_ETHERCAT_ETHERCAT_H_ */

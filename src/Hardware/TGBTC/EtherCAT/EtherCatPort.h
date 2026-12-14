/*
 * Raw frame access to the on-chip Ethernet MAC for the EtherCAT master.
 */

#ifndef SRC_HARDWARE_TGBTC_ETHERCAT_ETHERCATPORT_H_
#define SRC_HARDWARE_TGBTC_ETHERCAT_ETHERCATPORT_H_

#include <RepRapFirmware.h>

#if SUPPORT_ETHERCAT

namespace EtherCatPort
{
	void Diagnostics(const StringRef& reply) noexcept;
}

#endif

#endif /* SRC_HARDWARE_TGBTC_ETHERCAT_ETHERCATPORT_H_ */

/*
 * STM32H7 Ethernet MAC interface for lwIP.
 * Provides the same functions as the Duet GmacInterface drivers, which is what ethernet_sam.cpp expects.
 */

#ifndef SRC_HARDWARE_TGBTC_ETHERNET_GMACINTERFACE_H_
#define SRC_HARDWARE_TGBTC_ETHERNET_GMACINTERFACE_H_

#include <Core.h>

extern "C" {
#include "lwip/err.h"
#include "lwip/ip_addr.h"
#include "lwip/netif.h"
#include "netif/etharp.h"
}

#include <General/StringRef.h>

enum gmac_status_t : uint8_t
{
	GMAC_OK = 0,
	GMAC_INVALID = 0xFF
};

err_t ethernetif_init(struct netif *netif) noexcept;		// called by LwIP to initialise the interface

void ethernetif_terminate() noexcept;						// called when we shut down

bool ethernetif_input(struct netif *netif) noexcept;		// checks for a new packet and returns true if one was processed

void ethernetif_hardware_init() noexcept;					// initialises the low-level hardware interface

bool ethernetif_establish_link() noexcept;					// attempts to establish link and returns true on success

bool ethernetif_link_established() noexcept;				// asks the PHY if the link is still up

void ethernetif_set_mac_address(const uint8_t macAddress[]) noexcept;

void ethernetif_diagnostics(const StringRef& reply) noexcept;

gmac_status_t ethernetif_GetPhyInitResult() noexcept;

#endif /* SRC_HARDWARE_TGBTC_ETHERNET_GMACINTERFACE_H_ */

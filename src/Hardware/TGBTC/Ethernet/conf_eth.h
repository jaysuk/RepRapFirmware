/*
 * Ethernet configuration for STM32H7 boards with an RMII PHY. Included by lwipopts.h.
 * The GMAC_ names match the Duet drivers because lwipopts.h uses them.
 */

#ifndef CONF_ETH_H_INCLUDED
#define CONF_ETH_H_INCLUDED

#include <stdint.h>				// lwipopts.h uses uint32_t and is compiled as C too

#define LWIP_NETIF_TX_SINGLE_PBUF	1

#define GMAC_RX_BUFFERS				8
#define GMAC_TX_BUFFERS				4
#define GMAC_FRAME_LENGTH_MAX		1536		// must be a multiple of the 32 byte cache line

#endif // CONF_ETH_H_INCLUDED

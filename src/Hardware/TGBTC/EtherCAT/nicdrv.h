/*
 * SOEM network driver interface for the STM32H7 Ethernet MAC. The functions are in EtherCatPort.cpp.
 * There is one port and no cable redundancy.
 */

#ifndef _nicdrvh_
#define _nicdrvh_

#ifdef __cplusplus
extern "C" {
#endif

// Only needed because SOEM's redundancy set-up function refers to it
typedef struct
{
	int unused;
} ecx_redportt;

typedef struct
{
	ec_bufT rxbuf[EC_MAXBUF];			// received datagrams, without the Ethernet header
	int rxbufstat[EC_MAXBUF];
	ec_bufT txbuf[EC_MAXBUF];			// complete frames ready to send
	int txbuflength[EC_MAXBUF];
	ec_bufT txbuf2;						// redundancy only
	int txbuflength2;
	uint8 lastidx;
	ecx_redportt *redport;
} ecx_portt;

extern const uint16 priMAC[3];
extern const uint16 secMAC[3];

void ec_setupheader(void *p);
int ecx_setupnic(ecx_portt *port, const char *ifname, int secondary);
int ecx_closenic(ecx_portt *port);
void ecx_setbufstat(ecx_portt *port, uint8 idx, int bufstat);
uint8 ecx_getindex(ecx_portt *port);
int ecx_outframe(ecx_portt *port, uint8 idx, int sock);
int ecx_outframe_red(ecx_portt *port, uint8 idx);
int ecx_waitinframe(ecx_portt *port, uint8 idx, int timeout);
int ecx_srconfirm(ecx_portt *port, uint8 idx, int timeout);

#ifdef __cplusplus
}
#endif

#endif /* _nicdrvh_ */

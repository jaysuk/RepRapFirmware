/*
 * STM32H7 Ethernet MAC driver for lwIP, using the ST HAL and an RMII PHY with the standard
 * IEEE 802.3 registers (the Nucleo-144 boards fit a LAN8742A).
 *
 * Memory use: CoreN2G requires everything used for DMA on the STM32H7 to be in uncached RAM. That region
 * is strongly ordered, so it must only be accessed aligned: frames are copied to and from it a word at a time.
 */

#include <Core.h>
#include "GmacInterface.h"
#include "conf_eth.h"

extern "C" {
#include "lwip/opt.h"
#include "lwip/sys.h"
#include "lwip/pbuf.h"
#include "lwip/stats.h"
#include "netif/etharp.h"
}

#include <RepRapFirmware.h>
#include <RTOSIface/RTOSIface.h>
#include <Platform/TaskPriorities.h>
#include <AppNotifyIndices.h>

extern Mutex lwipMutex;

static_assert(ETH_RX_DESC_CNT == GMAC_RX_BUFFERS, "Set ETH_RX_DESC_CNT to match GMAC_RX_BUFFERS");

constexpr uint32_t PhyAddress = 0;					// set by the strapping on the Nucleo boards
constexpr uint32_t PhyTimeout = 100;				// ms
constexpr uint32_t TxTimeout = 20;					// ms
constexpr uint32_t LinkPollInterval = 500;			// ms
constexpr uint16_t NetMtu = 1500;

// Standard PHY registers
constexpr uint32_t PhyBasicStatus = 1;
constexpr uint32_t PhyAdvertisement = 4;
constexpr uint32_t PhyPartnerAbility = 5;
constexpr uint32_t BmsrLinkUp = 1u << 2;
constexpr uint32_t BmsrAutoNegotiationComplete = 1u << 5;
constexpr uint32_t Ability10Full = 1u << 6;
constexpr uint32_t Ability100Half = 1u << 7;
constexpr uint32_t Ability100Full = 1u << 8;

static constexpr size_t EthernetTaskStackWords = 950;		// receiving runs the whole lwIP input path on this task
static Task<EthernetTaskStackWords> ethernetTask;

static ETH_HandleTypeDef heth;

static ETH_DMADescTypeDef rxDescriptors[ETH_RX_DESC_CNT] __attribute__((section(".ram_nocache"), aligned(32)));
static ETH_DMADescTypeDef txDescriptors[ETH_TX_DESC_CNT] __attribute__((section(".ram_nocache"), aligned(32)));

static uint8_t rxBuffers[GMAC_RX_BUFFERS][GMAC_FRAME_LENGTH_MAX] __attribute__((section(".ram_nocache"), aligned(32)));
static bool rxBufferInUse[GMAC_RX_BUFFERS];
// Transmission is blocking, so one buffer is enough
static uint8_t txBuffer[GMAC_FRAME_LENGTH_MAX] __attribute__((section(".ram_nocache"), aligned(32)));
// Copy in normal RAM of the frame being sent or received, where lwIP may access it unaligned
alignas(4) static uint8_t stagingBuffer[GMAC_FRAME_LENGTH_MAX];

static uint8_t ourMacAddress[6] = { 0xBE, 0xEF, 0xDE, 0xAD, 0xFE, 0xED };
static struct netif *ethernetNetif = nullptr;
static gmac_status_t initResult = GMAC_OK;
static bool macStarted = false;
static bool linkIsUp = false;
static bool linkIs100M = false, linkIsFullDuplex = false;
static uint32_t lastLinkPoll = 0;

// Error counters, reported and cleared by M122
static unsigned int rxDroppedCount = 0;
static unsigned int txErrorCount = 0;
static volatile unsigned int dmaErrorCount = 0;

// Copy a frame between normal and uncached RAM. Both buffers are word aligned and a multiple of 4 bytes long.
static void CopyWords(void *dst, const void *src, size_t length) noexcept
{
	volatile uint32_t *d = static_cast<uint32_t *>(dst);
	const volatile uint32_t *s = static_cast<const uint32_t *>(src);
	for (size_t words = (length + 3)/4; words != 0; --words)
	{
		*d++ = *s++;
	}
}

// Called by the HAL from HAL_ETH_Init to set up the clocks and pins
extern "C" void HAL_ETH_MspInit(ETH_HandleTypeDef *h)
{
	UNUSED(h);
	__HAL_RCC_ETH1MAC_CLK_ENABLE();
	__HAL_RCC_ETH1TX_CLK_ENABLE();
	__HAL_RCC_ETH1RX_CLK_ENABLE();

	for (Pin p : EthernetRmiiPins)
	{
		GPIO_TypeDef *const port = set_GPIO_Port_Clock(STM_PORT(p));
		GPIO_InitTypeDef init = {};
		init.Pin = 1u << STM_PIN(p);
		init.Mode = GPIO_MODE_AF_PP;
		init.Pull = GPIO_NOPULL;
		init.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
		init.Alternate = GPIO_AF11_ETH;
		HAL_GPIO_Init(port, &init);
	}

	NVIC_SetPriority(ETH_IRQn, NvicPriorityEthernet);
}

extern "C" void ETH_IRQHandler()
{
	HAL_ETH_IRQHandler(&heth);
}

extern "C" void HAL_ETH_RxCpltCallback(ETH_HandleTypeDef *h)
{
	UNUSED(h);
	ethernetTask.GiveFromISR(NotifyIndices::EthernetHardware);
}

extern "C" void HAL_ETH_ErrorCallback(ETH_HandleTypeDef *h)
{
	UNUSED(h);
	++dmaErrorCount;
	ethernetTask.GiveFromISR(NotifyIndices::EthernetHardware);
}

// Called by the HAL when it needs a buffer for a receive descriptor
extern "C" void HAL_ETH_RxAllocateCallback(uint8_t **buff)
{
	for (size_t i = 0; i < GMAC_RX_BUFFERS; ++i)
	{
		if (!rxBufferInUse[i])
		{
			rxBufferInUse[i] = true;
			*buff = rxBuffers[i];
			return;
		}
	}
	*buff = nullptr;
}

// Called by the HAL for each buffer of a received frame. We copy it into a pbuf and release the buffer at once.
extern "C" void HAL_ETH_RxLinkCallback(void **pStart, void **pEnd, uint8_t *buff, uint16_t length)
{
	UNUSED(pEnd);
	pbuf *const p = pbuf_alloc(PBUF_RAW, length, PBUF_POOL);
	if (p == nullptr)
	{
		++rxDroppedCount;
	}
	else
	{
		CopyWords(stagingBuffer, buff, length);		// the HAL callbacks run in the Ethernet task, which holds lwipMutex
		(void)pbuf_take(p, stagingBuffer, length);
		if (*pStart == nullptr)
		{
			*pStart = p;
		}
		else
		{
			pbuf_cat(static_cast<pbuf *>(*pStart), p);
		}
	}

	rxBufferInUse[(buff - &rxBuffers[0][0])/GMAC_FRAME_LENGTH_MAX] = false;
}

// Send a frame. LwIP calls this with lwipMutex held.
static err_t LowLevelOutput(struct netif *netif, struct pbuf *p) noexcept
{
	UNUSED(netif);
	if (!macStarted)
	{
		return ERR_CONN;
	}
	if (p->tot_len > sizeof(txBuffer))
	{
		++txErrorCount;
		return ERR_BUF;
	}

	const uint16_t length = pbuf_copy_partial(p, stagingBuffer, p->tot_len, 0);
	CopyWords(txBuffer, stagingBuffer, length);
	__DSB();

	ETH_BufferTypeDef buffer = {};
	buffer.buffer = txBuffer;
	buffer.len = length;

	ETH_TxPacketConfigTypeDef config = {};
	config.Attributes = ETH_TX_PACKETS_FEATURES_CRCPAD;
	config.CRCPadCtrl = ETH_CRC_PAD_INSERT;			// lwIP has already filled in the IP, UDP and TCP checksums
	config.Length = length;
	config.TxBuffer = &buffer;

	if (HAL_ETH_Transmit(&heth, &config, TxTimeout) != HAL_OK)
	{
		++txErrorCount;
		LINK_STATS_INC(link.err);
		return ERR_IF;
	}

	LINK_STATS_INC(link.xmit);
	return ERR_OK;
}

// Pass one received frame to LwIP. Returns false if there was none. Call with lwipMutex held.
bool ethernetif_input(struct netif *netif) noexcept
{
	if (!macStarted)
	{
		return false;
	}

	void *frame = nullptr;
	if (HAL_ETH_ReadData(&heth, &frame) != HAL_OK)
	{
		return false;
	}

	pbuf *const p = static_cast<pbuf *>(frame);
	if (p != nullptr)
	{
		LINK_STATS_INC(link.recv);
		if (netif->input(p, netif) != ERR_OK)
		{
			pbuf_free(p);
		}
	}
	return true;
}

extern "C" [[noreturn]] void EthernetTaskFunction(void *) noexcept
{
	for (;;)
	{
		{
			MutexLocker lock(lwipMutex);
			while (ethernetif_input(ethernetNetif)) { }
		}
		TaskBase::TakeIndexed(NotifyIndices::EthernetHardware, 100);
	}
}

// Set up the MAC and PHY. The PHY supplies the RMII reference clock, so this fails if the PHY is not running.
void ethernetif_hardware_init() noexcept
{
	heth.Instance = ETH;
	heth.Init.MACAddr = ourMacAddress;
	heth.Init.MediaInterface = HAL_ETH_RMII_MODE;
	heth.Init.TxDesc = txDescriptors;
	heth.Init.RxDesc = rxDescriptors;
	heth.Init.RxBuffLen = GMAC_FRAME_LENGTH_MAX;

	if (HAL_ETH_Init(&heth) != HAL_OK)
	{
		initResult = GMAC_INVALID;
		return;
	}

	// Receive all multicast frames, which mDNS and multicast discovery need
	ETH_MACFilterConfigTypeDef filter = {};
	if (HAL_ETH_GetMACFilterConfig(&heth, &filter) == HAL_OK)
	{
		filter.PassAllMulticast = ENABLE;
		(void)HAL_ETH_SetMACFilterConfig(&heth, &filter);
	}

	initResult = GMAC_OK;
}

err_t ethernetif_init(struct netif *netif) noexcept
{
	LWIP_ASSERT("netif != NULL", (netif != nullptr));

	ethernetNetif = netif;
	netif->name[0] = 'e';
	netif->name[1] = 'n';
	netif->hwaddr_len = sizeof(ourMacAddress);
	memcpy(netif->hwaddr, ourMacAddress, sizeof(ourMacAddress));
	netif->mtu = NetMtu;
	netif->flags |= NETIF_FLAG_BROADCAST | NETIF_FLAG_ETHARP | NETIF_FLAG_IGMP;
	netif->output = etharp_output;
	netif->linkoutput = LowLevelOutput;

	if (initResult == GMAC_OK)
	{
		ethernetTask.Create(EthernetTaskFunction, "ETHERNET", nullptr, TaskPriority::EthernetPriority);
		NVIC_ClearPendingIRQ(ETH_IRQn);
		NVIC_EnableIRQ(ETH_IRQn);
	}
	return ERR_OK;
}

static bool ReadPhy(uint32_t reg, uint32_t& value) noexcept
{
	return HAL_ETH_ReadPHYRegister(&heth, PhyAddress, reg, &value) == HAL_OK;
}

static void StopMac() noexcept
{
	if (macStarted)
	{
		(void)HAL_ETH_Stop_IT(&heth);
		macStarted = false;
	}
}

// Once auto-negotiation has finished, set the MAC to match the PHY and start it
bool ethernetif_establish_link() noexcept
{
	if (initResult != GMAC_OK || millis() - lastLinkPoll < LinkPollInterval)
	{
		return false;
	}
	lastLinkPoll = millis();

	uint32_t status, ours, theirs;
	if (!ReadPhy(PhyBasicStatus, status) || (status & (BmsrLinkUp | BmsrAutoNegotiationComplete)) != (BmsrLinkUp | BmsrAutoNegotiationComplete))
	{
		return false;
	}
	if (!ReadPhy(PhyAdvertisement, ours) || !ReadPhy(PhyPartnerAbility, theirs))
	{
		return false;
	}

	const uint32_t common = ours & theirs;
	linkIs100M = (common & (Ability100Full | Ability100Half)) != 0;
	linkIsFullDuplex = (common & Ability100Full) != 0 || (!linkIs100M && (common & Ability10Full) != 0);

	StopMac();										// the MAC configuration can only be changed while stopped
	ETH_MACConfigTypeDef config = {};
	if (HAL_ETH_GetMACConfig(&heth, &config) != HAL_OK)
	{
		return false;
	}
	config.Speed = (linkIs100M) ? ETH_SPEED_100M : ETH_SPEED_10M;
	config.DuplexMode = (linkIsFullDuplex) ? ETH_FULLDUPLEX_MODE : ETH_HALFDUPLEX_MODE;
	if (HAL_ETH_SetMACConfig(&heth, &config) != HAL_OK || HAL_ETH_Start_IT(&heth) != HAL_OK)
	{
		return false;
	}

	macStarted = true;
	linkIsUp = true;
	return true;
}

bool ethernetif_link_established() noexcept
{
	if (millis() - lastLinkPoll >= LinkPollInterval)
	{
		lastLinkPoll = millis();
		uint32_t status;
		linkIsUp = ReadPhy(PhyBasicStatus, status) && (status & BmsrLinkUp) != 0;
	}
	return linkIsUp;
}

void ethernetif_set_mac_address(const uint8_t macAddress[]) noexcept
{
	// Must be called before ethernetif_hardware_init()
	memcpy(ourMacAddress, macAddress, sizeof(ourMacAddress));
}

gmac_status_t ethernetif_GetPhyInitResult() noexcept
{
	return initResult;
}

void ethernetif_terminate() noexcept
{
	NVIC_DisableIRQ(ETH_IRQn);
	StopMac();
	ethernetTask.TerminateAndUnlink();
}

extern "C" uint32_t sys_now() noexcept
{
	return millis();
}

void ethernetif_diagnostics(const StringRef& reply) noexcept
{
	if (linkIsUp)
	{
		reply.lcatf("Link %dMbps %s duplex", (linkIs100M) ? 100 : 10, (linkIsFullDuplex) ? "full" : "half");
	}
	else
	{
		reply.lcatf("Link down");
	}
	reply.lcatf("Error counts: %u %u %u\nSocket states:", rxDroppedCount, txErrorCount, dmaErrorCount);
	rxDroppedCount = txErrorCount = 0;
	dmaErrorCount = 0;
}

// End

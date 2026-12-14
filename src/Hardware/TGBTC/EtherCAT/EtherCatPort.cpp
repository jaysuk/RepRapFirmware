/*
 * SOEM port for the STM32H7: network driver (nicdrv), OS layer (osal) and byte order (oshw).
 *
 * The MAC is polled, not interrupt driven: a frame is back within tens of microseconds, so the caller waits for it.
 * As in the lwIP driver, everything used for DMA is in uncached RAM, which must only be accessed aligned.
 */

#include "EtherCatPort.h"

#if SUPPORT_ETHERCAT

#include <RTOSIface/RTOSIface.h>
#include <General/SafeVsnprintf.h>
#include <cstdarg>
#include <cstdio>
#include <Movement/StepTimer.h>

#include "soem/soem.h"
#include "oshw.h"

namespace
{
	constexpr size_t FrameBufferLength = 1536;				// must be a multiple of the 32 byte cache line
	constexpr size_t NumRxBuffers = 8;

	constexpr uint32_t PhyAddress = 0;						// set by the strapping on the Nucleo boards
	constexpr uint32_t LinkTimeout = 5000;					// ms, to allow for auto-negotiation
	constexpr uint32_t TxTimeout = 2;						// ms

	// Standard PHY registers
	constexpr uint32_t PhyBasicStatus = 1;
	constexpr uint32_t BmsrLinkUp = 1u << 2;
	constexpr uint32_t BmsrAutoNegotiationComplete = 1u << 5;

	ETH_HandleTypeDef heth;

	ETH_DMADescTypeDef rxDescriptors[ETH_RX_DESC_CNT] __attribute__((section(".ram_nocache"), aligned(32)));
	ETH_DMADescTypeDef txDescriptors[ETH_TX_DESC_CNT] __attribute__((section(".ram_nocache"), aligned(32)));
	uint8_t rxBuffers[NumRxBuffers][FrameBufferLength] __attribute__((section(".ram_nocache"), aligned(32)));
	uint8_t txBuffer[FrameBufferLength] __attribute__((section(".ram_nocache"), aligned(32)));
	bool rxBufferInUse[NumRxBuffers];

	// Copies in normal RAM, which may be accessed unaligned
	alignas(4) uint8_t txStaging[FrameBufferLength];		// guarded by txMutex
	alignas(4) uint8_t rxStaging[FrameBufferLength];		// guarded by rxMutex
	size_t rxStagingLength = 0;

	Mutex txMutex, rxMutex, indexMutex;
	bool mutexesCreated = false;
	bool macInitialised = false;
	bool macStarted = false;

	unsigned int txErrors = 0, dmaErrors = 0, lostFrames = 0;

	// Copy to or from a DMA buffer. Both buffers are word aligned and their lengths are multiples of 4.
	void CopyWords(void *dst, const void *src, size_t length) noexcept
	{
		volatile uint32_t *d = static_cast<uint32_t *>(dst);
		const volatile uint32_t *s = static_cast<const uint32_t *>(src);
		for (size_t words = (length + 3)/4; words != 0; --words)
		{
			*d++ = *s++;
		}
	}

	bool ReadPhy(uint32_t reg, uint32_t& value) noexcept
	{
		return HAL_ETH_ReadPHYRegister(&heth, PhyAddress, reg, &value) == HAL_OK;
	}

	bool StartMac() noexcept
	{
		if (!macInitialised)
		{
			static uint8_t macAddress[6] = { 0x02, 0x01, 0x01, 0x01, 0x01, 0x01 };		// not seen on the wire, SOEM builds the whole frame
			heth.Instance = ETH;
			heth.Init.MACAddr = macAddress;
			heth.Init.MediaInterface = HAL_ETH_RMII_MODE;
			heth.Init.TxDesc = txDescriptors;
			heth.Init.RxDesc = rxDescriptors;
			heth.Init.RxBuffLen = FrameBufferLength;
			if (HAL_ETH_Init(&heth) != HAL_OK)
			{
				return false;
			}
			macInitialised = true;
		}

		// Check the link each time, including when restarting with the MAC already running
		const uint32_t startTime = millis();
		uint32_t status = 0;
		while (!ReadPhy(PhyBasicStatus, status) || (status & (BmsrLinkUp | BmsrAutoNegotiationComplete)) != (BmsrLinkUp | BmsrAutoNegotiationComplete))
		{
			if (millis() - startTime >= LinkTimeout)
			{
				return false;
			}
			delay(10);
		}

		if (macStarted)
		{
			return true;
		}

		// EtherCAT is always 100Mbit full duplex
		ETH_MACConfigTypeDef config = {};
		if (HAL_ETH_GetMACConfig(&heth, &config) != HAL_OK)
		{
			return false;
		}
		config.Speed = ETH_SPEED_100M;
		config.DuplexMode = ETH_FULLDUPLEX_MODE;
		if (HAL_ETH_SetMACConfig(&heth, &config) != HAL_OK || HAL_ETH_Start(&heth) != HAL_OK)
		{
			return false;
		}
		macStarted = true;
		return true;
	}

	void SendFrame(const uint8_t *frame, size_t length) noexcept
	{
		MutexLocker lock(txMutex);
		if (!macStarted || length > sizeof(txBuffer))
		{
			++txErrors;
			return;
		}

		memcpy(txStaging, frame, length);
		CopyWords(txBuffer, txStaging, length);
		__DSB();

		ETH_BufferTypeDef buffer = {};
		buffer.buffer = txBuffer;
		buffer.len = length;

		ETH_TxPacketConfigTypeDef config = {};
		config.Attributes = ETH_TX_PACKETS_FEATURES_CRCPAD;
		config.CRCPadCtrl = ETH_CRC_PAD_INSERT;
		config.Length = length;
		config.TxBuffer = &buffer;

		if (HAL_ETH_Transmit(&heth, &config, TxTimeout) != HAL_OK)
		{
			++txErrors;
		}
	}

	// Read any received frames into their index buffers. Returns when there are no more.
	void ReceiveFrames(ecx_portt *port) noexcept
	{
		MutexLocker lock(rxMutex);
		void *frame = nullptr;
		while (macStarted && HAL_ETH_ReadData(&heth, &frame) == HAL_OK)
		{
			frame = nullptr;
			const size_t length = rxStagingLength;
			rxStagingLength = 0;
			if (length < ETH_HEADERSIZE + sizeof(ec_comt))
			{
				continue;
			}

			const ec_etherheadert *const header = reinterpret_cast<const ec_etherheadert *>(rxStaging);
			const ec_comt *const datagram = reinterpret_cast<const ec_comt *>(rxStaging + ETH_HEADERSIZE);
			const unsigned int index = datagram->index;
			if (header->etype != oshw_htons(ETH_P_ECAT) || index >= EC_MAXBUF || port->rxbufstat[index] != EC_BUF_TX)
			{
				++lostFrames;						// not EtherCAT, or a frame that we stopped waiting for
				continue;
			}

			const size_t payload = (size_t)port->txbuflength[index] - ETH_HEADERSIZE;
			if (length < (size_t)port->txbuflength[index])
			{
				++lostFrames;
				continue;
			}
			memcpy(port->rxbuf[index], rxStaging + ETH_HEADERSIZE, payload);
			port->rxbufstat[index] = EC_BUF_RCVD;
		}
	}

	// If the frame with this index has arrived, mark it complete and return its work counter, else return EC_NOFRAME
	int TakeFrame(ecx_portt *port, uint8 index) noexcept
	{
		if (port->rxbufstat[index] != EC_BUF_RCVD)
		{
			return EC_NOFRAME;
		}
		const uint8_t *const rx = port->rxbuf[index];
		const size_t length = rx[0] | ((size_t)(rx[1] & 0x0F) << 8);
		port->rxbufstat[index] = EC_BUF_COMPLETE;
		return (length + 1 < EC_BUFSIZE) ? rx[length] | ((int)rx[length + 1] << 8) : EC_NOFRAME;
	}

	// Time since start-up in step clocks, extended to 64 bits. Must be called more often than the 32-bit count wraps (95 minutes).
	uint64_t GetTicks64() noexcept
	{
		static uint32_t lastTicks = 0, highTicks = 0;
		AtomicCriticalSectionLocker lock;
		const uint32_t now = StepTimer::GetTimerTicks();
		if (now < lastTicks)
		{
			++highTicks;
		}
		lastTicks = now;
		return ((uint64_t)highTicks << 32) | now;
	}
}

void EtherCatPort::Diagnostics(const StringRef& reply) noexcept
{
	reply.lcatf("Port: tx errors %u, DMA errors %u, stray frames %u", txErrors, dmaErrors, lostFrames);
	txErrors = dmaErrors = lostFrames = 0;
}

// HAL callbacks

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
		init.Pin = (uint32_t)1u << STM_PIN(p);
		init.Mode = GPIO_MODE_AF_PP;
		init.Pull = GPIO_NOPULL;
		init.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
		init.Alternate = GPIO_AF11_ETH;
		HAL_GPIO_Init(port, &init);
	}
}

extern "C" void HAL_ETH_ErrorCallback(ETH_HandleTypeDef *h)
{
	UNUSED(h);
	++dmaErrors;
}

extern "C" void HAL_ETH_RxAllocateCallback(uint8_t **buff)
{
	for (size_t i = 0; i < NumRxBuffers; ++i)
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

// Called by the HAL for each buffer of a received frame. A frame always fits in one buffer.
extern "C" void HAL_ETH_RxLinkCallback(void **pStart, void **pEnd, uint8_t *buff, uint16_t length)
{
	UNUSED(pEnd);
	if (length <= sizeof(rxStaging))
	{
		CopyWords(rxStaging, buff, length);
		rxStagingLength = length;
		*pStart = rxStaging;
	}
	rxBufferInUse[(buff - &rxBuffers[0][0])/FrameBufferLength] = false;
}

// SOEM network driver

extern "C" const uint16 priMAC[3] = EC_PRIMARY_MAC_ARRAY;
extern "C" const uint16 secMAC[3] = EC_SECONDARY_MAC_ARRAY;

extern "C" void ec_setupheader(void *p)
{
	ec_etherheadert *const header = static_cast<ec_etherheadert *>(p);
	header->da0 = header->da1 = header->da2 = oshw_htons(0xFFFF);
	header->sa0 = oshw_htons(priMAC[0]);
	header->sa1 = oshw_htons(priMAC[1]);
	header->sa2 = oshw_htons(priMAC[2]);
	header->etype = oshw_htons(ETH_P_ECAT);
}

extern "C" int ecx_setupnic(ecx_portt *port, const char *ifname, int secondary)
{
	UNUSED(ifname);
	if (secondary != 0)
	{
		return 0;
	}

	if (!mutexesCreated)
	{
		txMutex.Create("EcTx");
		rxMutex.Create("EcRx");
		indexMutex.Create("EcIdx");
		mutexesCreated = true;
	}

	port->lastidx = 0;
	port->redport = nullptr;
	for (size_t i = 0; i < EC_MAXBUF; ++i)
	{
		ec_setupheader(port->txbuf[i]);
		port->rxbufstat[i] = EC_BUF_EMPTY;
	}
	return (StartMac()) ? 1 : 0;
}

// The MAC is left running, because the HAL does not take back its receive buffers when stopped. Late frames are discarded.
extern "C" int ecx_closenic(ecx_portt *port)
{
	UNUSED(port);
	return 0;
}

extern "C" void ecx_setbufstat(ecx_portt *port, uint8 idx, int bufstat)
{
	port->rxbufstat[idx] = bufstat;
}

extern "C" uint8 ecx_getindex(ecx_portt *port)
{
	MutexLocker lock(indexMutex);
	uint8 idx = port->lastidx;
	for (size_t count = 0; count < EC_MAXBUF; ++count)
	{
		idx = (idx + 1) % EC_MAXBUF;
		if (port->rxbufstat[idx] == EC_BUF_EMPTY)
		{
			break;
		}
	}
	port->rxbufstat[idx] = EC_BUF_ALLOC;
	port->lastidx = idx;
	return idx;
}

extern "C" int ecx_outframe(ecx_portt *port, uint8 idx, int sock)
{
	UNUSED(sock);
	port->rxbufstat[idx] = EC_BUF_TX;
	SendFrame(port->txbuf[idx], (size_t)port->txbuflength[idx]);
	return port->txbuflength[idx];
}

extern "C" int ecx_outframe_red(ecx_portt *port, uint8 idx)
{
	return ecx_outframe(port, idx, 0);
}

// Wait up to 'timeout' microseconds for the frame with index 'idx'
extern "C" int ecx_waitinframe(ecx_portt *port, uint8 idx, int timeout)
{
	osal_timert timer;
	osal_timer_start(&timer, timeout);
	do
	{
		ReceiveFrames(port);
		const int wkc = TakeFrame(port, idx);
		if (wkc > EC_NOFRAME)
		{
			return wkc;
		}
	} while (!osal_timer_is_expired(&timer));
	return EC_NOFRAME;
}

// Send a frame and wait for it, retrying until 'timeout' microseconds have passed
extern "C" int ecx_srconfirm(ecx_portt *port, uint8 idx, int timeout)
{
	osal_timert timer;
	osal_timer_start(&timer, timeout);
	int wkc;
	do
	{
		(void)ecx_outframe(port, idx, 0);
		wkc = ecx_waitinframe(port, idx, min<int>(timeout, EC_TIMEOUTRET));
	} while (wkc <= EC_NOFRAME && !osal_timer_is_expired(&timer));
	return wkc;
}

// SOEM OS abstraction layer

extern "C" void osal_get_monotonic_time(ec_timet *ts)
{
	const uint64_t ticks = GetTicks64();
	ts->tv_sec = (time_t)(ticks/StepClockRate);
	ts->tv_nsec = (long)(((ticks % StepClockRate) * 1000000u)/(StepClockRate/1000u));
}

// SOEM uses this for the distributed clock start time, which only needs to be monotonic
extern "C" ec_timet osal_current_time(void)
{
	ec_timet ts;
	osal_get_monotonic_time(&ts);
	return ts;
}

extern "C" void osal_time_diff(ec_timet *start, ec_timet *end, ec_timet *diff)
{
	osal_timespecsub(end, start, diff);
}

extern "C" void osal_timer_start(osal_timert *self, uint32 timeout_usec)
{
	ec_timet now, timeout;
	osal_get_monotonic_time(&now);
	osal_timespec_from_usec(timeout_usec, &timeout);
	osal_timespecadd(&now, &timeout, &self->stop_time);
}

extern "C" boolean osal_timer_is_expired(osal_timert *self)
{
	ec_timet now;
	osal_get_monotonic_time(&now);
	return !osal_timespeccmp(&now, &self->stop_time, <);
}

extern "C" int osal_usleep(uint32 usec)
{
	if (usec >= 1000)
	{
		delay(usec/1000);
	}
	else
	{
		delayMicroseconds(usec);
	}
	return 0;
}

// Only used when EC_MAX_MAPT is greater than 1
extern "C" int osal_thread_create(void *thandle, int stacksize, void *func, void *param)
{
	UNUSED(thandle); UNUSED(stacksize); UNUSED(func); UNUSED(param);
	return 0;
}

namespace
{
	// SOEM creates and destroys mutexes each time the bus is restarted, but ours cannot be destroyed, so they are reused
	constexpr size_t NumSoemMutexes = 4;
	Mutex soemMutexes[NumSoemMutexes];
	bool soemMutexCreated[NumSoemMutexes];
	bool soemMutexInUse[NumSoemMutexes];
}

extern "C" void *osal_mutex_create(void)
{
	for (size_t i = 0; i < NumSoemMutexes; ++i)
	{
		if (!soemMutexInUse[i])
		{
			if (!soemMutexCreated[i])
			{
				soemMutexes[i].Create("Soem");
				soemMutexCreated[i] = true;
			}
			soemMutexInUse[i] = true;
			return &soemMutexes[i];
		}
	}
	return nullptr;
}

extern "C" void osal_mutex_destroy(void *mutex)
{
	for (size_t i = 0; i < NumSoemMutexes; ++i)
	{
		if (mutex == &soemMutexes[i])
		{
			soemMutexInUse[i] = false;
		}
	}
}

extern "C" void osal_mutex_lock(void *mutex)
{
	if (mutex != nullptr)
	{
		(void)static_cast<Mutex *>(mutex)->Take();
	}
}

extern "C" void osal_mutex_unlock(void *mutex)
{
	if (mutex != nullptr)
	{
		(void)static_cast<Mutex *>(mutex)->Release();
	}
}

// There is only the on-chip MAC, so SOEM's adapter list is empty
extern "C" ec_adaptert *oshw_find_adapters(void)
{
	return nullptr;
}

extern "C" void oshw_free_adapters(ec_adaptert *adapter)
{
	UNUSED(adapter);
}

// SOEM formats device names with snprintf. The C library's version pulls in all of stdio, so use ours instead.
extern "C" int snprintf(char *buffer, size_t length, const char *format, ...)
{
	va_list args;
	va_start(args, format);
	const int ret = SafeVsnprintf(buffer, length, format, args);
	va_end(args);
	return ret;
}

// Byte order

extern "C" uint16 oshw_htons(uint16 hostshort)
{
	return __builtin_bswap16(hostshort);
}

extern "C" uint16 oshw_ntohs(uint16 networkshort)
{
	return __builtin_bswap16(networkshort);
}

#endif	// SUPPORT_ETHERCAT

// End

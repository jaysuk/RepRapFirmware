/*
 * CiA 402 drive profile: the power state machine and the process data we exchange with each drive.
 * No firmware dependencies, so that it can be tested on a PC.
 */

#ifndef SRC_HARDWARE_TGBTC_ETHERCAT_CIA402_H_
#define SRC_HARDWARE_TGBTC_ETHERCAT_CIA402_H_

#include <stdint.h>

namespace Cia402
{
	constexpr uint32_t DeviceProfile = 402;			// low 16 bits of object 0x1000
	constexpr int8_t ModeCyclicSyncPosition = 8;

	// Process data. The order must match the PDO mapping written to the drive.
	struct __attribute__((packed)) RxPdo			// master to drive
	{
		uint16_t controlword;						// 0x6040
		int32_t targetPosition;						// 0x607A
	};

	struct __attribute__((packed)) TxPdo			// drive to master
	{
		uint16_t errorCode;							// 0x603F
		uint16_t statusword;						// 0x6041
		int32_t actualPosition;						// 0x6064
		int16_t actualTorque;						// 0x6077, in 0.1% of rated torque
		uint32_t digitalInputs;						// 0x60FD
	};

	// PDO mapping entries: index, subindex, length in bits
	constexpr uint32_t RxMapping[] = { 0x60400010, 0x607A0020 };
	constexpr uint32_t TxMapping[] = { 0x603F0010, 0x60410010, 0x60640020, 0x60770010, 0x60FD0020 };

	enum class State : uint8_t
	{
		notReady, switchOnDisabled, readyToSwitchOn, switchedOn, operationEnabled, quickStopActive, faultReaction, fault, unknown
	};

	inline State DecodeState(uint16_t statusword) noexcept
	{
		switch (statusword & 0x004F)
		{
		case 0x0000:	return State::notReady;
		case 0x0040:	return State::switchOnDisabled;
		case 0x000F:	return State::faultReaction;
		case 0x0008:	return State::fault;
		default:		break;
		}
		switch (statusword & 0x006F)
		{
		case 0x0021:	return State::readyToSwitchOn;
		case 0x0023:	return State::switchedOn;
		case 0x0027:	return State::operationEnabled;
		case 0x0007:	return State::quickStopActive;
		default:		return State::unknown;
		}
	}

	inline const char *StateName(State s) noexcept
	{
		static const char *const names[] =
			{ "not ready", "switch on disabled", "ready to switch on", "switched on", "operation enabled", "quick stop", "fault reaction", "fault", "unknown" };
		return names[(unsigned int)s];
	}

	// Control words
	constexpr uint16_t CwDisableVoltage = 0x0000;
	constexpr uint16_t CwShutdown = 0x0006;
	constexpr uint16_t CwSwitchOn = 0x0007;
	constexpr uint16_t CwEnableOperation = 0x000F;
	constexpr uint16_t CwFaultReset = 0x0080;		// acts on the rising edge

	// The control word that takes a drive one step towards enabled or disabled. Faults are not reset here.
	inline uint16_t NextControlword(uint16_t statusword, bool wantEnabled) noexcept
	{
		if (!wantEnabled)
		{
			return CwShutdown;						// power stage off, and ready to be switched on again
		}

		switch (DecodeState(statusword))
		{
		case State::switchOnDisabled:	return CwShutdown;
		case State::readyToSwitchOn:	return CwSwitchOn;
		case State::switchedOn:
		case State::operationEnabled:	return CwEnableOperation;
		default:						return CwDisableVoltage;
		}
	}
}

#endif /* SRC_HARDWARE_TGBTC_ETHERCAT_CIA402_H_ */

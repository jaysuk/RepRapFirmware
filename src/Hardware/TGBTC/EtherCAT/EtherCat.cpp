/*
 * EtherCAT master for CiA 402 servo drives in cyclic synchronous position mode.
 *
 * Two tasks share the SOEM context. The setup task scans and configures the bus. Once the drives are in safe
 * operational state, the cycle task exchanges process data every millisecond, woken by the step timer and
 * trimmed to stay in step with the drives' distributed clock.
 *
 * M7300 S1 / S0         start or stop the bus
 * M7300                 report
 * M7300 P0 E1 / E0      enable or disable drive 0
 * M7300 P0 C1           reset a fault on drive 0
 * M7300 P0 R10000 F5000 move drive 0 by 10000 counts at 5000 counts/s, with optional A (counts/s^2)
 */

#include "EtherCat.h"

#if SUPPORT_ETHERCAT

#include <GCodes/GCodeBuffer/GCodeBuffer.h>
#include <Movement/StepTimer.h>
#include <Platform/TaskPriorities.h>
#include <RTOSIface/RTOSIface.h>
#include <AppNotifyIndices.h>

#include "Cia402.h"
#include "TestMove.h"
#include "EtherCatPort.h"
#include "soem/soem.h"

namespace
{
	constexpr size_t MaxDrives = 8;
	constexpr uint32_t CycleMicroseconds = 1000;
	constexpr uint32_t CycleNanoseconds = CycleMicroseconds * 1000;
	constexpr uint32_t CycleTicks = (StepClockRate * CycleMicroseconds)/1000000;
	constexpr int ProcessDataTimeout = 500;				// us
	constexpr unsigned int MaxBadCycles = 10;			// consecutive cycles with a wrong work counter before we give up
	constexpr unsigned int FaultResetCycles = 20;
	constexpr double DefaultAcceleration = 100000.0;	// counts/s^2

	static_assert(EC_MAXSLAVE > MaxDrives);

	enum class BusState : uint8_t { stopped, starting, running, failed };

	struct Drive
	{
		uint16_t slave;
		Cia402::RxPdo *out;
		const Cia402::TxPdo *in;
		TestMove move;									// written by both tasks, under a TaskCriticalSectionLocker
		bool wantEnabled;
		unsigned int faultResetCount;
	};

	ecx_contextt context;
	uint8_t ioMap[4096];
	Drive drives[MaxDrives];
	size_t numDrives = 0;
	int expectedWkc = 0;
	bool contextOpen = false;						// true if SOEM has resources that need to be released

	volatile BusState busState = BusState::stopped;
	volatile bool startRequested = false, stopRequested = false;
	volatile bool cycleWanted = false, cycleActive = false;
	String<StringLength100> errorMessage;

	// Cycle statistics, cleared when reported
	unsigned int cycles = 0, badCycles = 0, overruns = 0, consecutiveBadCycles = 0;
	uint32_t minInterval = 0xFFFFFFFF, maxInterval = 0, maxExchangeTicks = 0;
	int32_t lastDcError = 0;							// ns

	constexpr size_t SetupTaskStackWords = 2000;
	constexpr size_t CycleTaskStackWords = 600;
	Task<SetupTaskStackWords> setupTask;
	Task<CycleTaskStackWords> cycleTask;
	bool tasksCreated = false;
	StepTimer cycleTimer;

	void CycleTimerCallback(CallbackParameter) noexcept
	{
		cycleTask.GiveFromISR(NotifyIndices::EtherCat);
	}

	void UpdateDrive(Drive& drive, bool busOk) noexcept
	{
		const uint16_t statusword = drive.in->statusword;
		const Cia402::State state = Cia402::DecodeState(statusword);

		TaskCriticalSectionLocker lock;
		if (!busOk || state == Cia402::State::fault || state == Cia402::State::faultReaction)
		{
			drive.wantEnabled = false;					// never re-enable a drive without being asked
		}

		uint16_t controlword = Cia402::NextControlword(statusword, drive.wantEnabled);
		if (drive.faultResetCount != 0)
		{
			// Hold the reset bit for the first half of the time, to give a clean rising edge
			controlword = (drive.faultResetCount > FaultResetCycles/2) ? Cia402::CwFaultReset : Cia402::CwDisableVoltage;
			--drive.faultResetCount;
		}

		// Until the drive is enabled the target follows the actual position, so that enabling does not move it
		if (state != Cia402::State::operationEnabled || !drive.wantEnabled)
		{
			drive.move.Hold(drive.in->actualPosition);
		}
		drive.out->targetPosition = drive.move.Step((double)CycleMicroseconds/(double)1000000);
		drive.out->controlword = controlword;
	}

	// Return the correction in nanoseconds to apply to the next cycle, so that frames go out half a cycle before SYNC0
	float SyncToDistributedClock(int64_t dcTime, float& integral) noexcept
	{
		int32_t delta = (int32_t)((dcTime - CycleNanoseconds/2) % CycleNanoseconds);
		if (delta > (int32_t)(CycleNanoseconds/2))
		{
			delta -= CycleNanoseconds;
		}
		const int32_t error = -delta;
		lastDcError = error;
		constexpr float MaxCorrection = CycleNanoseconds/20;
		integral = constrain<float>(integral + (float)error * 0.00002f, -MaxCorrection, MaxCorrection);
		return constrain<float>((float)error * 0.01f + integral, -MaxCorrection, MaxCorrection);
	}

	// Exchange process data until told to stop
	void RunCycles() noexcept
	{
		uint32_t nextWake = StepTimer::GetTimerTicks() + CycleTicks;
		uint32_t lastSend = 0;
		float ticksOwed = 0.0, integral = 0.0, correction = 0.0;
		bool first = true;

		while (cycleWanted)
		{
			if (cycleTimer.ScheduleCallback(nextWake))
			{
				++overruns;								// we are late, so run now and start a new schedule from here
				nextWake = StepTimer::GetTimerTicks();
			}
			else
			{
				(void)TaskBase::TakeIndexed(NotifyIndices::EtherCat, 10);
			}

			const uint32_t sendTime = StepTimer::GetTimerTicks();
			(void)ecx_send_processdata(&context);
			const int wkc = ecx_receive_processdata(&context, ProcessDataTimeout);
			const uint32_t exchangeTicks = StepTimer::GetTimerTicks() - sendTime;

			++cycles;
			maxExchangeTicks = max<uint32_t>(maxExchangeTicks, exchangeTicks);
			if (!first)
			{
				const uint32_t interval = sendTime - lastSend;
				minInterval = min<uint32_t>(minInterval, interval);
				maxInterval = max<uint32_t>(maxInterval, interval);
			}
			first = false;
			lastSend = sendTime;

			const bool frameOk = wkc >= expectedWkc;
			if (frameOk)
			{
				consecutiveBadCycles = 0;
			}
			else
			{
				++badCycles;
				++consecutiveBadCycles;
			}

			const bool busOk = consecutiveBadCycles < MaxBadCycles;
			if (!busOk && busState == BusState::running)
			{
				errorMessage.copy("lost communication with the drives");
				busState = BusState::failed;
			}

			// While failed we carry on sending, so that any drive still listening gets told to disable
			for (size_t i = 0; i < numDrives; ++i)
			{
				if (frameOk || !busOk)
				{
					UpdateDrive(drives[i], busState != BusState::failed);
				}
			}

			if (frameOk && context.grouplist[0].hasdc)
			{
				correction = SyncToDistributedClock(context.DCtime, integral);
			}
			ticksOwed += ((float)CycleNanoseconds + correction) * ((float)StepClockRate * 1.0e-9f);
			const uint32_t ticks = (uint32_t)ticksOwed;
			ticksOwed -= (float)ticks;
			nextWake += ticks;
		}
		cycleTimer.CancelCallback();
	}

	[[noreturn]] void CycleTaskFunction(void *) noexcept
	{
		for (;;)
		{
			if (cycleWanted)
			{
				cycleActive = true;
				RunCycles();
				cycleActive = false;
			}
			(void)TaskBase::TakeIndexed(NotifyIndices::EtherCat, 100);
		}
	}

	bool WriteSdo(uint16_t slave, uint16_t index, uint8_t subindex, int size, const void *data) noexcept
	{
		return ecx_SDOwrite(&context, slave, index, subindex, FALSE, size, data, EC_TIMEOUTRXM) > 0;
	}

	// Write one PDO mapping object and assign it to its sync manager
	bool MapPdo(uint16_t slave, uint16_t assignment, uint16_t pdo, const uint32_t *entries, size_t numEntries) noexcept
	{
		const uint8_t zero = 0, one = 1, count = (uint8_t)numEntries;
		if (!WriteSdo(slave, assignment, 0, sizeof(zero), &zero) || !WriteSdo(slave, pdo, 0, sizeof(zero), &zero))
		{
			return false;
		}
		for (size_t i = 0; i < numEntries; ++i)
		{
			if (!WriteSdo(slave, pdo, (uint8_t)(i + 1), sizeof(entries[i]), &entries[i]))
			{
				return false;
			}
		}
		return WriteSdo(slave, pdo, 0, sizeof(count), &count)
			&& WriteSdo(slave, assignment, 1, sizeof(pdo), &pdo)
			&& WriteSdo(slave, assignment, 0, sizeof(one), &one);
	}

	// Called by SOEM for each drive while it is in pre-operational state. Drives forget this at power off.
	int ConfigureDrive(ecx_contextt *, uint16 slave) noexcept
	{
		const bool ok = MapPdo(slave, 0x1C12, 0x1600, Cia402::RxMapping, ARRAY_SIZE(Cia402::RxMapping))
					 && MapPdo(slave, 0x1C13, 0x1A00, Cia402::TxMapping, ARRAY_SIZE(Cia402::TxMapping));
		const int8_t mode = Cia402::ModeCyclicSyncPosition;
		if (!ok || !WriteSdo(slave, 0x6060, 0, sizeof(mode), &mode))
		{
			return 0;									// the process data size check will report this
		}

		// Interpolation time period of 1ms. Not every drive has this object.
		const uint8_t period = CycleMicroseconds/1000;
		const int8_t exponent = -3;
		(void)WriteSdo(slave, 0x60C2, 1, sizeof(period), &period);
		(void)WriteSdo(slave, 0x60C2, 2, sizeof(exponent), &exponent);
		return 1;
	}

	bool Fail(const char *message) noexcept
	{
		errorMessage.copy(message);
		return false;
	}

	bool FailState(const char *what) noexcept
	{
		(void)ecx_readstate(&context);
		errorMessage.copy(what);
		for (int slave = 1; slave <= context.slavecount; ++slave)
		{
			const ec_slavet& s = context.slavelist[slave];
			if (s.ALstatuscode != 0)
			{
				errorMessage.catf("; slave %d: %s", slave, ec_ALstatuscode2string(s.ALstatuscode));
				break;
			}
		}
		return false;
	}

	bool StartBus() noexcept
	{
		memset(&context, 0, sizeof(context));
		memset(ioMap, 0, sizeof(ioMap));
		numDrives = 0;

		contextOpen = true;								// ecx_init allocates resources even when it fails
		if (ecx_init(&context, "eth0") <= 0)
		{
			return Fail("no Ethernet link");
		}
		if (ecx_config_init(&context) <= 0)
		{
			return Fail("no EtherCAT devices found");
		}

		// Find the drives, so that only they get their PDOs remapped
		for (int slave = 1; slave <= context.slavecount; ++slave)
		{
			ec_slavet& s = context.slavelist[slave];
			uint32_t deviceType = 0;
			int size = sizeof(deviceType);
			if (   (s.mbx_proto & ECT_MBXPROT_COE) != 0
				&& ecx_SDOread(&context, slave, 0x1000, 0, FALSE, &size, &deviceType, EC_TIMEOUTRXM) > 0
				&& (deviceType & 0xFFFF) == Cia402::DeviceProfile
				&& numDrives < MaxDrives
			   )
			{
				s.PO2SOconfig = ConfigureDrive;
				drives[numDrives++].slave = (uint16_t)slave;
			}
		}
		if (numDrives == 0)
		{
			return Fail("no CiA 402 drives found");
		}

		const int ioSize = ecx_config_map_group(&context, ioMap, 0);
		if (ioSize > (int)sizeof(ioMap))
		{
			return Fail("process data too large");
		}

		for (size_t i = 0; i < numDrives; ++i)
		{
			Drive& drive = drives[i];
			const ec_slavet& s = context.slavelist[drive.slave];
			if (s.Obytes != sizeof(Cia402::RxPdo) || s.Ibytes != sizeof(Cia402::TxPdo))
			{
				errorMessage.printf("drive %u did not accept the PDO mapping (%u out, %u in bytes)", i, (unsigned int)s.Obytes, (unsigned int)s.Ibytes);
				return false;
			}
			drive.out = reinterpret_cast<Cia402::RxPdo *>(s.outputs);
			drive.in = reinterpret_cast<const Cia402::TxPdo *>(s.inputs);
			drive.wantEnabled = false;
			drive.faultResetCount = 0;
			drive.move.Hold(0);
		}

		(void)ecx_configdc(&context);
		for (size_t i = 0; i < numDrives; ++i)
		{
			if (context.slavelist[drives[i].slave].hasdc)
			{
				ecx_dcsync0(&context, drives[i].slave, TRUE, CycleNanoseconds, 0);
			}
		}

		if (ecx_statecheck(&context, 0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE * 4) != EC_STATE_SAFE_OP)
		{
			return FailState("drives did not reach safe operational");
		}

		// Process data must be flowing before the drives will go operational
		expectedWkc = context.grouplist[0].outputsWKC * 2 + context.grouplist[0].inputsWKC;
		consecutiveBadCycles = 0;
		cycleWanted = true;
		cycleTask.Give(NotifyIndices::EtherCat);
		delay(100);

		context.slavelist[0].state = EC_STATE_OPERATIONAL;
		(void)ecx_writestate(&context, 0);
		if (ecx_statecheck(&context, 0, EC_STATE_OPERATIONAL, EC_TIMEOUTSTATE) != EC_STATE_OPERATIONAL)
		{
			return FailState("drives did not reach operational");
		}
		return true;
	}

	void StopBus() noexcept
	{
		for (size_t i = 0; i < numDrives; ++i)
		{
			drives[i].wantEnabled = false;
		}
		if (cycleActive)
		{
			delay(100);									// let the drives see the disable command
			cycleWanted = false;
			while (cycleActive)
			{
				delay(2);
			}
		}
		cycleWanted = false;
		if (contextOpen)
		{
			if (context.slavecount > 0)
			{
				context.slavelist[0].state = EC_STATE_INIT;
				(void)ecx_writestate(&context, 0);
				context.slavecount = 0;
			}
			ecx_close(&context);
			contextOpen = false;
		}
		numDrives = 0;
	}

	[[noreturn]] void SetupTaskFunction(void *) noexcept
	{
		for (;;)
		{
			if (stopRequested)
			{
				StopBus();
				busState = BusState::stopped;
				stopRequested = false;
			}
			else if (startRequested)
			{
				startRequested = false;
				busState = BusState::starting;
				errorMessage.Clear();
				StopBus();								// in case we are restarting after a failure
				if (StartBus())
				{
					if (busState == BusState::starting)
					{
						busState = BusState::running;
					}
				}
				else
				{
					StopBus();
					busState = BusState::failed;
				}
			}
			else
			{
				(void)TaskBase::TakeIndexed(NotifyIndices::EtherCat, 100);
			}
		}
	}

	void Report(const StringRef& reply) noexcept
	{
		static const char *const busStateNames[] = { "stopped", "starting", "running", "failed" };
		reply.printf("EtherCAT %s", busStateNames[(unsigned int)busState]);
		if (busState == BusState::failed)
		{
			reply.catf(": %s", errorMessage.c_str());
		}
		if (busState != BusState::running && busState != BusState::failed)
		{
			return;
		}

		for (size_t i = 0; i < numDrives; ++i)
		{
			const Drive& drive = drives[i];
			const Cia402::TxPdo in = *drive.in;
			reply.lcatf("Drive %u (%s): %s, position %" PRIi32 ", target %" PRIi32 ", torque %.1f%%, inputs %08" PRIx32 ", error %04x",
						i, context.slavelist[drive.slave].name, Cia402::StateName(Cia402::DecodeState(in.statusword)),
						(int32_t)in.actualPosition, (int32_t)drive.out->targetPosition, (double)(in.actualTorque * 0.1f),
						(uint32_t)in.digitalInputs, (unsigned int)in.errorCode);
		}

		reply.lcatf("Cycles %u, bad %u, late %u, interval %" PRIu32 " to %" PRIu32 "us, longest exchange %" PRIu32 "us, clock error %" PRIi32 "ns",
					cycles, badCycles, overruns,
					(minInterval == 0xFFFFFFFF) ? 0 : StepTimer::TicksToIntegerMicroseconds(minInterval),
					StepTimer::TicksToIntegerMicroseconds(maxInterval),
					StepTimer::TicksToIntegerMicroseconds(maxExchangeTicks),
					lastDcError);
		cycles = badCycles = overruns = 0;
		minInterval = 0xFFFFFFFF;
		maxInterval = maxExchangeTicks = 0;
		EtherCatPort::Diagnostics(reply);
	}

	void EnsureTasks() noexcept
	{
		if (!tasksCreated)
		{
			cycleTimer.SetCallback(CycleTimerCallback, CallbackParameter());
			cycleTask.Create(CycleTaskFunction, "ECATCYC", nullptr, TaskPriority::EtherCatCyclePriority);
			setupTask.Create(SetupTaskFunction, "ECATCFG", nullptr, TaskPriority::EtherCatSetupPriority);
			tasksCreated = true;
		}
	}
}

GCodeResult EtherCat::Configure(GCodeBuffer& gb, const StringRef& reply) THROWS(GCodeException)
{
	if (gb.Seen('S'))
	{
		const bool start = gb.GetUIValue() != 0;
		EnsureTasks();
		(start ? startRequested : stopRequested) = true;
		setupTask.Give(NotifyIndices::EtherCat);
		reply.copy((start) ? "EtherCAT starting, send M7300 to see the result" : "EtherCAT stopping");
		return GCodeResult::ok;
	}

	if (!gb.Seen('P'))
	{
		Report(reply);
		return GCodeResult::ok;
	}

	const unsigned int driveNumber = gb.GetUIValue();
	if (busState != BusState::running || driveNumber >= numDrives)
	{
		reply.copy((busState != BusState::running) ? "EtherCAT is not running" : "no such drive");
		return GCodeResult::error;
	}
	Drive& drive = drives[driveNumber];

	if (gb.Seen('C') && gb.GetUIValue() != 0)
	{
		TaskCriticalSectionLocker lock;
		drive.wantEnabled = false;
		drive.faultResetCount = FaultResetCycles;
		return GCodeResult::ok;
	}

	if (gb.Seen('E'))
	{
		const bool enable = gb.GetUIValue() != 0;
		TaskCriticalSectionLocker lock;
		drive.wantEnabled = enable;
		return GCodeResult::ok;
	}

	if (gb.Seen('R'))
	{
		const int32_t distance = gb.GetIValue();
		gb.MustSee('F');
		const float speed = gb.GetPositiveFValue();
		float acceleration = (float)DefaultAcceleration;
		bool seen = false;
		(void)gb.TryGetPositiveFValue('A', acceleration, seen);

		const bool enabled = drive.wantEnabled && Cia402::DecodeState(drive.in->statusword) == Cia402::State::operationEnabled;
		if (!enabled)
		{
			reply.printf("drive %u is not enabled", driveNumber);
			return GCodeResult::error;
		}
		TaskCriticalSectionLocker lock;
		drive.move.Start(distance, (double)speed, (double)acceleration);
		return GCodeResult::ok;
	}

	reply.copy("expected E, C or R");
	return GCodeResult::error;
}

void EtherCat::EmergencyStop() noexcept
{
	for (size_t i = 0; i < MaxDrives; ++i)
	{
		drives[i].wantEnabled = false;
	}
}

#endif	// SUPPORT_ETHERCAT

// End

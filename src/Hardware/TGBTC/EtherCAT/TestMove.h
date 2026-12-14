/*
 * A trapezoidal position profile in drive counts, for spinning a drive before moves come from the CAN bus.
 * No firmware dependencies, so that it can be tested on a PC.
 */

#ifndef SRC_HARDWARE_TGBTC_ETHERCAT_TESTMOVE_H_
#define SRC_HARDWARE_TGBTC_ETHERCAT_TESTMOVE_H_

#include <math.h>
#include <stdint.h>

class TestMove
{
public:
	// Stop any move and take 'actual' as the current position
	void Hold(int32_t actual) noexcept
	{
		target = position = actual;
		velocity = 0;
	}

	// Move by 'distance' counts from the current target. 'speed' is in counts/s and 'accel' in counts/s^2, both positive.
	void Start(int32_t distance, double speed, double accel) noexcept
	{
		target += distance;
		maxSpeed = speed;
		acceleration = accel;
	}

	// Advance by 'dt' seconds and return the new position setpoint
	int32_t Step(double dt) noexcept
	{
		const double remaining = target - position;
		if (remaining != (double)0 || velocity != (double)0)
		{
			// The fastest speed from which we can still stop at the target, allowing for moving in discrete steps
			const double dv = acceleration * dt;
			const double stoppable = sqrt(((double)0.25 * dv * dv) + ((double)2 * acceleration * fabs(remaining))) - (double)0.5 * dv;
			const double wanted = copysign(fmin(maxSpeed, stoppable), remaining);
			velocity += fmax(-dv, fmin(dv, wanted - velocity));
			const double next = position + velocity * dt;
			if ((target - next) * remaining <= (double)0 && fabs(velocity) <= (double)2 * dv)
			{
				position = target;
				velocity = 0;
			}
			else
			{
				position = next;
			}
		}
		return (int32_t)llround(position);
	}

	bool IsMoving() const noexcept { return position != target || velocity != (double)0; }
	int32_t Target() const noexcept { return (int32_t)llround(target); }

private:
	double target = 0.0, position = 0.0, velocity = 0;
	double maxSpeed = 0, acceleration = 1;
};

#endif /* SRC_HARDWARE_TGBTC_ETHERCAT_TESTMOVE_H_ */

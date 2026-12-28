using System;
using System.Collections.Generic;

namespace OpenBve
{
	/// <summary>AFB speed regulator ported from the supplied working Python controller.
	/// Speed and acceleration are expressed in km/h and km/h/s; time is simulation seconds.
	/// One instance per AI train, independent of the route planner and handle implementation.</summary>
	internal sealed class AfbPowerManager
	{
		// The supplied tram (precision-mode) tuning, not the bus-specific overrides.
		internal const double FullPowerError = 6.0;
		internal const double Ki = 0.12;
		internal const double OvershootKiFactor = 3.0;
		internal const double BrakeUnwindRate = 0.3;
		internal const double MaxHoldPower = 0.7;
		internal const double IntegralMaxAccel = 0.5;
		internal const double LeadTime = 0.8;
		internal const double PowerRiseRate = 1.0;
		internal const double PowerFallRate = 2.0;
		internal const double BrakeStartMargin = 0.2;
		internal const double FullBrakeOverspeed = 2.0;
		internal const double BrakeLeadTime = 0.5;
		internal const double BrakeKi = 0.5;
		internal const double MaxHoldBrake = 0.8;
		internal const double BrakeRiseRate = 4.0;
		internal const double BrakeFallRate = 3.0;
		internal const double AccelWindow = 0.6;
		internal const double MinSampleInterval = 0.02;
		internal const double StaleTimeout = 1.0;
		internal const double LightBrake = 0.15;

		private struct Sample
		{
			internal readonly double Time, Speed;
			internal Sample(double time, double speed) { Time = time; Speed = speed; }
		}

		private readonly List<Sample> samples = new List<Sample>();
		private double lastSampleTime = double.NaN;
		private double lastStep = double.NaN;
		internal double Acceleration { get; private set; }
		internal double HoldPower { get; private set; }
		internal double HoldBrake { get; private set; }
		internal double Throttle { get; private set; }
		internal double Brake { get; private set; }

		internal static double Clamp(double x, double min, double max)
		{
			return Math.Max(min, Math.Min(x, max));
		}

		internal static double MoveTowards(double value, double goal, double rise, double fall, double dt)
		{
			return goal > value ? Math.Min(goal, value + rise * dt) : Math.Max(goal, value - fall * dt);
		}

		/// <summary>Discard learned demands on a takeover, optionally seed the current handle positions.
		/// Retain speed history, which is sampled independently of control ownership.</summary>
		internal void Reset(double throttle = 0.0, double brake = 0.0)
		{
			Brake = Clamp(brake, 0.0, 1.0);
			Throttle = Brake > 0.0 ? 0.0 : Clamp(throttle, 0.0, 1.0);
			HoldPower = HoldBrake = 0.0;
			lastStep = double.NaN;
		}

		internal void Clear()
		{
			samples.Clear();
			lastSampleTime = double.NaN;
			Acceleration = 0.0;
			Reset();
		}

		internal void AddSample(double speed, double now)
		{
			if (double.IsNaN(speed) || double.IsInfinity(speed) || double.IsNaN(now) || double.IsInfinity(now)) return;
			if (!double.IsNaN(lastSampleTime) && (now < lastSampleTime || now - lastSampleTime > StaleTimeout)) Clear();
			lastSampleTime = now;
			int n = samples.Count;
			if (n > 0 && now - samples[n - 1].Time < MinSampleInterval)
			{
				// Match the Python controller: retain the bucket timestamp, update its speed.
				samples[n - 1] = new Sample(samples[n - 1].Time, speed);
				return;
			}
			samples.Add(new Sample(now, speed));
			while (samples.Count > 2 && samples[1].Time < now - AccelWindow) samples.RemoveAt(0);
			n = samples.Count;
			if (n < 2) { Acceleration = 0.0; return; }
			double t0 = samples[0].Time, tMean = 0.0, vMean = 0.0;
			for (int i = 0; i < n; i++) { tMean += samples[i].Time - t0; vMean += samples[i].Speed; }
			tMean /= n; vMean /= n;
			double variance = 0.0, covariance = 0.0;
			for (int i = 0; i < n; i++)
			{
				double t = samples[i].Time - t0 - tMean;
				variance += t * t;
				covariance += t * (samples[i].Speed - vMean);
			}
			if (variance >= 1e-9) Acceleration = covariance / variance;
		}

		internal void Step(double target, double throttleCap, double brakeCap, double now)
		{
			double dt = double.IsNaN(lastStep) ? 0.0 : Clamp(now - lastStep, 0.0, 0.25);
			lastStep = now;
			if (samples.Count == 0 || now - lastSampleTime > StaleTimeout || now < lastSampleTime || double.IsNaN(target))
			{
				Throttle = Brake = HoldBrake = 0.0;
				return;
			}
			throttleCap = Clamp(throttleCap, 0.0, 1.0);
			brakeCap = Clamp(brakeCap, 0.0, 1.0);
			double error = target - samples[samples.Count - 1].Speed;
			double speedOver = -error, accel = Acceleration;
			double demand = (error - LeadTime * accel) / FullPowerError + HoldPower;
			double throttleGoal = Clamp(demand, 0.0, throttleCap);
			double brakeLead = BrakeLeadTime * accel;
			if (speedOver < 0.0) brakeLead = Math.Min(brakeLead, 0.0);
			double brakeError = speedOver + brakeLead - BrakeStartMargin;
			double brakeDemand = brakeError / FullBrakeOverspeed + HoldBrake;
			double brakeGoal = Clamp(brakeDemand, 0.0, brakeCap);
			bool steady = Math.Abs(accel) <= IntegralMaxAccel;

			if (dt > 0.0)
			{
				if (brakeGoal > 0.0 && brakeGoal < 0.3 && HoldBrake <= 0.05)
					HoldPower = Math.Max(0.0, HoldPower - BrakeUnwindRate * dt);
				else if (speedOver > 0.0 && speedOver <= 1.0)
					HoldPower = Math.Max(0.0, HoldPower - Ki * OvershootKiFactor * Math.Min(speedOver, 0.5) * dt);
				else if (error > 0.0 && brakeGoal <= 0.0 && steady && demand < throttleCap)
					HoldPower = Math.Min(MaxHoldPower, HoldPower + Ki * Math.Min(error, 1.0) * dt);
			}
			if (brakeGoal > 0.0)
			{
				if (steady && brakeDemand < brakeCap && dt > 0.0)
					HoldBrake = Clamp(HoldBrake + BrakeKi * brakeError * dt, 0.0, MaxHoldBrake);
				if (HoldBrake > 0.05 && dt > 0.0) HoldPower = Math.Max(0.0, HoldPower - 0.5 * dt);
			}
			else if (speedOver < -0.5) HoldBrake = 0.0;
			else if (dt > 0.0) HoldBrake = Math.Max(0.0, HoldBrake - 0.5 * dt);

			if (brakeGoal > 0.0)
			{
				if (Throttle > 0.0 && brakeGoal < LightBrake)
				{
					Throttle = MoveTowards(Throttle, 0.0, PowerRiseRate, PowerFallRate, dt);
					Brake = MoveTowards(Brake, 0.0, BrakeRiseRate, BrakeFallRate, dt);
				}
				else
				{
					Throttle = 0.0;
					Brake = MoveTowards(Brake, brakeGoal, BrakeRiseRate, BrakeFallRate, dt);
				}
			}
			else if (throttleGoal > 0.0)
			{
				Brake = 0.0;
				Throttle = MoveTowards(Throttle, throttleGoal, PowerRiseRate, PowerFallRate, dt);
			}
			else
			{
				Brake = MoveTowards(Brake, 0.0, BrakeRiseRate, BrakeFallRate, dt);
				Throttle = MoveTowards(Throttle, 0.0, PowerRiseRate, PowerFallRate, dt);
			}
			Throttle = Math.Min(Throttle, throttleCap);
			Brake = Math.Min(Brake, brakeCap);
		}

		/// <summary>Temporary speed envelope for a positive restriction, all quantities in SI units.</summary>
		internal static double ApproachSpeed(double nextLimit, double distance, double speed, double deceleration)
		{
			if (deceleration <= 0.0 || double.IsNaN(deceleration)) return double.PositiveInfinity;
			double usableDistance = Math.Max(0.0, distance - 1.5 * Math.Abs(speed));
			return Math.Sqrt(nextLimit * nextLimit + 2.0 * deceleration * usableDistance);
		}

		/// <summary>Automatic air brake: 0 = release, 1 = lap, 2 = service.
		/// Use measured cylinder pressure rather than treating the three positions as force notches.</summary>
		internal static int AirBrakePosition(double demand, double pressure)
		{
			const double pressureDeadband = 0.03;
			if (demand <= 0.0) return 0;
			if (pressure < demand - pressureDeadband) return 2;
			if (pressure > demand + pressureDeadband) return 0;
			return 1;
		}

		/// <summary>Map the analog demand onto notches, with a small hysteresis around each boundary.
		/// Never exceed the driver/wheelslip cap. Zero demand always releases the handle.</summary>
		internal static int ToNotch(double demand, int current, int maximum, int cap)
		{
			cap = Math.Max(0, Math.Min(cap, maximum));
			if (demand <= 0.0 || maximum <= 0 || cap == 0) return 0;
			current = Math.Max(0, Math.Min(current, cap));
			double desired = Clamp(demand, 0.0, 1.0) * maximum;
			const double hysteresis = 0.1; // notch units, not km/h or pedal fraction
			if (desired > current + 0.5 + hysteresis)
				return Math.Min(cap, (int)Math.Floor(desired + 0.5 - hysteresis));
			if (desired < current - 0.5 - hysteresis)
				return Math.Max(0, (int)Math.Ceiling(desired - 0.5 + hysteresis));
			return current;
		}
	}
}

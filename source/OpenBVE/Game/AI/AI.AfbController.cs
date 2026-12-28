using System;
using System.Collections.Generic;

namespace OpenBve
{
	internal static partial class Game
	{
		/// <summary>The tuning values of the AFB style power management used by the AI driver</summary>
		/// <remarks>
		/// Speeds are in km/h, accelerations in km/h/s, times in seconds.
		/// Power and brake demands are fractions of the usable handle range (0.0 to 1.0).
		/// </remarks>
		internal sealed class AfbTuning
		{
			// ---- power (traction) ------------------------------------------------

			/// <summary>The (predicted) speed shortfall in km/h that asks for 100 % power</summary>
			internal double FullPowerError = 6.0;
			/// <summary>How fast the holding power is learned, per (km/h * s) of error</summary>
			internal double Ki = 0.12;
			/// <summary>While slightly above the target speed, the holding power is un-learned this many times faster than it is learned</summary>
			internal double OvershootKiFactor = 3.0;
			/// <summary>Holding power lost per second when the brake has to step in lightly on level ground (the power was too high)</summary>
			internal double BrakeUnwindRate = 0.3;
			/// <summary>The upper limit of the learned holding power</summary>
			internal double MaxHoldPower = 0.8;
			/// <summary>Holding power / holding brake are only learned while the acceleration is below this (km/h/s)</summary>
			internal double IntegralMaxAccel = 0.5;
			/// <summary>Look-ahead in seconds of the power: the speed error is reduced by LeadTime * acceleration</summary>
			internal double LeadTime = 1.5;
			/// <summary>How fast the power demand may increase, in fractions per second</summary>
			internal double PowerRiseRate = 0.5;
			/// <summary>How fast the power demand may decrease, in fractions per second</summary>
			internal double PowerFallRate = 2.0;

			// ---- brake -----------------------------------------------------------

			/// <summary>The (predicted) overspeed in km/h that is tolerated before the brake starts</summary>
			internal double BrakeStartMargin = 0.3;
			/// <summary>The overspeed in km/h beyond the margin that asks for 100 % brake</summary>
			internal double FullBrakeOverspeed = 4.0;
			/// <summary>Look-ahead in seconds of the brake. Only applied at or above the target speed</summary>
			internal double BrakeLeadTime = 1.5;
			/// <summary>How fast the holding brake is learned on a descent, per (km/h * s) of overspeed</summary>
			internal double BrakeKi = 0.06;
			/// <summary>The upper limit of the learned holding brake</summary>
			internal double MaxHoldBrake = 0.8;
			/// <summary>How fast the brake demand may increase, in fractions per second</summary>
			internal double BrakeRiseRate = 1.5;
			/// <summary>How fast the brake demand may decrease, in fractions per second</summary>
			internal double BrakeFallRate = 2.0;

			// ---- planned braking (look-ahead requirement) ---------------------------

			/// <summary>How fast the planned brake demand is corrected by the measured deceleration (fraction per (fraction of error * s))</summary>
			internal double PlanKi = 0.6;
			/// <summary>The planned braking correction is limited to +/- this fraction</summary>
			internal double MaxPlanCorrection = 0.35;

			// ---- measurement ------------------------------------------------------

			/// <summary>The time in seconds over which the acceleration is estimated</summary>
			internal double AccelWindow = 1.0;
			/// <summary>Speed samples that arrive faster than this (seconds) are merged</summary>
			internal double MinSampleInterval = 0.02;
			/// <summary>Without a new speed sample for this long (seconds) both demands are released</summary>
			internal double StaleTimeout = 1.5;
		}

		/// <summary>The possible states of the AFB</summary>
		internal enum AfbState
		{
			/// <summary>No demand</summary>
			Idle,
			/// <summary>Power is demanded</summary>
			Traction,
			/// <summary>Neither power nor brake is demanded</summary>
			Coast,
			/// <summary>Brake is demanded</summary>
			Brake,
			/// <summary>No fresh speed information</summary>
			Stale
		}

		/// <summary>The braking requirement that comes from the route (stops, limit drops, signals, trains ahead)</summary>
		internal struct AfbPlan
		{
			/// <summary>The deceleration in m/s² that is required to meet the route constraints</summary>
			internal double RequiredDeceleration;
			/// <summary>Planned braking is inactive below this deceleration (m/s²): the train coasts above it</summary>
			internal double CruiseDeceleration;
			/// <summary>Planned braking is fully active above this deceleration (m/s²)</summary>
			internal double StartDeceleration;
			/// <summary>The maximum service brake deceleration in m/s²</summary>
			internal double MaximumServiceDeceleration;
		}

		/// <summary>The output of one AFB step</summary>
		internal struct AfbCommand
		{
			/// <summary>The power demand, 0.0 to 1.0</summary>
			internal double Power;
			/// <summary>The brake demand, 0.0 to 1.0</summary>
			internal double Brake;
			/// <summary>The state of the AFB</summary>
			internal AfbState State;
			/// <summary>The speed error (target - speed) in km/h</summary>
			internal double Error;
			/// <summary>The estimated acceleration in km/h/s</summary>
			internal double Accel;
			/// <summary>The learned holding power</summary>
			internal double HoldPower;
			/// <summary>The learned holding brake</summary>
			internal double HoldBrake;
			/// <summary>Whether the route is currently asking for the train to slow down</summary>
			internal bool PlannedSlowing;
			/// <summary>Whether the train is within the narrow band around the target speed and not changing speed</summary>
			internal bool Steady;
		}

		/// <summary>
		/// AFB (Automatische Fahr- und Bremssteuerung) style power management.
		/// Decides every cycle how much power or brake to ask for so that the train holds its target speed,
		/// and how much brake the route currently requires. Switching on and off is not part of this class.
		/// </summary>
		/// <remarks>
		/// The speed target acts as a speed LIMIT as well as a target: gas and brake share the job. Power demand is
		/// (predicted error / FullPowerError) + hold power, brake demand is
		/// (predicted overspeed - margin) / FullBrakeOverspeed + hold brake. The hold values are learned slowly and
		/// stand for the gradient and load. Power and brake are never demanded at the same time.
		/// A route requirement (planned deceleration) makes the brake follow that deceleration, with the measured
		/// deceleration correcting it.
		/// </remarks>
		internal sealed class AfbDriveController
		{
			/// <summary>Brake demands below this are 'light': power is faded out first instead of being cut</summary>
			private const double LightBrake = 0.15;

			private readonly AfbTuning tuning;
			private readonly List<double> sampleTimes = new List<double>();
			private readonly List<double> sampleSpeeds = new List<double>();
			private double lastSampleTime = double.NaN;
			private double accel;
			private double lastStep = double.NaN;
			private double holdPower;
			private double holdBrake;
			private double planHold;
			private bool planCoast;
			private double power;
			private double brake;

			internal AfbDriveController(AfbTuning t)
			{
				tuning = t ?? new AfbTuning();
			}

			/// <summary>The learned holding power (0.0 to 1.0)</summary>
			internal double HoldPower => holdPower;

			/// <summary>Forgets all handle state (the learned holding power can be kept)</summary>
			internal void Reset(double keepHoldPower)
			{
				power = 0.0;
				brake = 0.0;
				holdBrake = 0.0;
				planHold = 0.0;
				planCoast = false;
				lastStep = double.NaN;
				holdPower = Math.Max(0.0, Math.Min(keepHoldPower, tuning.MaxHoldPower));
			}

			/// <summary>Adds a speed sample</summary>
			/// <param name="now">The time in seconds</param>
			/// <param name="speedMs">The speed in m/s</param>
			internal void AddSample(double now, double speedMs)
			{
				if (sampleTimes.Count > 0 && now < sampleTimes[sampleTimes.Count - 1])
				{
					// time went backwards (e.g. a jump in the simulation): start over
					sampleTimes.Clear();
					sampleSpeeds.Clear();
					lastStep = double.NaN;
				}
				else if (sampleTimes.Count > 0 && now - sampleTimes[sampleTimes.Count - 1] > 2.0 * tuning.AccelWindow)
				{
					// a long gap (e.g. a station stop): the old samples say nothing about the present
					sampleTimes.Clear();
					sampleSpeeds.Clear();
					accel = 0.0;
				}
				double v = speedMs * 3.6;
				lastSampleTime = now;
				int n = sampleTimes.Count;
				if (n > 0 && now - sampleTimes[n - 1] < tuning.MinSampleInterval)
				{
					// too soon after the previous sample: keep only the newest value
					sampleSpeeds[n - 1] = v;
					return;
				}
				sampleTimes.Add(now);
				sampleSpeeds.Add(v);
				double horizon = now - tuning.AccelWindow;
				while (sampleTimes.Count > 2 && sampleTimes[1] < horizon)
				{
					sampleTimes.RemoveAt(0);
					sampleSpeeds.RemoveAt(0);
				}
				accel = EstimateAccel();
			}

			private double EstimateAccel()
			{
				int n = sampleTimes.Count;
				if (n < 2)
				{
					return 0.0;
				}
				double t0 = sampleTimes[0];
				double tMean = 0.0, vMean = 0.0;
				for (int i = 0; i < n; i++)
				{
					tMean += sampleTimes[i] - t0;
					vMean += sampleSpeeds[i];
				}
				tMean /= n;
				vMean /= n;
				double variance = 0.0, covariance = 0.0;
				for (int i = 0; i < n; i++)
				{
					double dt = sampleTimes[i] - t0 - tMean;
					variance += dt * dt;
					covariance += dt * (sampleSpeeds[i] - vMean);
				}
				return variance < 1e-9 ? accel : covariance / variance;
			}

			private static double Clamp(double value, double min, double max)
			{
				return value < min ? min : value > max ? max : value;
			}

			private static double MoveTowards(double value, double goal, double riseRate, double fallRate, double dt)
			{
				if (goal > value)
				{
					return Math.Min(goal, value + riseRate * dt);
				}
				return Math.Max(goal, value - fallRate * dt);
			}

			/// <summary>Runs one control step</summary>
			/// <param name="now">The time in seconds</param>
			/// <param name="targetSpeedMs">The speed to hold in m/s (may be infinity)</param>
			/// <param name="powerCap">The highest power demand that may be used now (0.0 to 1.0)</param>
			/// <param name="brakeCap">The highest brake demand that may be used now (0.0 to 1.0)</param>
			/// <param name="plan">The braking requirement of the route</param>
			internal AfbCommand Step(double now, double targetSpeedMs, double powerCap, double brakeCap, AfbPlan plan)
			{
				AfbTuning tn = tuning;
				double dt = double.IsNaN(lastStep) ? 0.0 : Clamp(now - lastStep, 0.0, 0.25);
				lastStep = now;
				powerCap = Clamp(powerCap, 0.0, 1.0);
				brakeCap = Clamp(brakeCap, 0.0, 1.0);

				AfbCommand result = new AfbCommand();
				if (sampleTimes.Count == 0 || now - lastSampleTime > tn.StaleTimeout)
				{
					power = 0.0;
					brake = 0.0;
					holdBrake = 0.0;
					result.State = AfbState.Stale;
					result.HoldPower = holdPower;
					return result;
				}

				double speed = sampleSpeeds[sampleSpeeds.Count - 1];
				double target = double.IsInfinity(targetSpeedMs) || double.IsNaN(targetSpeedMs) ? 1000.0 : targetSpeedMs * 3.6;
				double error = target - speed;
				double speedOver = -error;
				double a = accel;
				bool steady = Math.Abs(a) <= tn.IntegralMaxAccel;

				// ---- power demand -------------------------------------------------
				double predictedError = error - tn.LeadTime * a;
				double demand = predictedError / tn.FullPowerError + holdPower;
				double powerGoal = Clamp(demand, 0.0, powerCap);

				// ---- brake demand to hold the speed (speed limit) -----------------------
				// The look-ahead only counts at or above the target: on the way up to it the
				// power (with its own look-ahead) is in charge, so the brake does not cut the
				// power while the train is still below the target speed.
				double brakeLead = tn.BrakeLeadTime * a;
				if (speedOver < 0.0)
				{
					brakeLead = Math.Min(brakeLead, 0.0);
				}
				double brakeError = speedOver + brakeLead - tn.BrakeStartMargin;
				double brakeDemand = brakeError / tn.FullBrakeOverspeed + holdBrake;
				double speedBrakeGoal = brakeCap > 0.0 ? Clamp(brakeDemand, 0.0, brakeCap) : 0.0;

				// ---- planned braking (route requirement) --------------------------------
				bool planned = false;
				double planBrakeGoal = 0.0;
				double required = plan.RequiredDeceleration;
				if (required >= plan.CruiseDeceleration && required > 0.0)
				{
					planCoast = true;
				}
				else if (required < 0.85 * plan.CruiseDeceleration)
				{
					planCoast = false;
				}
				if (planCoast && plan.MaximumServiceDeceleration > 1e-6 && brakeCap > 0.0)
				{
					planned = true;
					double span = Math.Max(plan.StartDeceleration - plan.CruiseDeceleration, 1e-6);
					double s = Clamp((required - plan.CruiseDeceleration) / span, 0.0, 1.0);
					s = s * s * (3.0 - 2.0 * s);
					double feedForward = Math.Min(1.0, required / plan.MaximumServiceDeceleration);
					double measuredDecel = -a / 3.6;
					if (s >= 0.999 && dt > 0.0)
					{
						double decelError = (required - measuredDecel) / plan.MaximumServiceDeceleration;
						if (feedForward + planHold < brakeCap || decelError < 0.0)
						{
							planHold += tn.PlanKi * decelError * dt;
							planHold = Clamp(planHold, -tn.MaxPlanCorrection, tn.MaxPlanCorrection);
						}
					}
					planBrakeGoal = Clamp((feedForward + (s >= 0.999 ? planHold : 0.0)) * s, 0.0, brakeCap);
				}
				else
				{
					// no planned braking: the correction fades away
					if (planHold > 0.0)
					{
						planHold = Math.Max(0.0, planHold - 0.5 * dt);
					}
					else if (planHold < 0.0)
					{
						planHold = Math.Min(0.0, planHold + 0.5 * dt);
					}
				}

				// ---- hold power (power integrator) ---------------------------------------
				// If the brake has to step in lightly with no sustained descent behind it, the power
				// was too high: hold power is taken away at a fixed rate. Slightly above the target it
				// unwinds with the error. Below the target it learns upwards, but only while the power
				// is in charge, not at its ceiling and not during a fast speed change.
				if (dt > 0.0 && !planned)
				{
					if (speedBrakeGoal > 0.0 && speedBrakeGoal < 0.3 && holdBrake <= 0.05)
					{
						holdPower = Math.Max(0.0, holdPower - tn.BrakeUnwindRate * dt);
					}
					else if (speedOver > 0.0 && speedOver <= 1.0)
					{
						holdPower -= tn.Ki * tn.OvershootKiFactor * Math.Min(speedOver, 0.5) * dt;
						holdPower = Math.Max(0.0, holdPower);
					}
					else if (error > 0.0 && speedBrakeGoal <= 0.0 && steady && !(demand >= powerCap))
					{
						holdPower += tn.Ki * Math.Min(error, 1.0) * dt;
						holdPower = Math.Min(holdPower, tn.MaxHoldPower);
					}
				}

				// ---- hold brake (brake integrator) ---------------------------------------
				if (speedBrakeGoal > 0.0)
				{
					if (steady && brakeDemand < brakeCap && dt > 0.0)
					{
						holdBrake += tn.BrakeKi * brakeError * dt;
						holdBrake = Clamp(holdBrake, 0.0, tn.MaxHoldBrake);
					}
					if (holdBrake > 0.05 && dt > 0.0)
					{
						holdPower = Math.Max(0.0, holdPower - 0.5 * dt);
					}
				}
				else
				{
					if (speedOver < -0.5)
					{
						holdBrake = 0.0;
					}
					else if (dt > 0.0)
					{
						holdBrake = Math.Max(0.0, holdBrake - 0.5 * dt);
					}
				}

				// ---- outputs: never both, power is cut before the brake is applied -------
				double brakeGoal = Math.Max(speedBrakeGoal, planBrakeGoal);
				if (planned)
				{
					powerGoal = 0.0;
				}
				if (brakeGoal > 0.0)
				{
					if (power > 0.0 && brakeGoal < LightBrake && !planned)
					{
						// A light overspeed is first answered by taking power off, the brake waits.
						power = MoveTowards(power, 0.0, tn.PowerRiseRate, tn.PowerFallRate, dt);
						brake = MoveTowards(brake, 0.0, tn.BrakeRiseRate, tn.BrakeFallRate, dt);
					}
					else
					{
						power = 0.0;
						brake = MoveTowards(brake, brakeGoal, tn.BrakeRiseRate, tn.BrakeFallRate, dt);
					}
				}
				else if (powerGoal > 0.0)
				{
					brake = MoveTowards(brake, 0.0, tn.BrakeRiseRate, tn.BrakeFallRate, dt);
					if (brake <= 0.0)
					{
						power = MoveTowards(power, powerGoal, tn.PowerRiseRate, tn.PowerFallRate, dt);
					}
				}
				else
				{
					brake = MoveTowards(brake, 0.0, tn.BrakeRiseRate, tn.BrakeFallRate, dt);
					power = MoveTowards(power, 0.0, tn.PowerRiseRate, tn.PowerFallRate, dt);
				}
				power = Math.Min(power, powerCap);
				brake = Math.Min(brake, brakeCap);

				result.Power = power;
				result.Brake = brake;
				result.Error = error;
				result.Accel = a;
				result.HoldPower = holdPower;
				result.HoldBrake = holdBrake;
				result.PlannedSlowing = planned;
				result.Steady = Math.Abs(error) < 1.0 && steady;
				result.State = brake > 0.0 ? AfbState.Brake : power > 0.0 ? AfbState.Traction : AfbState.Coast;
				return result;
			}
		}

		/// <summary>Translates AFB demands (0.0 to 1.0) to handle positions</summary>
		internal static class AfbHandleMapper
		{
			/// <summary>The hysteresis, in notches, before the handle is moved to a neighbouring notch</summary>
			private const double NotchHysteresis = 0.25;

			/// <summary>Calculates the notch that follows from a demand, keeping the current notch until the demand has clearly moved away from it</summary>
			/// <param name="demand">The demand, 0.0 to 1.0</param>
			/// <param name="maximumNotch">The highest usable notch</param>
			/// <param name="currentNotch">The notch the handle is at now</param>
			internal static int TargetNotch(double demand, int maximumNotch, int currentNotch)
			{
				if (maximumNotch <= 0)
				{
					return 0;
				}
				double x = Clamp01(demand) * maximumNotch;
				int n = currentNotch;
				if (x >= currentNotch + 0.5 + NotchHysteresis)
				{
					n = (int)Math.Floor(x + 0.5 - NotchHysteresis);
				}
				else if (x <= currentNotch - 0.5 - NotchHysteresis)
				{
					n = (int)Math.Ceiling(x - 0.5 + NotchHysteresis);
				}
				return Math.Max(0, Math.Min(n, maximumNotch));
			}

			/// <summary>Chooses the state of an air brake handle so that the brake cylinder follows the demand</summary>
			/// <param name="demand">The brake demand, 0.0 to 1.0</param>
			/// <param name="pressureRatio">The brake cylinder pressure as a fraction of the service maximum pressure</param>
			/// <param name="currentState">The state the handle is in now (0 = Release, 1 = Lap, 2 = Service)</param>
			/// <returns>0 = Release, 1 = Lap, 2 = Service</returns>
			internal static int AirBrakeState(double demand, double pressureRatio, int currentState)
			{
				const double tolerance = 0.09;
				// Tiny demands do not move the handle at all: it takes a bit more to start braking than to stay braking
				double onThreshold = currentState == 0 ? 0.08 : 0.04;
				if (demand <= onThreshold && pressureRatio < 0.02)
				{
					return 0;
				}
				if (demand <= 0.02)
				{
					return 0;
				}
				if (pressureRatio < demand - tolerance)
				{
					return 2;
				}
				if (pressureRatio > demand + tolerance)
				{
					return 0;
				}
				return 1;
			}

			private static double Clamp01(double value)
			{
				return value < 0.0 ? 0.0 : value > 1.0 ? 1.0 : value;
			}
		}

		/// <summary>Moves an air brake handle so that the brake cylinder follows an AFB demand, without pulsing the handle faster than a driver would</summary>
		internal sealed class AfbAirBrakeStepper
		{
			private double lastChange = double.NegativeInfinity;
			/// <summary>The minimum time in seconds between two handle changes (unless the pressure is far off)</summary>
			internal readonly double MinimumDwell;

			internal AfbAirBrakeStepper(double minimumDwell)
			{
				MinimumDwell = minimumDwell;
			}

			/// <summary>Gets the next handle state</summary>
			/// <param name="demand">The brake demand, 0.0 to 1.0</param>
			/// <param name="pressureRatio">The brake cylinder pressure as a fraction of the service maximum pressure</param>
			/// <param name="currentState">The state the handle is in now (0 = Release, 1 = Lap, 2 = Service)</param>
			/// <param name="now">The time in seconds</param>
			/// <returns>0 = Release, 1 = Lap, 2 = Service</returns>
			internal int Next(double demand, double pressureRatio, int currentState, double now)
			{
				int target = AfbHandleMapper.AirBrakeState(demand, pressureRatio, currentState);
				if (target == currentState)
				{
					return currentState;
				}
				bool urgent = demand <= 0.02 || (target == 2 && pressureRatio < demand - 0.15) || (target == 0 && pressureRatio > demand + 0.15);
				if (urgent || now - lastChange >= MinimumDwell)
				{
					lastChange = now;
					return target;
				}
				return currentState;
			}
		}

		/// <summary>Moves a handle towards the notch an AFB demand asks for, one notch at a time like a driver would</summary>
		internal sealed class AfbNotchStepper
		{
			private double lastUp = double.NegativeInfinity;
			private double lastDown = double.NegativeInfinity;
			/// <summary>The minimum time in seconds between two steps up</summary>
			internal readonly double UpInterval;
			/// <summary>The minimum time in seconds between two steps down</summary>
			internal readonly double DownInterval;

			internal AfbNotchStepper(double upInterval, double downInterval)
			{
				UpInterval = upInterval;
				DownInterval = downInterval;
			}

			/// <summary>Gets the next notch</summary>
			/// <param name="demand">The demand, 0.0 to 1.0</param>
			/// <param name="maximumNotch">The highest usable notch</param>
			/// <param name="currentNotch">The notch the handle is at now</param>
			/// <param name="now">The time in seconds</param>
			internal int Next(double demand, int maximumNotch, int currentNotch, double now)
			{
				int target = AfbHandleMapper.TargetNotch(demand, maximumNotch, currentNotch);
				if (target > currentNotch)
				{
					if (now - lastUp >= UpInterval)
					{
						lastUp = now;
						return currentNotch + 1;
					}
				}
				else if (target < currentNotch)
				{
					if (now - lastDown >= DownInterval)
					{
						lastDown = now;
						return currentNotch - 1;
					}
				}
				return currentNotch;
			}
		}
	}
}

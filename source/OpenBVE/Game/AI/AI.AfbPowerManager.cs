using System;
using System.Collections.Generic;

namespace OpenBve
{
	/// <summary>The settings of one AFB instance. Speeds are in km/h, accelerations in km/h/s, times in seconds.
	/// The defaults are those of the Python cruise control, the driver replaces the ones that depend on the train.</summary>
	internal sealed class AfbTuning
	{
		/// <summary>What full power does (km/h/s)</summary>
		internal double GasStrength = 6.0;
		/// <summary>What full service braking does (km/h/s)</summary>
		internal double BrakeStrength = 10.0;
		/// <summary>The time the train takes to respond to its handles</summary>
		internal double ActuatorLag = 0.3;
		/// <summary>Wanted acceleration per km/h of speed error (1/s)</summary>
		internal double Response = 0.6;
		/// <summary>The strongest planned deceleration towards a lower set speed (km/h/s)</summary>
		internal double MaxDecel = 3.0;
		/// <summary>Braking for the route: extra braking per km/h/s that the train slows less than asked</summary>
		internal double RouteKp = 0.5;
		/// <summary>The same, building up over time (1/s), like stepping up notch by notch</summary>
		internal double RouteKi = 1.0;
		/// <summary>The time the road estimate takes to follow a change</summary>
		internal double RoadTime = 0.6;
		/// <summary>The road estimate slows down while the pedals are moving fast</summary>
		internal double TransientHold = 0.5;
		/// <summary>A set speed change counts as arrived within this (km/h)</summary>
		internal double ManeuverBand = 1.0;
		/// <summary>Per km/h beyond the band: how much slower the road is learned until then</summary>
		internal double ManeuverHold = 3.0;
		/// <summary>How many times faster the road is learned while running away from the set speed</summary>
		internal double RunawaySpeedup = 3.0;
		/// <summary>km/h off the set speed (and not coming back) before reacting more firmly</summary>
		internal double GuardMargin = 0.3;
		/// <summary>Extra reaction per km/h beyond the margin (1/s)</summary>
		internal double GuardGain = 3.0;
		/// <summary>How fast power may be added (km/h/s per s)</summary>
		internal double JerkUp = 4.0;
		/// <summary>How fast power is taken off, and the brake applied or released (km/h/s per s)</summary>
		internal double JerkDown = 8.0;
		/// <summary>The time looked ahead to see that the speed is about to run past the set speed</summary>
		internal double LookAheadTime = 0.5;
		/// <summary>The time over which the acceleration is estimated</summary>
		internal double AccelWindow = 0.4;
		/// <summary>Without a new speed sample for this long the handles are released</summary>
		internal double StaleTimeout = 1.0;
		/// <summary>Faster samples are merged</summary>
		internal double MinSampleInterval = 0.02;
	}

	/// <summary>AFB speed regulator: the power managing part of an AFB, ported from the Python cruise control.
	/// One instance per AI train.
	///
	/// There is one signed pedal effort, from full brake through zero to full power:
	///     wanted acceleration = response * (set speed - speed), or what the route asks for if that is lower
	///     road                = measured acceleration - what the power and brakes are doing
	///     effort              = wanted acceleration - road
	/// "road" is the gradient, curve drag, rolling resistance and any error in the assumed strengths.
	/// It is re-estimated all the time, and nothing accumulates the speed error, so nothing learned
	/// uphill is carried onto the flat.</summary>
	internal sealed class AfbPowerManager
	{
		/// <summary>Gaining speed at this rate (km/h/s) always counts as closing in on a higher set speed</summary>
		private const double ClosingAccel = 1.6;

		private struct Sample
		{
			internal readonly double Time, Value;
			internal Sample(double time, double value) { Time = time; Value = value; }
		}

		internal readonly AfbTuning Tuning = new AfbTuning();

		private readonly List<Sample> samples = new List<Sample>();
		private readonly List<Sample> history = new List<Sample>(); // what the pedals were doing, over the measuring window
		private double lastSampleTime = double.NaN;
		private double lastStep = double.NaN;
		private double effort;                       // signed effort being asked for (km/h/s)
		private double model;                        // the effort, delayed as the train delays it
		private double road = double.NaN;            // estimated road effect (km/h/s, negative = uphill / drag)
		private double previousTarget = double.NaN;
		private bool manoeuvre;                      // closing a gap the set speed (or a takeover) created
		private double manoeuvreSince;
		private double age;                          // time since the road estimate was started
		private double trim;                         // braking for the route: what has to be added to the asked deceleration
		private bool trimming;

		internal double Acceleration { get; private set; }
		internal double Road { get { return double.IsNaN(road) ? 0.0 : road; } }
		/// <summary>Requested power, 0 to 1</summary>
		internal double Throttle { get; private set; }
		/// <summary>Requested brake, 0 to 1</summary>
		internal double Brake { get; private set; }

		internal static double Clamp(double x, double min, double max)
		{
			return Math.Max(min, Math.Min(x, max));
		}

		/// <summary>Forget everything except the speed history, e.g. when something else had the handles.</summary>
		/// <param name="applied">What the handles are doing now (km/h/s, negative = braking)</param>
		internal void Takeover(double applied = 0.0)
		{
			effort = model = applied;
			history.Clear();
			lastStep = double.NaN;
			ForgetRoad();
			trimming = false;
			Throttle = Brake = 0.0;
		}

		/// <summary>Start the road estimate afresh, e.g. at a standstill, where it cannot be measured.</summary>
		internal void ForgetRoad()
		{
			road = double.NaN;
			previousTarget = double.NaN;
			manoeuvre = false;
			age = 0.0;
		}

		internal void Clear()
		{
			samples.Clear();
			lastSampleTime = double.NaN;
			Acceleration = 0.0;
			Takeover();
		}

		internal void AddSample(double speed, double now)
		{
			if (double.IsNaN(speed) || double.IsInfinity(speed) || double.IsNaN(now) || double.IsInfinity(now)) return;
			if (!double.IsNaN(lastSampleTime))
			{
				if (now < lastSampleTime)
				{
					Clear();
				}
				else if (now - lastSampleTime > Tuning.StaleTimeout)
				{
					samples.Clear();
					Acceleration = 0.0;
				}
			}
			lastSampleTime = now;
			int n = samples.Count;
			if (n > 0 && now - samples[n - 1].Time < Tuning.MinSampleInterval)
			{
				samples[n - 1] = new Sample(samples[n - 1].Time, speed);
				return;
			}
			samples.Add(new Sample(now, speed));
			while (samples.Count > 2 && samples[1].Time < now - Tuning.AccelWindow) samples.RemoveAt(0);
			n = samples.Count;
			if (n < 2) { Acceleration = 0.0; return; }
			double t0 = samples[0].Time, tMean = 0.0, vMean = 0.0;
			for (int i = 0; i < n; i++) { tMean += samples[i].Time - t0; vMean += samples[i].Value; }
			tMean /= n; vMean /= n;
			double variance = 0.0, covariance = 0.0;
			for (int i = 0; i < n; i++)
			{
				double t = samples[i].Time - t0 - tMean;
				variance += t * t;
				covariance += t * (samples[i].Value - vMean);
			}
			if (variance >= 1e-9) Acceleration = covariance / variance;
		}

		/// <summary>One control step</summary>
		/// <param name="target">The set speed in km/h</param>
		/// <param name="throttleCap">The highest usable power, 0 to 1</param>
		/// <param name="brakeCap">The highest usable brake, 0 to 1</param>
		/// <param name="now">Time in seconds</param>
		/// <param name="routeAccel">The highest acceleration the route allows (km/h/s), infinity if it does not ask for anything</param>
		/// <param name="applied">What the handles are really doing (km/h/s). NaN: assume they do what was asked</param>
		internal void Step(double target, double throttleCap, double brakeCap, double now,
			double routeAccel = double.PositiveInfinity, double applied = double.NaN)
		{
			AfbTuning tn = Tuning;
			double dt = double.IsNaN(lastStep) ? 0.0 : Clamp(now - lastStep, 0.0, 0.25);
			lastStep = now;
			if (samples.Count == 0 || now - lastSampleTime > tn.StaleTimeout || double.IsNaN(target))
			{
				effort = model = 0.0;
				history.Clear();
				lastStep = double.NaN;
				ForgetRoad();
				Throttle = Brake = 0.0;
				return;
			}
			throttleCap = Clamp(throttleCap, 0.0, 1.0);
			brakeCap = Clamp(brakeCap, 0.0, 1.0);
			double speed = samples[samples.Count - 1].Value;
			double accel = Acceleration;
			double error = target - speed;

			// what the handles are doing, as the speed measurement sees it
			double input = double.IsNaN(applied) ? effort : applied;
			model += (input - model) * (dt > 0.0 ? dt / (tn.ActuatorLag + dt) : 0.0);
			history.Add(new Sample(now, model));
			while (history.Count > 1 && history[0].Time < now - tn.AccelWindow) history.RemoveAt(0);
			double seen = 0.0;
			for (int i = 0; i < history.Count; i++) seen += history[i].Value;
			seen /= history.Count;

			// a new set speed starts a manoeuvre, which ends once the speed has nearly arrived
			if (double.IsNaN(previousTarget) || Math.Abs(target - previousTarget) > 0.01)
			{
				manoeuvre = true;
				manoeuvreSince = now;
				previousTarget = target;
			}
			if (Math.Abs(error) <= tn.ManeuverBand) manoeuvre = false;

			double wanted = Math.Max(-tn.MaxDecel, tn.Response * error);
			bool routeBraking = routeAccel < wanted; // the route, not the set speed, decides

			// estimate the road
			if (double.IsNaN(road))
			{
				// assume coasting until proven otherwise
				road = Math.Max(-1.5, Math.Min(accel, 0.0));
			}
			else if (dt > 0.0)
			{
				age += dt;
				double settle = Math.Min(tn.RoadTime, 0.3 + age * 0.5);
				settle *= 1.0 + tn.TransientHold * Math.Abs(input - model) / Math.Max(tn.ActuatorLag, 0.05);
				// running away from the set speed, or about to shoot past it
				bool runningAway = !routeBraking && (error - accel * tn.LookAheadTime) * accel < 0.0 && Math.Abs(accel) > 0.3;
				double needed = Math.Min(0.4 * tn.Response * Math.Abs(error), error > 0.0 ? ClosingAccel : 0.4 * tn.MaxDecel);
				bool onPlan = now - manoeuvreSince < 1.0 || (error * accel > 0.0 && Math.Abs(accel) > needed);
				if (runningAway)
				{
					settle /= Math.Max(tn.RunawaySpeedup, 1.0);
				}
				else if (!routeBraking && manoeuvre && onPlan && !(error > 0.0 && accel - seen > road))
				{
					// heavy handle use during its own manoeuvre would turn any error in the
					// assumed strengths into a phantom slope
					settle *= 1.0 + tn.ManeuverHold * Math.Max(0.0, Math.Abs(error) - tn.ManeuverBand);
				}
				road += (accel - seen - road) * (dt / (settle + dt));
			}

			// guard: the road pushed the speed off the set speed and it is not coming back
			double excess = Math.Abs(error) - tn.GuardMargin;
			if (excess > 0.0 && !manoeuvre && age > 2.0)
			{
				double away = error < 0.0 ? accel : -accel;
				double weight = Clamp((away + 0.6) / 0.6, 0.0, 1.0);
				double extra = tn.GuardGain * excess * weight;
				if (error < 0.0)
				{
					wanted = Math.Max(wanted - extra, -1.5 * tn.MaxDecel);
				}
				else
				{
					wanted += 0.5 * extra;
				}
			}
			if (routeAccel < wanted) wanted = routeAccel;

			// one signed effort, limited and rate limited
			double highest = tn.GasStrength * throttleCap, lowest = -tn.BrakeStrength * brakeCap;
			double goal = Clamp(wanted - road, lowest, highest);
			if (routeBraking && wanted < 0.0)
			{
				// Braking for the route is closed directly on the deceleration of the train, so that a brake
				// that is slower or weaker than expected gets more and more of the handle.
				double asked = Math.Max(wanted, -tn.BrakeStrength);
				double shortfall = accel - asked; // above 0: not slowing enough
				if (!trimming)
				{
					trimming = true;
					trim = Road; // carry over the known gradient and drag
				}
				else
				{
					trim = Clamp(trim + tn.RouteKi * shortfall * dt, -tn.BrakeStrength, tn.BrakeStrength);
				}
				goal = Clamp(asked - trim - tn.RouteKp * shortfall, lowest, highest);
			}
			else
			{
				trimming = false;
			}
			if (goal > effort)
			{
				effort = effort < 0.0
					? Math.Min(Math.Min(goal, 0.0), effort + tn.JerkDown * dt) // letting go of the brake is quick
					: Math.Min(goal, effort + tn.JerkUp * dt);                 // adding power is gentle
			}
			else
			{
				effort = Math.Max(goal, effort - tn.JerkDown * dt);
			}
			effort = Clamp(effort, lowest, highest);

			Throttle = Math.Max(0.0, effort) / tn.GasStrength;
			Brake = Math.Max(0.0, -effort) / tn.BrakeStrength;
		}

		/// <summary>What one restriction of the route allows right now. SI units (m, m/s, m/s²).</summary>
		/// <param name="speed">The present speed</param>
		/// <param name="targetSpeed">The speed the train must be down to (0 = stop)</param>
		/// <param name="distance">The distance to where that applies</param>
		/// <param name="deceleration">The deceleration to plan with</param>
		/// <param name="reactionTime">The time the brakes take to act</param>
		/// <param name="gain">How firmly the braking curve is followed (1/s)</param>
		/// <param name="braking">Set when the train is on or above the braking curve</param>
		/// <returns>The highest acceleration allowed (negative = brake)</returns>
		internal static double RouteAcceleration(double speed, double targetSpeed, double distance,
			double deceleration, double reactionTime, double gain, out bool braking)
		{
			if (targetSpeed <= 0.0 && distance <= 1.0 && speed < 0.3)
			{
				braking = true; // there: hold the train
				return double.NegativeInfinity;
			}
			double usable = distance - reactionTime * speed;
			double envelope = Math.Sqrt(targetSpeed * targetSpeed + 2.0 * deceleration * Math.Max(0.0, usable));
			braking = speed >= envelope && speed > targetSpeed;
			if (braking)
			{
				// the deceleration that still gets there; grows by itself if the train is not slowing enough
				double room = Math.Max(usable, targetSpeed > 0.0 ? Math.Max(10.0, speed) : 1.0);
				return -(speed * speed - targetSpeed * targetSpeed) / (2.0 * room);
			}
			// below the curve: close in on it, already easing into its deceleration
			double slope = usable > 0.0 && envelope > 0.0 ? deceleration * Math.Min(1.0, speed / envelope) : 0.0;
			return gain * (envelope - speed) - slope;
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

		/// <summary>Map the analog demand onto notches, with hysteresis around each boundary.
		/// Never exceed the driver/wheelslip cap. Zero demand always releases the handle.</summary>
		internal static int ToNotch(double demand, int current, int maximum, int cap)
		{
			cap = Math.Max(0, Math.Min(cap, maximum));
			if (demand <= 0.0 || maximum <= 0 || cap == 0) return 0;
			current = Math.Max(0, Math.Min(current, cap));
			double desired = Clamp(demand, 0.0, 1.0) * maximum;
			const double hysteresis = 0.2; // notch units
			if (desired > current + 0.5 + hysteresis)
				return Math.Min(cap, (int)Math.Floor(desired + 0.5 - hysteresis));
			if (desired < current - 0.5 - hysteresis)
				return Math.Max(0, (int)Math.Ceiling(desired - 0.5 + hysteresis));
			return current;
		}
	}
}

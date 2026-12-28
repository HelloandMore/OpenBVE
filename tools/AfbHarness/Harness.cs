// Drives the REAL SimpleHumanDriverAI class (original or patched source, depending on the build)
// against a simulated train, route and station. Prints one machine-readable line per run.
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using OpenBve;
using OpenBveApi.Routes;
using OpenBveApi.Trains;
using RouteManager2.Events;
using TrainManager.Car;
using TrainManager.Handles;
using TrainManager.Trains;

class PlantSpec
{
	public string Name;
	public int PowerNotches = 8, BrakeNotches = 8;
	public bool Air;
	public double A0 = 0.9, Vknee = 16.7, BrakeMax = 1.0;
	public double PowerDelay = 0.3, BrakeDelay = 0.2, TractionTau = 0.5, FillTau = 0.8, ReleaseTau = 0.6;
	public double AirFill = 0.35, AirRelease = 0.5;
	public double R0 = 0.005, R1 = 0.0002, R2 = 0.00002;
	public double LengthM = 80.0;
	public bool SingleHandle;
	public int SlipNotch = 99; public double SlipSpeed = 12.0;   // wheels slip at or above this power notch below this speed
}

class RouteSpec
{
	public List<KeyValuePair<double, double>> Limits = new List<KeyValuePair<double, double>>(); // pos, km/h
	public List<KeyValuePair<double, double>> Grades = new List<KeyValuePair<double, double>>();  // pos, m/s2 (+ downhill)
	public double StationAt = double.NaN;
	public double StartSpeedKmh;
	public double Duration = 200;
}

class RunResult
{
	public double MaxOverKmh, OverSeconds, MaxJerk, MaxDecel, MaxAccel, StopErr = double.NaN, StopTime = double.NaN;
	public double RmsHold;
	public int PowerChanges, BrakeChanges, BrakeApps, PowerBrakeReversals;
	public double MaxBrakeJump;     // largest brake notch increase within 0.5 s, as a fraction of the brake range ("sudden brake")
	public double TimeToLimit = double.NaN;
	public int SlipFrames; public bool BadValue;
}

static class Harness
{
	public static double Dt = 0.02;
	const double ElementLength = 25.0;

	public static string TraceTag = null;
	public static Dictionary<string, double> TuningOverrides = new Dictionary<string, double>();

	// Applies tuning overrides to the patched AI's AfbTuning by reflection (does nothing for the original AI)
	static void ApplyOverrides(object ai)
	{
		if (TuningOverrides.Count == 0) return;
		var flags = System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Public;
		var afbField = ai.GetType().GetField("afb", flags);
		if (afbField == null) return;
		object ctl = afbField.GetValue(ai);
		object tuning = ctl.GetType().GetField("tuning", flags).GetValue(ctl);
		foreach (var kv in TuningOverrides)
		{
			var f = tuning.GetType().GetField(kv.Key, flags);
			if (f == null) throw new Exception("unknown tuning " + kv.Key);
			f.SetValue(tuning, kv.Value);
		}
	}
	static RunResult Run(PlantSpec ps, RouteSpec rs, double holdFrom, double holdTo, double holdTargetKmh, string tag = null)
	{
		// ---- the train --------------------------------------------------------------
		TrainBase train = new TrainBase();
		train.Cars = new CarBase[4];
		for (int i = 0; i < 4; i++) train.Cars[i] = new CarBase();
		train.NumberOfCars = 4; train.DriverCar = 0;
		train.Handles.Power.MaximumNotch = train.Handles.Power.MaximumDriverNotch = ps.PowerNotches;
		train.Handles.Power.BrakeDriver = () => train.Handles.Brake.Driver;
		if (ps.SingleHandle) train.Handles.Power.HandleType = HandleType.SingleHandle;
		if (ps.Air) train.Handles.Brake = new AirBrakeHandle();
		else { train.Handles.Brake = new BrakeHandle(); train.Handles.Brake.MaximumNotch = train.Handles.Brake.MaximumDriverNotch = ps.BrakeNotches; }
		foreach (var c in train.Cars) c.CarBrake.Decel = (n, speed) => ps.BrakeMax;
		train.Specs.DoorOpenMode = DoorMode.Automatic;

		// ---- the route ---------------------------------------------------------------
		RouteStub route = new RouteStub();
		Program.CurrentRoute = route;
		Program.TrainManager = new TrainManagerHolder();
		Program.TrainManager.Trains.Add(train);
		double length = 12000.0;
		TrackStub track = new TrackStub { Elements = new TrackElement[(int)(length / ElementLength)] };
		for (int i = 0; i < track.Elements.Length; i++) track.Elements[i] = new TrackElement { StartingTrackPosition = i * ElementLength };
		route.Tracks[0] = track;
		foreach (var l in rs.Limits)
		{
			if (l.Key <= 0) continue;
			int e = (int)(l.Key / ElementLength);
			track.Elements[e].Events.Add(new LimitChangeEvent { NextSpeedLimit = l.Value / 3.6, TrackPositionDelta = l.Key - e * ElementLength });
		}
		if (!double.IsNaN(rs.StationAt))
		{
			StationStub st = new StationStub { OpenLeftDoors = true, Type = StationType.Normal };
			st.Stops = new[] { new StopPoint { TrackPosition = rs.StationAt, ForwardTolerance = 5.0, BackwardTolerance = 5.0 } };
			route.Stations = new[] { st };
			int e = (int)((rs.StationAt - 100.0) / ElementLength);
			track.Elements[e].Events.Add(new StationStartEvent { StationIndex = 0, TrackPositionDelta = (rs.StationAt - 100.0) - e * ElementLength });
		}

		Program.RandomNumberGenerator = new Random(7);
		Game.SimpleHumanDriverAI ai = new Game.SimpleHumanDriverAI(train, double.PositiveInfinity);
		ApplyOverrides(ai);

		// ---- plant state -----------------------------------------------------------------
		double pos = 200.0, v = rs.StartSpeedKmh / 3.6, torque = 0.0, ratio = 0.0, accel = 0.0;
		int powerActual = 0, brakeActual = 0;
		var pendP = new List<KeyValuePair<double, int>>();
		var pendB = new List<KeyValuePair<double, int>>();
		int lastPDriver = 0, lastBDriver = 0;
		RunResult r = new RunResult();
		double t = 0.0, smooth = 0.0, lastSmooth = 0.0, sumSq = 0.0; int nHold = 0;
		bool reached = false, stopped = false;
		int lastPwr = 0, lastBrk = 0;
		int lastDirection = 0; // +1 power, -1 brake
		double lastDirectionTime = -99;
		var brakeHist = new Queue<KeyValuePair<double, int>>();

		while (t < rs.Duration)
		{
			// limit at the front of the train
			double lim = double.PositiveInfinity;
			foreach (var l in rs.Limits) if (l.Key <= pos) lim = l.Value / 3.6;
			train.CurrentRouteLimit = lim;
			double grade = 0.0;
			foreach (var g in rs.Grades) if (g.Key <= pos) grade = g.Value;

			// station state (the part of the game that is not under test)
			if (!double.IsNaN(rs.StationAt) && pos >= rs.StationAt - 100.0 && train.StationState != TrainStopState.Completed)
			{
				train.Station = 0;
				if (train.StationState != TrainStopState.Boarding) train.StationState = TrainStopState.Pending;
			}

			// delayed handle effects
			int pd = train.Handles.Power.Driver, bd = train.Handles.Brake.Driver;
			if (pd != lastPDriver) { pendP.Add(new KeyValuePair<double, int>(t + ps.PowerDelay, pd)); lastPDriver = pd; }
			if (bd != lastBDriver && !ps.Air) { pendB.Add(new KeyValuePair<double, int>(t + ps.BrakeDelay, bd)); lastBDriver = bd; }
			while (pendP.Count > 0 && pendP[0].Key <= t) { powerActual = pendP[0].Value; pendP.RemoveAt(0); }
			while (pendB.Count > 0 && pendB[0].Key <= t) { brakeActual = pendB[0].Value; pendB.RemoveAt(0); }

			torque += (powerActual / (double)ps.PowerNotches - torque) * Math.Min(1.0, Dt / ps.TractionTau);
			if (ps.Air)
			{
				if (bd == 2) ratio = Math.Min(1.0, ratio + ps.AirFill * Dt);
				else if (bd == 0) ratio = Math.Max(0.0, ratio - ps.AirRelease * Dt);
			}
			else
			{
				double target = brakeActual / (double)ps.BrakeNotches;
				ratio += (target - ratio) * Math.Min(1.0, Dt / (target > ratio ? ps.FillTau : ps.ReleaseTau));
			}
			double tractive = ps.A0 * torque * Math.Min(1.0, ps.Vknee / Math.Max(v, 0.1));
			double resist = v > 0.0 ? ps.R0 + ps.R1 * v + ps.R2 * v * v : 0.0;
			double a = tractive - resist + grade;
			if (v > 0.0) a -= ratio * ps.BrakeMax;
			double nv = Math.Max(0.0, v + a * Dt);
			accel = (nv - v) / Dt;
			v = nv;
			pos += v * Dt;
			t += Dt;

			// feed the train object the way the game does
			train.CurrentSpeed = v;
			foreach (var c in train.Cars) c.CurrentSpeed = v;
			train.FrontCarTrackPosition = pos;
			train.RearCarTrackPosition = pos - ps.LengthM;
			train.Cars[0].FrontAxle.Follower.LastTrackElement = Math.Min((int)(pos / ElementLength), track.Elements.Length - 1);
			train.Cars[0].FrontAxle.Follower.TrackIndex = 0;
			train.Cars[0].FrontAxle.Follower.TrackPosition = pos;
			train.Specs.CurrentAverageAcceleration = accel;
			train.Handles.Power.Actual = powerActual;
			train.Handles.Brake.Actual = ps.Air ? (ratio > 0.02 ? 1 : 0) : brakeActual;
			train.Cars[0].CarBrake.brakeCylinder.CurrentPressure = ratio * train.Cars[0].CarBrake.brakeCylinder.ServiceMaximumPressure;
			if (!double.IsNaN(rs.StationAt)) train.StationDistanceToStopPoint = rs.StationAt - pos;
			route.SecondsSinceMidnight = 1000.0 + t;

			train.Cars[0].FrontAxle.CurrentWheelSlip = powerActual >= ps.SlipNotch && v < ps.SlipSpeed;
			if (train.Cars[0].FrontAxle.CurrentWheelSlip) r.SlipFrames++;
			ai.Trigger(Dt);
			if (double.IsNaN(v) || double.IsNaN(train.Handles.Power.Driver) || train.Handles.Power.Driver < 0 || train.Handles.Power.Driver > ps.PowerNotches || train.Handles.Brake.Driver < 0) r.BadValue = true;
			if (tag != null && tag == TraceTag && ((int)Math.Round(t / Dt)) % 50 == 0)
				Console.WriteLine(string.Format(CultureInfo.InvariantCulture, "T|{0:0}|pos {1:0}|v {2:0.0}|P {3}|B {4}|ratio {5:0.00}|st {6}|dist {7:0}", t, pos, v * 3.6, train.Handles.Power.Driver, train.Handles.Brake.Driver, ratio, train.StationState, (rs.StationAt - pos)));

			// ---- metrics -------------------------------------------------------------------
			double limKmh = lim * 3.6;
			double over = v * 3.6 - limKmh;
			if (!double.IsInfinity(limKmh) && over > r.MaxOverKmh) r.MaxOverKmh = over;
			if (!double.IsInfinity(limKmh) && over > 0.5) r.OverSeconds += Dt;
			smooth += (accel - smooth) * Dt / 0.3;
			double jerk = (smooth - lastSmooth) / Dt; lastSmooth = smooth;
			if (t > 2.0 && Math.Abs(jerk) > r.MaxJerk) r.MaxJerk = Math.Abs(jerk);
			if (-smooth > r.MaxDecel) r.MaxDecel = -smooth;
			if (smooth > r.MaxAccel) r.MaxAccel = smooth;
			int pw = train.Handles.Power.Driver, bk = train.Handles.Brake.Driver;
			if (pw != lastPwr) { r.PowerChanges++; lastPwr = pw; }
			if (bk != lastBrk) { r.BrakeChanges++; if (lastBrk == 0) r.BrakeApps++; lastBrk = bk; }
			int dir = pw > 0 ? 1 : bk > 0 ? -1 : 0;
			if (dir != 0)
			{
				if (lastDirection != 0 && dir != lastDirection && t - lastDirectionTime < 4.0) r.PowerBrakeReversals++;
				lastDirection = dir; lastDirectionTime = t;
			}
			brakeHist.Enqueue(new KeyValuePair<double, int>(t, bk));
			while (brakeHist.Count > 0 && t - brakeHist.Peek().Key > 0.5) brakeHist.Dequeue();
			if (!ps.Air)
			{
				int minB = brakeHist.Min(x => x.Value);
				double jump = (bk - minB) / (double)ps.BrakeNotches;
				if (jump > r.MaxBrakeJump) r.MaxBrakeJump = jump;
			}
			if (t >= holdFrom && t < holdTo) { double e = v * 3.6 - holdTargetKmh; sumSq += e * e; nHold++; }
			if (!reached && holdTargetKmh > 0 && v * 3.6 >= holdTargetKmh - 1.0) { reached = true; r.TimeToLimit = t; }
			if (!double.IsNaN(rs.StationAt) && !stopped && v < 0.005 && t > 5.0)
			{
				stopped = true; r.StopErr = rs.StationAt - pos; r.StopTime = t;
				break;
			}
		}
		if (nHold > 0) r.RmsHold = Math.Sqrt(sumSq / nHold);
		return r;
	}

	static PlantSpec Emu() { return new PlantSpec { Name = "EMU" }; }
	static PlantSpec Loco()
	{
		return new PlantSpec { Name = "Loco", PowerNotches = 5, BrakeNotches = 7, A0 = 0.35, Vknee = 12.0, BrakeMax = 0.6, PowerDelay = 0.8, BrakeDelay = 0.5, TractionTau = 1.5, FillTau = 2.2, ReleaseTau = 2.0, R0 = 0.010, R1 = 0.0004, R2 = 0.00003, LengthM = 200 };
	}
	static PlantSpec AirEmu()
	{
		return new PlantSpec { Name = "AirEMU", PowerNotches = 8, Air = true, A0 = 0.8, Vknee = 15.0, BrakeMax = 0.9, PowerDelay = 0.4, TractionTau = 0.7, AirFill = 0.30, AirRelease = 0.40 };
	}

	static void Print(string plant, string scen, RunResult r)
	{
		Console.WriteLine(string.Format(CultureInfo.InvariantCulture,
			"RESULT|{0}|{1}|maxOver={2:0.00}|overSec={3:0.0}|rms={4:0.00}|tLim={5:0.0}|pwrChg={6}|brkChg={7}|brkApps={8}|reversals={9}|brakeJump={10:0.00}|jerk={11:0.00}|maxDec={12:0.00}|maxAcc={13:0.00}|stopErr={14:0.0}|stopT={15:0.0}|slip={16}|bad={17}",
			plant, scen, r.MaxOverKmh, r.OverSeconds, r.RmsHold, r.TimeToLimit, r.PowerChanges, r.BrakeChanges, r.BrakeApps, r.PowerBrakeReversals, r.MaxBrakeJump, r.MaxJerk, r.MaxDecel, r.MaxAccel, r.StopErr, r.StopTime, r.SlipFrames, r.BadValue));
	}

	static int Main(string[] args)
	{
		string only = args.FirstOrDefault(a => a.StartsWith("-p="));
		TraceTag = args.FirstOrDefault(a => a.StartsWith("-t="))?.Substring(3);
		foreach (string a in args) if (!a.StartsWith("-") && a.Contains("=")) { var kv = a.Split('='); TuningOverrides[kv[0]] = double.Parse(kv[1], CultureInfo.InvariantCulture); }
		string dtArg = args.FirstOrDefault(a => a.StartsWith("-dt="));
		if (dtArg != null) Dt = double.Parse(dtArg.Substring(4), CultureInfo.InvariantCulture);
		string scen = args.FirstOrDefault(a => a.StartsWith("-s="))?.Substring(3);
		foreach (var make in new Func<PlantSpec>[] { Emu, Loco, AirEmu })
		{
			PlantSpec ps = make();
			if (only != null && only.Substring(3) != ps.Name) continue;

			if (scen == null || scen.Contains("A")) // A: accelerate 0 -> 80 and hold
			{
				RouteSpec rs = new RouteSpec { Duration = 300 };
				rs.Limits.Add(new KeyValuePair<double, double>(0, 80));
				Print(ps.Name, "A hold80", Run(ps, rs, 180, 300, 80, ps.Name + "A"));
			}
			if (scen == null || scen.Contains("B")) // B: gradients at 80 (uphill, steep downhill)
			{
				RouteSpec rs = new RouteSpec { Duration = 360, StartSpeedKmh = 80 };
				rs.Limits.Add(new KeyValuePair<double, double>(0, 80));
				double s = 80 / 3.6;
				rs.Grades.Add(new KeyValuePair<double, double>(200 + s * 60, -0.20));
				rs.Grades.Add(new KeyValuePair<double, double>(200 + s * 140, 0.0));
				rs.Grades.Add(new KeyValuePair<double, double>(200 + s * 180, 0.30));
				rs.Grades.Add(new KeyValuePair<double, double>(200 + s * 260, 0.0));
				Print(ps.Name, "B grades", Run(ps, rs, 300, 360, 80));
			}
			if (scen == null || scen.Contains("C")) // C: limit drop 100 -> 60 then raise to 100
			{
				RouteSpec rs = new RouteSpec { Duration = 260, StartSpeedKmh = 100 };
				rs.Limits.Add(new KeyValuePair<double, double>(0, 100));
				rs.Limits.Add(new KeyValuePair<double, double>(2200, 60));
				rs.Limits.Add(new KeyValuePair<double, double>(4000, 100));
				Print(ps.Name, "C limits", Run(ps, rs, 0, 0, 0));
			}
			if (scen == null || scen.Contains("D")) // D: station stop from 90 km/h
			{
				RouteSpec rs = new RouteSpec { Duration = 300, StartSpeedKmh = 90, StationAt = 3200 };
				rs.Limits.Add(new KeyValuePair<double, double>(0, 90));
				Print(ps.Name, "D station", Run(ps, rs, 0, 0, 0, ps.Name + "D"));
			}
		}

		// extra scenarios that exercise the glue code: single handle, no limit, wheelslip
		{
			PlantSpec sh = Emu(); sh.Name = "EMU-single"; sh.SingleHandle = true;
			if (only == null || only.Substring(3) == sh.Name)
			{
				if (scen == null || scen.Contains("E"))
				{
					RouteSpec rs = new RouteSpec { Duration = 300 }; rs.Limits.Add(new KeyValuePair<double, double>(0, 80));
					Print(sh.Name, "A hold80", Run(sh, rs, 180, 300, 80));
					RouteSpec rd = new RouteSpec { Duration = 300, StartSpeedKmh = 90, StationAt = 3200 }; rd.Limits.Add(new KeyValuePair<double, double>(0, 90));
					Print(sh.Name, "D station", Run(sh, rd, 0, 0, 0));
				}
			}
			PlantSpec sl = Emu(); sl.Name = "EMU-slippery"; sl.SlipNotch = 6; sl.SlipSpeed = 10.0;
			if (only == null || only.Substring(3) == sl.Name)
			{
				if (scen == null || scen.Contains("G"))
				{
					RouteSpec rs = new RouteSpec { Duration = 120 }; rs.Limits.Add(new KeyValuePair<double, double>(0, 80));
					Print(sl.Name, "A hold80", Run(sl, rs, 90, 120, 80));
				}
			}
			PlantSpec nl = Emu(); nl.Name = "EMU-nolimit";
			if (only == null || only.Substring(3) == nl.Name)
			{
				if (scen == null || scen.Contains("F"))
				{
					RouteSpec rs = new RouteSpec { Duration = 150 };
					Print(nl.Name, "F nolimit", Run(nl, rs, 0, 0, 0));
					RouteSpec rd = new RouteSpec { Duration = 300, StartSpeedKmh = 60, StationAt = 3200 };
					Print(nl.Name, "D station", Run(nl, rd, 0, 0, 0));
				}
			}
		}
		return 0;
	}
}

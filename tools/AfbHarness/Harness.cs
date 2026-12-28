// Drives the REAL SimpleHumanDriverAI against a simulated train, track, signal and station.
//   dotnet run -c Release                 all scenarios, one line each
//   dotnet run -c Release -- -t=EMU:red   time series of one run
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

class Plant
{
	public string Name;
	public int PowerNotches = 8, BrakeNotches = 8;
	public bool Air, SingleHandle;
	public int SlipNotch = 99;   // wheels slip from this power notch up, below 36 km/h
	public double A0 = 0.9, Vknee = 16.7, BrakeMax = 1.0;
	public double PowerDelay = 0.3, BrakeDelay = 0.2, TractionTau = 0.5, FillTau = 0.8, ReleaseTau = 0.6;
	public double AirFill = 0.35, AirRelease = 0.5;
	public double R0 = 0.005, R1 = 0.0002, R2 = 0.00002;

	// Game = brake physics as in TrainManager (ElectricCommandBrake with BVE train.dat defaults)
	public bool Game;
	public int BrakeType;                 // electropneumatic: 0 none (electric adds to air), 1 lock-out, 2 delay-filling
	public int MotorCars = 2;             // of 4
	public bool DriverMotor;              // whether the driver's car has motors
	public double ControlSpeed;           // km/h below which there is no electric braking
	public double LoadFactor = 1.0;       // empty mass / current mass
}

class Scenario
{
	public string Name;
	public double StartKmh = 90, LimitKmh = 90, Duration = 240, Grade;
	public double DropAt = double.NaN, DropKmh;
	public double SignalAt = double.NaN;
	public double GreenAfterStop = double.NaN;   // s after first standing
	public double GreenAtDistance = double.NaN;  // m before the signal, while still approaching
	public double StationAt = double.NaN;
	public double TrainAt = double.NaN;     // rear end of a train standing ahead
}

static class Harness
{
	const double Dt = 0.02, Element = 25.0, Start = 200.0;

	static readonly Dictionary<string, double> Overrides = new Dictionary<string, double>();

	static string Run(Plant ps, Scenario sc, bool trace)
	{
		var train = new TrainBase { Cars = new CarBase[4], NumberOfCars = 4, DriverCar = 0, IsPlayerTrain = true };
		for (int i = 0; i < 4; i++) train.Cars[i] = new CarBase();
		foreach (var c in train.Cars) c.TractionModel.MaximumPossibleAcceleration = ps.A0;
		train.Handles.Power.MaximumNotch = train.Handles.Power.MaximumDriverNotch = ps.PowerNotches;
		train.Handles.Power.BrakeDriver = () => train.Handles.Brake.Driver;
		if (ps.Air) train.Handles.Brake = new AirBrakeHandle();
		else { train.Handles.Brake = new BrakeHandle(); train.Handles.Brake.MaximumNotch = train.Handles.Brake.MaximumDriverNotch = ps.BrakeNotches; }
		// like the game with BVE trains: one braking curve for all notches
		foreach (var c in train.Cars) c.CarBrake.Decel = (n, speed) => ps.BrakeMax;
		train.Specs.DoorOpenMode = DoorMode.Automatic;
		var motor = new bool[4];
		for (int i = 0; i < 4; i++) motor[i] = ps.DriverMotor ? i < ps.MotorCars : i >= 4 - ps.MotorCars;
		var cyl = new double[4]; var motorAcc = new double[4];
		const double Service = 440000.0, Tolerance = 5000.0;
		double motorDecel = Math.Sqrt(ps.A0 * ps.BrakeMax);   // as the train.dat parser does
		if (ps.Game)
			for (int i = 0; i < 4; i++)
			{
				train.Cars[i].TractionModel.ProvidesPower = motor[i];
				train.Cars[i].CarBrake.motorDeceleration = motorDecel;
				train.Cars[i].CarBrake.brakeControlSpeed = ps.ControlSpeed / 3.6;
				train.Cars[i].CarBrake.brakeCylinder.ServiceMaximumPressure = Service;
				train.Cars[i].CarBrake.brakeCylinder.EmergencyMaximumPressure = Service;
			}

		var route = new RouteStub();
		Program.CurrentRoute = route;
		Program.TrainManager = new TrainManagerHolder();
		Program.TrainManager.Trains.Add(train);
		var track = new TrackStub { Elements = new TrackElement[600] };
		for (int i = 0; i < track.Elements.Length; i++) track.Elements[i] = new TrackElement { StartingTrackPosition = i * Element };
		route.Tracks[0] = track;
		Action<double, GeneralEvent> add = (at, ev) => { int e = (int)(at / Element); ev.TrackPositionDelta = at - e * Element; track.Elements[e].Events.Add(ev); };

		Section signal = null;
		if (!double.IsNaN(sc.DropAt)) add(sc.DropAt, new LimitChangeEvent { NextSpeedLimit = sc.DropKmh / 3.6 });
		if (!double.IsNaN(sc.SignalAt))
		{
			signal = new Section { Aspects = new[] { new SectionAspect { Speed = 0.0 }, new SectionAspect { Speed = double.PositiveInfinity } } };
			route.Sections = new[] { new Section { Aspects = new[] { new SectionAspect { Speed = double.PositiveInfinity } } }, signal };
			add(sc.SignalAt, new SectionChangeEvent { PreviousSectionIndex = 0, NextSectionIndex = 1 });
		}
		if (!double.IsNaN(sc.StationAt))
		{
			var st = new StationStub { OpenLeftDoors = true, Type = StationType.Normal };
			st.Stops = new[] { new StopPoint { TrackPosition = sc.StationAt, ForwardTolerance = 5.0, BackwardTolerance = 5.0 } };
			route.Stations = new[] { st };
			add(sc.StationAt - 100.0, new StationStartEvent { StationIndex = 0 });
		}

		if (ps.SingleHandle) train.Handles.Power.HandleType = HandleType.SingleHandle;
		if (!double.IsNaN(sc.TrainAt))
		{
			var other = new TrainBase { Cars = new[] { new CarBase() } };
			other.Cars[0].RearAxle.Follower.TrackPosition = sc.TrainAt + 10.0;   // car length 20 m
			Program.TrainManager.Trains.Add(other);
		}

		Program.RandomNumberGenerator = new Random(7);
		var ai = new Game.SimpleHumanDriverAI(train, double.PositiveInfinity);

		var flags = System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Public;
		object ctl = ai.GetType().GetField("afb", flags).GetValue(ai);
		var tuningField = ctl.GetType().GetField("Tuning", flags);
		foreach (var kv in Overrides)
		{
			object tuning = tuningField.GetValue(ctl);
			tuning.GetType().GetField(kv.Key, flags).SetValue(tuning, kv.Value);
		}

		double pos = Start, v = sc.StartKmh / 3.6, torque = 0, ratio = 0, smooth = 0, last = 0, t = 0;
		int powerActual = 0, brakeActual = 0, lastP = 0, lastB = 0, lastPd = 0, lastBd = 0;
		var pendP = new Queue<KeyValuePair<double, int>>(); var pendB = new Queue<KeyValuePair<double, int>>();
		// metrics
		double maxDec = 0, maxJerk = 0, over = 0, atDrop = double.NaN, stopGap = double.NaN, stopT = double.NaN, greenT = double.NaN, goT = double.NaN, limT = double.NaN;
		double stationErr = double.NaN, stationDone = double.NaN, minSpeedAfterGreen = double.PositiveInfinity, ebTime = 0, brakeStart = double.NaN;
		int restarts = 0, pwrChg = 0, brkChg = 0; bool standing = false, passedRed = false, green = false, passed = false;

		while (t < sc.Duration)
		{
			double limit = sc.LimitKmh / 3.6;
			if (!double.IsNaN(sc.DropAt) && pos >= sc.DropAt) limit = sc.DropKmh / 3.6;
			train.CurrentRouteLimit = limit;

			if (signal != null)
			{
				if (!green && ((!double.IsNaN(stopT) && !double.IsNaN(sc.GreenAfterStop) && t - stopT >= sc.GreenAfterStop)
					|| (!double.IsNaN(sc.GreenAtDistance) && sc.SignalAt - pos <= sc.GreenAtDistance)))
				{
					green = true; greenT = t; signal.CurrentAspect = 1;
				}
				if (!passed && pos >= sc.SignalAt)
				{
					passed = true; train.CurrentSectionLimit = signal.Aspects[signal.CurrentAspect].Speed;
					if (!green) passedRed = true;
				}
				if (train.CurrentSectionLimit == 0.0 && train.Handles.EmergencyBrake.Driver && v < 0.03) train.CurrentSectionLimit = 6.944;
			}
			if (!double.IsNaN(sc.StationAt))
			{
				if (pos >= sc.StationAt - 100.0 && train.StationState != TrainStopState.Completed) { train.Station = 0; train.StationState = TrainStopState.Pending; }
				if (train.StationState == TrainStopState.Pending && v == 0.0 && Math.Abs(sc.StationAt - pos) < 5.0)
				{
					if (double.IsNaN(stationDone)) { stationDone = t; stationErr = sc.StationAt - pos; }
					if (t - stationDone > 8.0) { train.StationState = TrainStopState.Completed; train.LastStation = 0; greenT = t; green = true; }
				}
				if (train.StationState == TrainStopState.Completed && pos > sc.StationAt + 5.0) train.Station = -1;
				train.StationDistanceToStopPoint = sc.StationAt - pos;
			}

			// handles -> train, with the delays of the real hardware
			int pd = train.Handles.Power.Driver, bd = train.Handles.Brake.Driver;
			if (pd != lastPd) { pendP.Enqueue(new KeyValuePair<double, int>(t + ps.PowerDelay, pd)); lastPd = pd; }
			if (bd != lastBd && !ps.Air) { pendB.Enqueue(new KeyValuePair<double, int>(t + ps.BrakeDelay, bd)); lastBd = bd; }
			while (pendP.Count > 0 && pendP.Peek().Key <= t) powerActual = pendP.Dequeue().Value;
			while (pendB.Count > 0 && pendB.Peek().Key <= t) brakeActual = pendB.Dequeue().Value;
			torque += (powerActual / (double)ps.PowerNotches - torque) * Math.Min(1.0, Dt / ps.TractionTau);
			if (ps.Air)
			{
				if (bd == 2) ratio = Math.Min(1.0, ratio + ps.AirFill * Dt);
				else if (bd == 0) ratio = Math.Max(0.0, ratio - ps.AirRelease * Dt);
			}
			else
			{
				double goal = brakeActual / (double)ps.BrakeNotches;
				ratio += (goal - ratio) * Math.Min(1.0, Dt / (goal > ratio ? ps.FillTau : ps.ReleaseTau));
			}
			bool eb = train.Handles.EmergencyBrake.Driver;
			if (eb) { ebTime += Dt; ratio = Math.Min(1.3, ratio + 1.5 * Dt); torque = 0; }
			double a = ps.A0 * torque * Math.Min(1.0, ps.Vknee / Math.Max(v, 0.1));
			a += sc.Grade - (v > 0 ? ps.R0 + ps.R1 * v + ps.R2 * v * v : 0);
			double braking = ratio * ps.BrakeMax;
			if (ps.Game)
			{
				double notch = brakeActual / (double)ps.BrakeNotches, drive = 0, friction = 0;
				for (int i = 0; i < 4; i++)
				{
					bool electric = !eb && v >= ps.ControlSpeed / 3.6;
					double target = eb ? Service : notch * Service;
					if (motor[i] && !eb && v > ps.ControlSpeed / 3.6)
					{
						if (ps.BrakeType == 1) target = 0;
						if (ps.BrakeType == 2) { double d = notch * ps.BrakeMax - motorDecel; target = d > 0 ? Math.Min(1.0, d / ps.BrakeMax) * Service : 0; }
					}
					Func<double, double, double> rate = (r, factor) => { r = 1.0 - Math.Max(0, Math.Min(1, r)); return 1.5 * factor * (1.01 - r * r); };
					if (cyl[i] > target + Tolerance || target == 0) cyl[i] -= Math.Min(cyl[i], rate(cyl[i] / Service, 200000.0 * Dt));
					else if (cyl[i] + Tolerance < target)
					{
						double d = target - cyl[i];
						cyl[i] += 0.5 * Math.Min(d, rate(d / Service, 2.0 * (eb ? 300000.0 : 90000.0) * Dt));
					}
					friction += cyl[i] / Service * ps.BrakeMax / 4;
					double want = motor[i] ? ps.A0 * torque * Math.Min(1.0, ps.Vknee / Math.Max(v, 0.1)) * 4 / ps.MotorCars : 0;
					if (motor[i] && electric && brakeActual > 0) want = -notch * motorDecel;
					motorAcc[i] += Math.Max(-10.0 * Dt, Math.Min(10.0 * Dt, want - motorAcc[i]));
					drive += motorAcc[i] / 4;
				}
				a = drive * ps.LoadFactor + sc.Grade - (v > 0 ? ps.R0 + ps.R1 * v + ps.R2 * v * v : 0);
				braking = friction * ps.LoadFactor;
				if (a < 0) { braking -= a; a = 0; }
				ratio = cyl[0] / Service;
			}
			double nv;
			if (v > 0) nv = Math.Max(0.0, v + (a - braking) * Dt);
			else nv = a > braking ? (a - braking) * Dt : 0.0;   // brakes hold a standing train
			double accel = (nv - v) / Dt;
			if (v > 0.05 && nv == 0.0) accel = -braking;
			v = nv; pos += v * Dt; t += Dt;

			train.CurrentSpeed = v;
			foreach (var c in train.Cars) c.CurrentSpeed = v;
			train.FrontCarTrackPosition = pos; train.RearCarTrackPosition = pos - 80.0;
			var f = train.Cars[0].FrontAxle.Follower;
			f.LastTrackElement = Math.Min((int)(pos / Element), track.Elements.Length - 1); f.TrackIndex = 0; f.TrackPosition = pos;
			train.Specs.CurrentAverageAcceleration = accel;
			foreach (var c in train.Cars) c.TractionModel.CurrentAcceleration = ps.A0 * torque * Math.Min(1.0, ps.Vknee / Math.Max(v, 0.1));
			train.Handles.Power.Actual = powerActual;
			train.Handles.Brake.Actual = ps.Air ? (bd == 2 || ratio > 0.02 ? bd : 0) : brakeActual;
			train.Handles.EmergencyBrake.Actual = eb;
			foreach (var c in train.Cars) c.CarBrake.brakeCylinder.CurrentPressure = ratio * c.CarBrake.brakeCylinder.ServiceMaximumPressure;
			if (ps.Game)
				for (int i = 0; i < 4; i++)
				{
					train.Cars[i].CarBrake.brakeCylinder.CurrentPressure = cyl[i];
					train.Cars[i].TractionModel.CurrentAcceleration = motorAcc[i];
				}
			route.SecondsSinceMidnight = 1000.0 + t;
			train.Cars[0].FrontAxle.CurrentWheelSlip = powerActual >= ps.SlipNotch && v < 10.0;
			ai.Trigger(Dt);

			smooth += (accel - smooth) * Dt / 0.3;
			double jerk = (smooth - last) / Dt; last = smooth;
			if (t > 2 && v > 0.5 && Math.Abs(jerk) > maxJerk) maxJerk = Math.Abs(jerk);
			if (-smooth > maxDec) maxDec = -smooth;
			if (t > 1 && v * 3.6 - limit * 3.6 > over && double.IsNaN(sc.DropAt)) over = v * 3.6 - limit * 3.6;
			if (!double.IsNaN(sc.DropAt))
			{
				if (double.IsNaN(brakeStart) && train.Handles.Brake.Driver > 0) brakeStart = sc.DropAt - pos;
				if (double.IsNaN(atDrop) && pos >= sc.DropAt) atDrop = v * 3.6 - sc.DropKmh;
				if (pos > sc.DropAt + 300 && v * 3.6 - sc.DropKmh > over) over = v * 3.6 - sc.DropKmh;
			}
			if (train.Handles.Power.Driver != lastP) { pwrChg++; lastP = train.Handles.Power.Driver; }
			if (train.Handles.Brake.Driver != lastB) { brkChg++; lastB = train.Handles.Brake.Driver; }
			if (v == 0.0 && !standing && t > 2) { standing = true; if (double.IsNaN(stopT) && !double.IsNaN(sc.SignalAt)) { stopT = t; stopGap = sc.SignalAt - pos; } }
			if (v > 0.5 && standing) { standing = false; if (!green) restarts++; }
			if (green)
			{
				if (v < minSpeedAfterGreen && t - greenT < 30) minSpeedAfterGreen = v;
				if (double.IsNaN(goT) && v > 0.5 && train.Handles.Power.Actual > 0) goT = t - greenT;
				if (double.IsNaN(limT) && v * 3.6 > limit * 3.6 - 2) limT = t - greenT;
			}
			if (trace && ((int)Math.Round(t / Dt)) % 50 == 0)
				Console.WriteLine(string.Format(CultureInfo.InvariantCulture, "{0,5:0}s pos {1,6:0} v {2,5:0.0} P{3} B{4} ratio {5:0.00} eb {6} sig {7,6:0} stn {8,6:0}", t, pos, v * 3.6, train.Handles.Power.Driver, train.Handles.Brake.Driver, ratio, eb ? 1 : 0, sc.SignalAt - pos, sc.StationAt - pos));
		}

		var o = new List<string>();
		Action<string, double, string> put = (k, x, fmt) => o.Add(k + "=" + (double.IsNaN(x) || double.IsInfinity(x) ? "-" : x.ToString(fmt, CultureInfo.InvariantCulture)));
		put("maxDec", maxDec, "0.00"); put("jerk", maxJerk, "0.0"); put("over", over, "0.0");
		if (!double.IsNaN(sc.DropAt)) { put("atSign", atDrop, "0.0"); put("brakeFrom", brakeStart, "0"); }
		if (!double.IsNaN(sc.SignalAt))
		{
			if (!double.IsNaN(sc.GreenAfterStop)) { put("stopGap", stopGap, "0"); put("creeps", restarts, "0"); put("go", goT, "0.0"); }
			else put("minKmh", minSpeedAfterGreen * 3.6, "0");
			put("toLimit", limT, "0"); if (passedRed) o.Add("PASSED-RED");
		}
		if (!double.IsNaN(sc.StationAt)) { put("stopErr", stationErr, "0.0"); put("arrived", stationDone, "0"); put("toLimit", limT, "0"); }
		if (!double.IsNaN(sc.TrainAt)) { put("gapToTrain", sc.TrainAt - pos, "0"); put("speed", v * 3.6, "0.0"); }
		put("eb", ebTime, "0.0"); put("P", pwrChg, "0"); put("B", brkChg, "0");
		return string.Join(" ", o);
	}

	// many harder trains and approaches; counts what goes wrong
	static void Stress()
	{
		var rnd = new Random(12345);
		int runs = 0, notThere = 0, badStop = 0, red = 0, ebRuns = 0, fast = 0;
		double worstErr = 0, worstOver = 0, handle = 0;
		for (int i = 0; i < 120; i++)
		{
			Func<double, double, double> u = (a, b) => a + (b - a) * rnd.NextDouble();
			var p = new Plant { Name = "r" + i, Air = i % 4 == 3, A0 = u(0.35, 1.1), Vknee = u(10, 20), BrakeMax = u(0.6, 1.2),
				PowerNotches = rnd.Next(3, 9), BrakeNotches = rnd.Next(3, 9), PowerDelay = u(0.1, 0.8), BrakeDelay = u(0.1, 1.0),
				TractionTau = u(0.3, 1.5), FillTau = u(0.4, 2.5), ReleaseTau = u(0.4, 2.0), AirFill = u(0.2, 0.6), AirRelease = u(0.3, 0.7) };
			double v = u(45, 130), grade = u(-0.25, 0.25);
			foreach (var kind in new[] { "station", "red", "drop" })
			{
				var s = new Scenario { Name = kind, StartKmh = v, LimitKmh = v, Grade = grade, Duration = 420 };
				if (kind == "station") s.StationAt = 3000;
				if (kind == "red") { s.SignalAt = 3000; s.GreenAfterStop = 15; }
				if (kind == "drop") { s.DropAt = 3000; s.DropKmh = Math.Max(20, v - u(20, 60)); s.Duration = 200; }
				var o = Run(p, s, false).Split(' ').Where(x => x.Contains('=')).ToDictionary(x => x.Split('=')[0], x => x.Split('=')[1]);
				Func<string, double?> n = k => o.ContainsKey(k) && o[k] != "-" ? double.Parse(o[k], CultureInfo.InvariantCulture) : (double?)null;
				runs++;
				handle += n("P").Value + n("B").Value;
				if (n("eb") > 0) { ebRuns++; if (Environment.GetEnvironmentVariable("SHOW") != null) Console.WriteLine($"  r{i} {kind}: EB {n("eb")}s (v={v:0} grade={grade:0.00} air={p.Air} brake={p.BrakeMax:0.00} fill={p.FillTau:0.0}/{p.AirFill:0.00} delay={p.BrakeDelay:0.0})"); }
				string why = "";
				if (kind == "station") { if (n("stopErr") == null) { notThere++; why = "never arrived"; } else { worstErr = Math.Max(worstErr, Math.Abs(n("stopErr").Value)); if (Math.Abs(n("stopErr").Value) > 3) { badStop++; why = "stop " + n("stopErr"); } } }
				if (kind == "red") { if (n("stopGap") == null) { notThere++; why = "never stopped"; } else if (n("stopGap") < 20 || n("stopGap") > 70) { red++; why = "gap " + n("stopGap"); } }
				if (kind == "drop") { if (n("atSign") > 2) { fast++; why = "at sign +" + n("atSign"); } if (n("atSign") != null) worstOver = Math.Max(worstOver, n("atSign").Value); }
				if (why != "" && Environment.GetEnvironmentVariable("SHOW") != null) Console.WriteLine($"  r{i} {kind}: {why} (v={v:0} grade={grade:0.00} air={p.Air} brake={p.BrakeMax:0.00} delay={p.BrakeDelay:0.0} fill={p.FillTau:0.0})");
			}
		}
		Console.WriteLine(string.Format(CultureInfo.InvariantCulture, "{0} runs | never stopped {1} | station stop off >3 m {2} (worst {3:0.0}) | odd red-signal gap {4} | over 2 km/h at limit sign {5} (worst +{6:0.0}) | runs using emergency brake {7} | handle moves per run {8:0}",
			runs, notThere, badStop, worstErr, red, fast, worstOver, ebRuns, handle / runs));
	}

	// trains with the brake physics of the game, stopping at stations and signals
	static void Game(string[] args)
	{
		string only = args.FirstOrDefault(a => a.StartsWith("-t="))?.Substring(3);
		int runs = 0, late = 0, eb = 0; double worst = 0, sumDec = 0, sumTime = 0, moves = 0; int timed = 0;
		bool hard = args.Contains("-hard"); // conditions further from the everyday ones
		foreach (int type in new[] { 0, 1, 2 })
		foreach (double a0 in (hard ? new[] { 0.3, 0.6, 1.3 } : new[] { 0.45, 0.7, 1.0 }))
		foreach (double brake in (hard ? new[] { 0.7, 1.4 } : new[] { 0.9, 1.15 }))
		foreach (double ctrl in (hard ? new[] { 10.0, 45.0 } : new[] { 0.0, 25.0 }))
		foreach (bool driverMotor in new[] { false, true })
		foreach (double delay in (hard ? new[] { 0.3, 1.0 } : new[] { 0.0, 0.5 }))
		foreach (var kind in new[] { "station", "red", "drop" })
		foreach (var approach in (hard ? new[] { new[] { 130.0, 0.0 }, new[] { 60.0, -0.3 }, new[] { 70.0, 0.3 } } : new[] { new[] { 80.0, 0.0 }, new[] { 110.0, -0.0 }, new[] { 80.0, 0.2 } }))
		{
			var p = new Plant { Name = $"T{type}a{a0}b{brake}c{ctrl}d{driverMotor}h{delay}", Game = true, BrakeType = type, A0 = a0, BrakeMax = brake,
				ControlSpeed = ctrl, DriverMotor = driverMotor, BrakeDelay = delay, PowerDelay = 0.2, MotorCars = hard && driverMotor ? 1 : 2, LoadFactor = hard && driverMotor ? 0.75 : 1.0 };
			var s = new Scenario { Name = kind, StartKmh = approach[0], LimitKmh = approach[0], Grade = approach[1], Duration = 260 };
			if (kind == "station") s.StationAt = 2500;
			if (kind == "red") { s.SignalAt = 2500; s.GreenAfterStop = 15; }
			if (kind == "drop") { s.DropAt = 2500; s.DropKmh = 45; s.Duration = 160; }
			string tag = $"{p.Name}:{kind}:{approach[0]}:{approach[1]}";
			if (only != null) { if (tag == only) Console.WriteLine(Run(p, s, true)); continue; }
			var o = Run(p, s, false).Split(' ').Where(x => x.Contains('=')).ToDictionary(x => x.Split('=')[0], x => x.Split('=')[1]);
			Func<string, double> n = k => o.ContainsKey(k) && o[k] != "-" ? double.Parse(o[k], CultureInfo.InvariantCulture) : double.NaN;
			runs++;
			double past = kind == "station" ? (double.IsNaN(n("stopErr")) ? 99 : -n("stopErr")) : kind == "red" ? 35 - (double.IsNaN(n("stopGap")) ? -99 : n("stopGap")) : n("atSign") / 3.6;
			bool bad = kind == "drop" ? n("atSign") > 2 : past > 3;
			if (bad) late++;
			if (kind != "drop") worst = Math.Max(worst, past);
			if (n("eb") > 0) eb++;
			sumDec += n("maxDec");
			moves += n("P") + n("B");
			if (kind == "station" && !double.IsNaN(n("arrived"))) { sumTime += n("arrived"); timed++; }
			if (bad && Environment.GetEnvironmentVariable("SHOW") != null) Console.WriteLine($"  {tag}: past={past:0.0} " + string.Join(" ", o.Select(kv => kv.Key + "=" + kv.Value)));
		}
		if (only == null) Console.WriteLine(string.Format(CultureInfo.InvariantCulture, "{0} game-brake runs | overshoot >3 m or >2 km/h: {1} | worst stop overshoot {2:0.0} m | emergency brake used {3} | peak decel avg {4:0.00} | station arrival avg {5:0.0} s | handle moves {6:0}",
			runs, late, worst, eb, sumDec / runs, sumTime / Math.Max(1, timed), moves / runs));
	}

	static int Main(string[] args)
	{
		var plants = new[]
		{
			new Plant { Name = "EMU" },
			new Plant { Name = "Loco", PowerNotches = 5, BrakeNotches = 7, A0 = 0.35, Vknee = 12.0, BrakeMax = 0.6, PowerDelay = 0.8, BrakeDelay = 0.5, TractionTau = 1.5, FillTau = 2.2, ReleaseTau = 2.0, R0 = 0.010, R1 = 0.0004, R2 = 0.00003 },
			new Plant { Name = "AirEMU", Air = true, A0 = 0.8, Vknee = 15.0, BrakeMax = 0.9, PowerDelay = 0.4, TractionTau = 0.7, AirFill = 0.30, AirRelease = 0.40 }
		};
		foreach (string a in args)
			if (!a.StartsWith("-") && a.Contains("=")) Overrides[a.Split('=')[0]] = double.Parse(a.Split('=')[1], CultureInfo.InvariantCulture);
		if (args.Contains("-stress")) { Stress(); return 0; }
		if (args.Contains("-game")) { Game(args); return 0; }
		var scenarios = new[]
		{
			new Scenario { Name = "red", SignalAt = 2500, GreenAfterStop = 12 },
			new Scenario { Name = "red-downhill", SignalAt = 2500, GreenAfterStop = 12, Grade = 0.25 },
			new Scenario { Name = "green-on-approach", SignalAt = 2500, GreenAtDistance = 250 },
			new Scenario { Name = "drop90to40", DropAt = 2500, DropKmh = 40, Duration = 150 },
			new Scenario { Name = "drop-downhill", DropAt = 2500, DropKmh = 40, Duration = 150, Grade = 0.25 },
			new Scenario { Name = "station", StationAt = 2500 },
			new Scenario { Name = "station-uphill", StationAt = 2500, Grade = -0.2 },
			new Scenario { Name = "hold-downhill", Grade = 0.25, StartKmh = 80, LimitKmh = 80, Duration = 90 }
		};
		string t = args.FirstOrDefault(a => a.StartsWith("-t="))?.Substring(3);
		foreach (var p in plants)
			foreach (var s in scenarios)
			{
				if (t != null && t != p.Name + ":" + s.Name) continue;
				Console.WriteLine((p.Name + " " + s.Name).PadRight(26) + Run(p, s, t != null));
			}
		if (t == null)
		{
			var emu = plants[0];
			var single = new Plant { Name = "EMU-single", SingleHandle = true };
			var slippy = new Plant { Name = "EMU-slippery", SlipNotch = 6 };
			foreach (var p in new[] { emu, plants[1], plants[2], single })
				Console.WriteLine((p.Name + " train-ahead").PadRight(26) + Run(p, new Scenario { Name = "t", TrainAt = 3000 }, false));
			foreach (var p in new[] { single, slippy })
			{
				Console.WriteLine((p.Name + " from-rest").PadRight(26) + Run(p, new Scenario { Name = "s", StartKmh = 0, LimitKmh = 80, Duration = 120 }, false));
				Console.WriteLine((p.Name + " station").PadRight(26) + Run(p, new Scenario { Name = "s", StationAt = 2500 }, false));
			}
		}
		return 0;
	}
}

using System;
using System.Globalization;
using System.IO;
using OpenBve;

// Standalone executable: compile together with AI.AfbPowerManager.cs, not the game.
internal static class AfbRegression
{
    private static double Number(string s)
    {
        return s == "inf" ? double.PositiveInfinity : double.Parse(s, CultureInfo.InvariantCulture);
    }

    private static void Check(bool condition, string message)
    {
        if (!condition) throw new Exception(message);
    }

    private static void Close(double actual, double expected, string message)
    {
        Check(Math.Abs(actual - expected) < 1e-8, message + ": expected " + expected + ", got " + actual);
    }

    public static int Main(string[] args)
    {
        try
        {
            string path = args.Length > 0 ? args[0] : "reference_vectors.csv";
            var afb = new AfbPowerManager();
            string scenario = "";
            int steps = 0;
            foreach (string line in File.ReadLines(path))
            {
                string[] c = line.Split(',');
                if (c[0] == "RESET") { scenario = c[1]; afb.Clear(); continue; }
                double now = Number(c[1]);
                if (c[2].Length > 0) afb.AddSample(Number(c[2]), now);
                double cap = Number(c[4]), brakeCap = Number(c[5]);
                afb.Step(Number(c[3]), cap, brakeCap, now);
                string at = scenario + " at " + now.ToString(CultureInfo.InvariantCulture);
                Close(afb.Acceleration, Number(c[6]), at + " acceleration");
                Close(afb.Throttle, Number(c[7]), at + " throttle");
                Close(afb.Brake, Number(c[8]), at + " brake");
                Close(afb.HoldPower, Number(c[9]), at + " hold power");
                Close(afb.HoldBrake, Number(c[10]), at + " hold brake");
                Check(afb.Throttle >= 0 && afb.Throttle <= cap && afb.Brake >= 0 && afb.Brake <= brakeCap, at + " cap");
                Check(afb.Throttle == 0 || afb.Brake == 0, at + " simultaneous demand");
                steps++;
            }
            // Hysteresis, driver cap and wheelslip cap: all zero/low notch cases are covered.
            Check(AfbPowerManager.ToNotch(0.0, 4, 8, 8) == 0, "zero demand release");
            Check(AfbPowerManager.ToNotch(1.0, 0, 8, 3) == 3, "notch ceiling");
            Check(AfbPowerManager.ToNotch(0.067, 0, 8, 8) == 0, "avoid chatter at lower boundary");
            Check(AfbPowerManager.ToNotch(0.08, 0, 8, 8) == 1, "enter notch");
            Check(AfbPowerManager.ToNotch(0.06, 1, 8, 8) == 1, "retain notch within hysteresis");
            Check(AfbPowerManager.ToNotch(0.04, 1, 8, 8) == 0, "release below hysteresis");
            Check(AfbPowerManager.ToNotch(0.5, 0, 0, 0) == 0, "no available notch");
            Check(AfbPowerManager.AirBrakePosition(0.0, 0.5) == 0, "air release");
            Check(AfbPowerManager.AirBrakePosition(0.5, 0.2) == 2, "air service");
            Check(AfbPowerManager.AirBrakePosition(0.5, 0.49) == 1, "air lap");
            Check(AfbPowerManager.AirBrakePosition(0.5, 0.8) == 0, "air reduce pressure");
            Close(AfbPowerManager.ApproachSpeed(10, 0, 20, 0.4), 10, "approach endpoint");
            Check(AfbPowerManager.ApproachSpeed(10, 500, 20, 0.4) > AfbPowerManager.ApproachSpeed(10, 100, 20, 0.4), "approach decreases with distance");
            afb.Clear();
            afb.AddSample(40, 50); afb.Step(40, 1, 1, 50);
            afb.AddSample(41, 50.1); afb.Step(40, 1, 1, 50.1);
            afb.AddSample(10, 1); // route time jumps backwards; old samples/learned demand must go
            Close(afb.Acceleration, 0, "rewind acceleration");
            Close(afb.HoldPower, 0, "rewind hold power");
            Close(afb.Brake, 0, "rewind brake");
            Console.WriteLine("PASS: " + steps + " Python-reference steps plus adapter and time-reset checks.");
            return 0;
        }
        catch (Exception ex) { Console.Error.WriteLine(ex); return 1; }
    }
}

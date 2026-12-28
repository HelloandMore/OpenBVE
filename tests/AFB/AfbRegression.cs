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
                if (c[0] == "RESET") { scenario = c[1]; afb = new AfbPowerManager(); continue; }
                double now = Number(c[1]);
                if (c[2].Length > 0) afb.AddSample(Number(c[2]), now);
                double cap = Number(c[4]), brakeCap = Number(c[5]);
                afb.Step(Number(c[3]), cap, brakeCap, now);
                string at = scenario + " at " + now.ToString(CultureInfo.InvariantCulture);
                Close(afb.Acceleration, Number(c[6]), at + " acceleration");
                Close(afb.Throttle, Number(c[7]), at + " throttle");
                Close(afb.Brake, Number(c[8]), at + " brake");
                Close(afb.Road, Number(c[9]), at + " road");
                Check(afb.Throttle >= 0 && afb.Throttle <= cap + 1e-10 && afb.Brake >= 0 && afb.Brake <= brakeCap + 1e-10, at + " cap");
                Check(afb.Throttle == 0 || afb.Brake == 0, at + " simultaneous demand");
                steps++;
            }

            // handle adapters
            Check(AfbPowerManager.ToNotch(0.0, 4, 8, 8) == 0, "zero demand release");
            Check(AfbPowerManager.ToNotch(1.0, 0, 8, 3) == 3, "notch ceiling");
            Check(AfbPowerManager.ToNotch(0.08, 0, 8, 8) == 0, "avoid chatter at lower boundary");
            Check(AfbPowerManager.ToNotch(0.09, 0, 8, 8) == 1, "enter notch");
            Check(AfbPowerManager.ToNotch(0.05, 1, 8, 8) == 1, "retain notch within hysteresis");
            Check(AfbPowerManager.ToNotch(0.03, 1, 8, 8) == 0, "release below hysteresis");
            Check(AfbPowerManager.ToNotch(0.5, 0, 0, 0) == 0, "no available notch");
            Check(AfbPowerManager.AirBrakePosition(0.0, 0.5) == 0, "air release");
            Check(AfbPowerManager.AirBrakePosition(0.5, 0.2) == 2, "air service");
            Check(AfbPowerManager.AirBrakePosition(0.5, 0.49) == 1, "air lap");
            Check(AfbPowerManager.AirBrakePosition(0.5, 0.8) == 0, "air reduce pressure");

            // braking curve (m, m/s, m/s2)
            bool braking;
            double far = AfbPowerManager.RouteAcceleration(20, 0, 2000, 0.5, 1.0, 0.5, out braking);
            Check(!braking && far > 1.0, "no braking far from a stop");
            double on = AfbPowerManager.RouteAcceleration(20, 0, 420, 0.5, 1.0, 0.5, out braking);
            Check(braking && Math.Abs(on + 0.5) < 0.01, "planned deceleration on the curve");
            double late = AfbPowerManager.RouteAcceleration(20, 0, 220, 0.5, 1.0, 0.5, out braking);
            Check(braking && Math.Abs(late + 1.0) < 0.01, "harder when late");
            double above = AfbPowerManager.RouteAcceleration(25, 10, 100, 0.5, 1.0, 0.5, out braking);
            Check(braking && above < -0.5, "speed limit ahead");
            double there = AfbPowerManager.RouteAcceleration(0.1, 0, 0.5, 0.5, 1.0, 0.5, out braking);
            Check(braking && double.IsNegativeInfinity(there), "hold at the stop point");

            // braking for the route: a train that does not slow as asked gets more and more brake
            afb = new AfbPowerManager();
            double first = 0.0;
            for (int i = 0; i <= 200; i++)
            {
                double now = i * 0.02;
                afb.AddSample(80, now);
                afb.Step(80, 1, 1, now, -1.8, 0.0);
                if (i == 25) first = afb.Brake;
            }
            Check(first > 0.0 && afb.Brake > first + 0.2, "correction for a weak or slow brake");

            // taking over from braking must not be read as a slope, and a time rewind drops old readings
            afb = new AfbPowerManager();
            afb.Takeover(-3.0);
            afb.AddSample(40, 50); afb.Step(40, 1, 1, 50, double.PositiveInfinity, -3.0);
            afb.AddSample(41, 50.1); afb.Step(40, 1, 1, 50.1);
            afb.AddSample(10, 1);
            Close(afb.Acceleration, 0, "rewind acceleration");
            Close(afb.Road, 0, "rewind road");
            Close(afb.Brake, 0, "rewind brake");
            Console.WriteLine("PASS: " + steps + " Python-reference steps plus adapter, braking curve and time-reset checks.");
            return 0;
        }
        catch (Exception ex) { Console.Error.WriteLine(ex); return 1; }
    }
}

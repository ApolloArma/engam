using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using Engam.Sim;

// Headless test bench for the drivetrain simulation.
//   dotnet run --project tools/SimHarness              -> run every scenario + checks
//   dotnet run --project tools/SimHarness -- <name>    -> run one scenario, print its timeline, write CSV logs
static class Program
{
    const float Dt = 0.02f; // Unity's default fixed timestep

    sealed class Scenario
    {
        public string Name;
        public string Description;
        public Action<RigConfig> Configure = c => { };
        /// <summary>Operator: (rig, time) -> requested voltage.</summary>
        public Func<Drivetrain, float, float> Operator;
        public float Duration = 240f;
        /// <summary>Part expected to fail first (null = nothing should break).</summary>
        public string ExpectFirstFailure;
    }

    static int Main(string[] args)
    {
        CultureInfo.DefaultThreadCurrentCulture = CultureInfo.InvariantCulture;
        var scenarios = Scenarios();

        if (args.Length > 0)
        {
            var s = scenarios.FirstOrDefault(x => x.Name == args[0]);
            if (s == null)
            {
                Console.WriteLine("Unknown scenario. Available: " + string.Join(", ", scenarios.Select(x => x.Name)));
                return 2;
            }
            RunVerbose(s);
            return 0;
        }

        int failed = 0;
        Console.WriteLine("== Scenarios ==");
        foreach (var s in scenarios)
        {
            var rig = Run(s, out double energyIn);
            var first = rig.Log.Events.FirstOrDefault(e => e.Severity == EventSeverity.Failure && !e.Observable);
            string firstSource = first.Message == null ? null : first.Source;
            bool ok = firstSource == s.ExpectFirstFailure;
            if (!ok) failed++;
            Console.WriteLine("{0} {1,-22} {2}", ok ? "PASS" : "FAIL", s.Name,
                first.Message == null ? "nothing broke" : string.Format("t={0:0.0}s {1}: {2}", first.Time, first.Source, first.Message));
            if (!ok) Console.WriteLine("       expected first failure: " + (s.ExpectFirstFailure ?? "none"));
        }

        Console.WriteLine();
        Console.WriteLine("== Checks ==");
        failed += Check("steady 48 V reaches no-load speed", CheckSteadySpeed);
        failed += Check("same seed gives identical runs", CheckDeterminism);
        failed += Check("wheel energy never exceeds energy put in", CheckEnergy);
        failed += Check("hot metal is weaker", () => Materials.MildSteel.StrengthFactor(400) < 0.8f && Materials.MildSteel.StrengthFactor(20) == 1f ? null : "strength factor wrong");
        failed += Check("sensors on a burst wheel go dead", CheckDeadSensor);

        Console.WriteLine();
        Console.WriteLine(failed == 0 ? "All good." : failed + " problem(s).");
        return failed == 0 ? 0 : 1;
    }

    static List<Scenario> Scenarios()
    {
        return new List<Scenario>
        {
            new Scenario
            {
                Name = "turn-it-up",
                Description = "Default rig. Raise the voltage 4 V/s until something gives.",
                Operator = (r, t) => 4f * t,
                ExpectFirstFailure = "Wheel",
            },
            new Scenario
            {
                Name = "cast-iron-wheel",
                Description = "Same, but the wheel is cast iron: cheaper, heavier, and brittle.",
                Configure = c => c.Wheel.Material = MaterialId.CastIron,
                Operator = (r, t) => 4f * t,
                ExpectFirstFailure = "Wheel",
            },
            new Scenario
            {
                Name = "loose-bolts",
                Description = "Hand-tight cheap bolts on a badly balanced wheel. The bolts walk out, the wheel wobbles, the shaft pays.",
                Configure = c => { c.WheelJoint.Tightness = 0.1f; c.WheelJoint.BoltGrade = BoltGrade.Grade4_6; c.Wheel.BalanceErrorMicrons = 150f; },
                Operator = (r, t) => Math.Min(4f * t, 150f),
                Duration = 300f,
                ExpectFirstFailure = "Shaft",
            },
            new Scenario
            {
                Name = "thin-tube-hard-start",
                Description = "Thin-walled aluminium tube shaft, drive current limit removed, slam on 400 V.",
                Configure = c => { c.Shaft.Material = MaterialId.Aluminium; c.Shaft.OuterDiameter = 0.03f; c.Shaft.WallThickness = 0.0015f; c.Motor.CurrentLimit = 3000f; },
                Operator = (r, t) => 400f,
                Duration = 20f,
                ExpectFirstFailure = "Shaft",
            },
            new Scenario
            {
                Name = "stall-burnout",
                Description = "Brake clamped on the wheel, drive limit raised to 600 A. The motor stalls and cooks.",
                Configure = c => c.Motor.CurrentLimit = 600f,
                Operator = (r, t) => { r.BrakeTorque = 400f; return 200f; },
                Duration = 120f,
                ExpectFirstFailure = "Motor",
            },
            new Scenario
            {
                Name = "overhung-weld",
                Description = "Wheel on the end of an overhung shaft, shaft welded to the motor by a poor welder, sloppy balance. Run at 1500 rpm.",
                Configure = c =>
                {
                    c.Shaft.Support = ShaftSupport.Overhung;
                    c.MotorJoint.WeldSkill = 0.4f; c.MotorJoint.WeldThroat = 0.004f;
                    c.Wheel.BalanceErrorMicrons = 300f;
                },
                Operator = (r, t) => Math.Min(4f * t, 80f),
                Duration = 600f,
                ExpectFirstFailure = "Motor joint",
            },
            new Scenario
            {
                Name = "gentle",
                Description = "Default rig at its rated 48 V for 2 minutes. Nothing should break.",
                Operator = (r, t) => 48f,
                Duration = 120f,
                ExpectFirstFailure = null,
            },
        };
    }

    static Drivetrain Run(Scenario s, out double energyIn, Action<Drivetrain, float> onStep = null)
    {
        var cfg = new RigConfig();
        s.Configure(cfg);
        var rig = new Drivetrain(cfg);
        energyIn = 0;
        float t = 0f;
        float afterFailure = -1f;
        while (t < s.Duration)
        {
            rig.SupplyVoltage = s.Operator(rig, t);
            rig.Step(Dt);
            energyIn += Math.Max(0f, rig.Motor.Voltage * rig.Motor.Current) * Dt;
            t += Dt;
            onStep?.Invoke(rig, t);
            if (rig.AnyFailure)
            {
                if (afterFailure < 0f) afterFailure = t;
                rig.PowerCut = true;
                if (t - afterFailure > 3f) break; // record a few seconds of aftermath, like a real logger
            }
        }
        return rig;
    }

    static void RunVerbose(Scenario s)
    {
        Console.WriteLine(s.Name + ": " + s.Description);
        Console.WriteLine();
        var cols = new[] { "Supply V", "Motor A", "Motor rpm", "Wheel rpm", "Shaft Nm", "Shaft MPa", "Motor C", "Wheel hub C", "Bearing g" };
        Console.WriteLine("  time " + string.Join("", cols.Select(c => c.PadLeft(12))));
        float nextPrint = 0f;
        var rig = Run(s, out _, (r, t) =>
        {
            if (t + 1e-4f < nextPrint) return;
            nextPrint += 5f;
            Console.WriteLine("{0,6:0.0}" + string.Concat(cols.Select(c => Fmt(r.FindSensor(c)).PadLeft(12))), t);
        });
        Console.WriteLine();
        Console.WriteLine("Events (what you would notice, then [hidden] ground truth):");
        foreach (var e in rig.Log.Events) Console.WriteLine("  " + e);
        string dir = Path.Combine("logs", s.Name);
        rig.Log.ExportCsv(dir, includeHiddenEvents: true);
        Console.WriteLine();
        Console.WriteLine("Logs written to " + Path.GetFullPath(dir));
    }

    static string Fmt(Sensor s)
    {
        if (s == null) return "-";
        if (s.Dead || float.IsNaN(s.LastValue)) return "no signal";
        return s.LastValue.ToString(Math.Abs(s.LastValue) < 10 ? "0.00" : "0") + (s.Saturated ? "!" : "");
    }

    // ---- Checks -------------------------------------------------------------------------------------

    static int Check(string name, Func<string> check)
    {
        string problem;
        try { problem = check(); }
        catch (Exception e) { problem = e.GetType().Name + ": " + e.Message; }
        Console.WriteLine("{0} {1}{2}", problem == null ? "PASS" : "FAIL", name, problem == null ? "" : "  -> " + problem);
        return problem == null ? 0 : 1;
    }

    static string CheckSteadySpeed()
    {
        var cfg = new RigConfig();
        var rig = new Drivetrain(cfg);
        rig.SupplyVoltage = 48f;
        for (int i = 0; i < 60 / Dt; i++) rig.Step(Dt);
        float expected = Drivetrain.ToRpm(48f / cfg.Motor.TorqueConstant);
        float got = Drivetrain.ToRpm(rig.MotorOmega);
        float err = Math.Abs(got - expected) / expected;
        return err < 0.05f && !rig.AnyFailure ? null : string.Format("expected ~{0:0} rpm, got {1:0} rpm", expected, got);
    }

    static string CheckDeterminism()
    {
        var s = Scenarios().First(x => x.Name == "loose-bolts");
        var a = Run(s, out _);
        var b = Run(s, out _);
        if (a.Log.Events.Count != b.Log.Events.Count) return "event counts differ";
        for (int i = 0; i < a.Log.Events.Count; i++)
            if (a.Log.Events[i].ToString() != b.Log.Events[i].ToString()) return "event " + i + " differs";
        return a.MotorOmega == b.MotorOmega && a.Time == b.Time ? null : "final state differs";
    }

    static string CheckEnergy()
    {
        var s = Scenarios().First(x => x.Name == "turn-it-up");
        string problem = null;
        double inSoFar = 0;
        var cfg = new RigConfig();
        var rig = new Drivetrain(cfg);
        for (float t = 0; t < 120f && !rig.AnyFailure; t += Dt)
        {
            rig.SupplyVoltage = s.Operator(rig, t);
            rig.Step(Dt);
            inSoFar += Math.Max(0f, rig.Motor.Voltage * rig.Motor.Current) * Dt;
            double ke = rig.Wheel.KineticEnergy + 0.5 * cfg.Motor.RotorInertia * rig.MotorOmega * rig.MotorOmega;
            if (ke > inSoFar * 1.01 + 1.0) { problem = string.Format("t={0:0.0}: kinetic {1:0} J > input {2:0} J", t, ke, inSoFar); break; }
        }
        return problem;
    }

    static string CheckDeadSensor()
    {
        var s = Scenarios().First(x => x.Name == "cast-iron-wheel");
        var rig = Run(s, out _);
        var wheelRpm = rig.FindSensor("Wheel rpm");
        return rig.Wheel.Broken && wheelRpm.Dead ? null : "wheel broken=" + rig.Wheel.Broken + ", sensor dead=" + wheelRpm.Dead;
    }
}

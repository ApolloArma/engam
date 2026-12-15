using System;

namespace Engam.Sim
{
    public abstract class Part
    {
        public string Name;
        public float TempC;
        public bool Broken;
        public string BrokenReason;
        /// <summary>J/K: how much energy it takes to warm the part by one degree.</summary>
        public abstract float HeatCapacity { get; }
    }

    /// <summary>
    /// A brushed-DC-style motor: current = (V - back-EMF) / R, torque = Kt * current, heat = I^2 R.
    /// Spinning it up from standstill at high voltage draws huge current, which is where most of the heat comes from.
    /// </summary>
    public sealed class Motor : Part
    {
        public readonly MotorConfig Config;
        public float Voltage;
        public float Current;
        public float Torque;

        public Motor(MotorConfig config, float ambient)
        {
            Config = config;
            Name = "Motor";
            TempC = ambient;
        }

        public override float HeatCapacity { get { return Config.ThermalMass * 450f; } }
        public float RotorInertia { get { return Config.RotorInertia; } }
    }

    /// <summary>A round bar or tube. Its size and material decide torsional stiffness, bending stiffness, and strength.</summary>
    public sealed class Shaft : Part
    {
        public readonly Material Material;
        public readonly float Length;
        public readonly float OuterDiameter;
        public readonly float InnerDiameter;
        public readonly ShaftSupport Support;

        public readonly float Area;
        /// <summary>Polar second moment of area J (m^4).</summary>
        public readonly float PolarMoment;
        /// <summary>Bending second moment of area I (m^4).</summary>
        public readonly float AreaMoment;
        public readonly float Mass;
        public readonly float Inertia;
        public readonly float TorsionalStiffness;
        public readonly float BendingStiffness;
        /// <summary>Bending moment at the critical section per newton of sideways force at the wheel.</summary>
        public readonly float MomentArm;

        // Live state (ground truth)
        public float Torque;
        public float TorsionStress;
        public float BendingStress;
        public float EquivalentStress;
        public float AlternatingStress;
        /// <summary>Permanent bend after yielding, as an off-centre distance at the wheel (m). Adds to imbalance.</summary>
        public float PermanentBend;
        public float PermanentTwistRad;
        /// <summary>Miner's rule fatigue damage: breaks at 1.</summary>
        public double FatigueDamage;

        public Shaft(ShaftConfig c, float ambient)
        {
            Name = "Shaft";
            Material = Materials.Get(c.Material);
            Length = Math.Max(0.05f, c.Length);
            OuterDiameter = Math.Max(0.004f, c.OuterDiameter);
            float r = OuterDiameter * 0.5f;
            bool solid = c.WallThickness <= 0f || c.WallThickness >= r;
            InnerDiameter = solid ? 0f : OuterDiameter - 2f * c.WallThickness;
            Support = c.Support;
            TempC = ambient;

            double d4 = Math.Pow(OuterDiameter, 4) - Math.Pow(InnerDiameter, 4);
            PolarMoment = (float)(Math.PI / 32.0 * d4);
            AreaMoment = PolarMoment * 0.5f;
            Area = (float)(Math.PI / 4.0 * (OuterDiameter * OuterDiameter - InnerDiameter * InnerDiameter));
            Mass = Area * Length * Material.Density;
            Inertia = Mass * (OuterDiameter * OuterDiameter + InnerDiameter * InnerDiameter) / 8f;
            TorsionalStiffness = Material.ShearModulus * PolarMoment / Length;

            float L3 = Length * Length * Length;
            if (Support == ShaftSupport.Overhung)
            {
                // Cantilever: wheel on the free end, motor bearing at the root.
                BendingStiffness = 3f * Material.YoungsModulus * AreaMoment / L3;
                MomentArm = Length;
            }
            else
            {
                // Wheel in the middle, a bearing at each end.
                BendingStiffness = 48f * Material.YoungsModulus * AreaMoment / L3;
                MomentArm = Length / 4f;
            }
        }

        public float OuterRadius { get { return OuterDiameter * 0.5f; } }
        public override float HeatCapacity { get { return Mass * Material.SpecificHeat; } }
        public float SurfaceArea { get { return (float)(Math.PI * OuterDiameter * Length); } }
    }

    /// <summary>A heavy disc. Spin it fast enough and the hoop stress at the bore tears it apart.</summary>
    public sealed class Wheel : Part
    {
        public readonly Material Material;
        public readonly float Radius;
        public readonly float Thickness;
        public readonly float BoreRadius;
        public readonly float BalanceError;
        public readonly float Mass;
        public readonly float Inertia;

        public float Omega;
        public float Angle;
        public float HoopStress;
        /// <summary>Extra off-centre mass from the rim stretching unevenly after yielding (m).</summary>
        public float Deformation;
        /// <summary>The wheel has come off the shaft (but is still in one piece).</summary>
        public bool Detached;

        public Wheel(WheelConfig c, float boreRadius, float ambient)
        {
            Name = "Wheel";
            Material = Materials.Get(c.Material);
            Radius = Math.Max(0.02f, c.Radius);
            Thickness = Math.Max(0.003f, c.Thickness);
            BoreRadius = Math.Min(boreRadius, Radius * 0.8f);
            BalanceError = Math.Max(0f, c.BalanceErrorMicrons) * 1e-6f;
            TempC = ambient;
            Mass = (float)(Math.PI * (Radius * Radius - BoreRadius * BoreRadius) * Thickness * Material.Density);
            Inertia = 0.5f * Mass * (Radius * Radius + BoreRadius * BoreRadius);
        }

        /// <summary>Peak hoop stress, at the bore of a spinning disc with a central hole.</summary>
        public float HoopStressAt(float omega)
        {
            float nu = Material.Poisson;
            return Material.Density * omega * omega / 4f * ((3f + nu) * Radius * Radius + (1f - nu) * BoreRadius * BoreRadius);
        }

        /// <summary>Speed (rad/s) at which the wheel bursts at a given temperature.</summary>
        public float BurstSpeed(float tempC)
        {
            float perOmega2 = HoopStressAt(1f);
            return (float)Math.Sqrt(Material.UltimateAt(tempC) / perOmega2);
        }

        public bool OnShaft { get { return !Broken && !Detached; } }
        public float KineticEnergy { get { return 0.5f * Inertia * Omega * Omega; } }
        public override float HeatCapacity { get { return Mass * Material.SpecificHeat; } }
        public float SurfaceArea { get { return (float)(2.0 * Math.PI * Radius * Radius + 2.0 * Math.PI * Radius * Thickness); } }
    }
}

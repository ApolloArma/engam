using System;

namespace Engam.Sim
{
    /// <summary>The loads a connection sees during one sub-step.</summary>
    public struct JointLoad
    {
        /// <summary>Torque passed through the joint (Nm).</summary>
        public float Torque;
        /// <summary>Sideways force from the spinning, vibrating wheel (N).</summary>
        public float TransverseForce;
        /// <summary>Bending moment across the joint (Nm).</summary>
        public float BendingMoment;
        /// <summary>Alternating part of the bending moment (Nm), one cycle per revolution.</summary>
        public float AlternatingMoment;
        /// <summary>Revolutions completed in this sub-step.</summary>
        public double Cycles;
        public float Dt;
    }

    /// <summary>Anything that holds two parts together. Every joint can fail, and every joint fails differently.</summary>
    public abstract class Joint
    {
        public string Name;
        public bool Broken;
        public string BrokenReason;
        public float TempC;

        /// <summary>How far this joint lets the wheel sit off-centre (m). Loose joints wobble.</summary>
        public virtual float ExtraEccentricity { get { return 0f; } }
        /// <summary>Multiplies heat flow across the joint. Welds conduct like solid metal; bolted faces less so.</summary>
        public abstract float ThermalContactFactor { get; }
        /// <summary>A rough 0..1 "how close to failing" figure for debug views.</summary>
        public abstract float Utilisation { get; }

        internal abstract void Update(JointLoad load, Drivetrain rig);

        protected void Fail(Drivetrain rig, string reason, string observable)
        {
            if (Broken) return;
            Broken = true;
            BrokenReason = reason;
            rig.Log.AddEvent(rig.Time, EventSeverity.Failure, Name, observable, true);
            rig.Log.AddEvent(rig.Time, EventSeverity.Failure, Name, reason, false);
        }
    }

    /// <summary>
    /// A ring fillet weld around the shaft. Rigid, never loosens, conducts heat well.
    /// But: strength depends on the welder and the material's weldability, there may be hidden defects,
    /// welds have poor fatigue life, and when one goes it goes all at once.
    /// </summary>
    public sealed class WeldJoint : Joint
    {
        public readonly Material Material;
        public readonly float Radius;
        public readonly float Throat;
        /// <summary>Skill x weldability x hidden defect roll. Not shown to the player.</summary>
        public readonly float Quality;
        public double FatigueDamage;
        public float Stress;
        float _util;
        int _fatigueStage;

        public WeldJoint(string name, JointConfig c, Material material, float radius, DeterministicRandom rng, float ambient)
        {
            Name = name;
            Material = material;
            Radius = radius;
            Throat = Math.Max(0.001f, c.WeldThroat);
            float defect = rng.Range(0.75f, 1.0f);
            Quality = Clamp01(c.WeldSkill) * material.Weldability * defect;
            if (Quality < 0.05f) Quality = 0.05f;
            TempC = ambient;
        }

        public override float ThermalContactFactor { get { return 1f; } }
        public override float Utilisation { get { return Math.Max(_util, (float)FatigueDamage); } }

        internal override void Update(JointLoad load, Drivetrain rig)
        {
            if (Broken) return;
            float ringArea = 2f * (float)Math.PI * Radius * Throat;
            float tau = Math.Abs(load.Torque) / (ringArea * Radius);
            float sectionModulus = (float)Math.PI * Radius * Radius * Throat;
            float sigma = Math.Abs(load.BendingMoment) / sectionModulus;
            Stress = (float)Math.Sqrt(sigma * sigma + 3f * tau * tau);

            float strength = Material.UltimateAt(TempC) * Quality;
            _util = Stress / strength;
            if (Stress > strength)
            {
                Fail(rig, string.Format("Weld overloaded: {0:0} MPa vs {1:0} MPa capacity (quality {2:0.00}, {3:0} C)",
                    Stress / 1e6f, strength / 1e6f, Quality, TempC), "CRACK! The weld split open.");
                return;
            }

            // Welds are notches: fatigue strength is a fraction of the parent metal's, and the S-N slope is steep (m = 3).
            float sa = Math.Abs(load.AlternatingMoment) / sectionModulus;
            float weldFatigue = 0.35f * Material.FatigueStrength * Quality * Material.StrengthFactor(TempC);
            if (sa > weldFatigue)
            {
                double n = 1e7 * Math.Pow(weldFatigue / sa, 3.0);
                FatigueDamage += load.Cycles / Math.Max(1.0, n);
                ReportFatigue(rig);
                if (FatigueDamage >= 1.0)
                    Fail(rig, string.Format("Weld fatigue crack grew through (alternating {0:0} MPa vs weld fatigue strength {1:0} MPa)",
                        sa / 1e6f, weldFatigue / 1e6f), "CRACK! The weld snapped.");
            }
        }

        void ReportFatigue(Drivetrain rig)
        {
            int stage = (int)(FatigueDamage * 4.0);
            if (stage > _fatigueStage && stage < 4)
            {
                _fatigueStage = stage;
                rig.Log.AddEvent(rig.Time, EventSeverity.Warning, Name, string.Format("Weld fatigue damage {0:0}%", FatigueDamage * 100), false);
            }
        }

        static float Clamp01(float v) { return v < 0f ? 0f : (v > 1f ? 1f : v); }
    }

    /// <summary>
    /// A flange held by a ring of bolts. Torque goes through friction between the clamped faces.
    /// If the load beats the friction the faces slip, the bolts take the load in shear, and vibration
    /// slowly backs them out. Loose bolts let the wheel wobble, which makes more vibration...
    /// </summary>
    public sealed class BoltedJoint : Joint
    {
        public readonly int InitialBoltCount;
        public readonly float BoltDiameter;
        public readonly float BoltCircleRadius;
        public readonly float ProofStrength;
        public readonly float BoltUltimate;
        public readonly float Clearance;
        public readonly float SpecPreload;
        public const float Friction = 0.2f;

        public int BoltCount;
        /// <summary>Clamp force per bolt (N).</summary>
        public float Preload;
        public float Wobble;
        public float BoltShearStress;
        public bool Slipping;
        public double SlipCycles;
        float _util;
        double _boltBackoutProgress;
        bool _warnedLoose;

        public BoltedJoint(string name, JointConfig c, float ambient)
        {
            Name = name;
            InitialBoltCount = BoltCount = Math.Max(1, c.BoltCount);
            BoltDiameter = Math.Max(0.003f, c.BoltDiameter);
            BoltCircleRadius = Math.Max(BoltDiameter * 2f, c.BoltCircleRadius);
            Clearance = Math.Max(0f, c.HoleClearance);
            switch (c.BoltGrade)
            {
                case BoltGrade.Grade4_6: ProofStrength = 225e6f; BoltUltimate = 400e6f; break;
                case BoltGrade.Grade10_9: ProofStrength = 830e6f; BoltUltimate = 1040e6f; break;
                default: ProofStrength = 600e6f; BoltUltimate = 800e6f; break;
            }
            SpecPreload = 0.75f * ProofStrength * TensileArea;
            float t = c.Tightness < 0.01f ? 0.01f : (c.Tightness > 1f ? 1f : c.Tightness);
            Preload = t * ProofStrength * TensileArea;
            TempC = ambient;
        }

        public float TensileArea { get { return 0.78f * (float)Math.PI / 4f * BoltDiameter * BoltDiameter; } }
        public float ShankArea { get { return (float)Math.PI / 4f * BoltDiameter * BoltDiameter; } }
        public float ClampForce { get { return BoltCount * Preload; } }
        /// <summary>Torque the clamped faces can carry before they slip (Nm).</summary>
        public float SlipTorque { get { return Friction * ClampForce * BoltCircleRadius; } }
        public float PreloadFraction { get { return SpecPreload > 0f ? Preload / SpecPreload : 0f; } }

        public override float ExtraEccentricity { get { return Wobble; } }
        public override float ThermalContactFactor { get { return 0.3f; } }
        public override float Utilisation { get { return _util; } }

        internal override void Update(JointLoad load, Drivetrain rig)
        {
            if (Broken) return;
            float steel = Materials.AlloySteel.StrengthFactor(TempC);
            float shearStrength = 0.62f * BoltUltimate * steel;

            float T = Math.Abs(load.Torque);
            float slipT = SlipTorque;
            float sideClamp = Friction * ClampForce;
            float F = Math.Abs(load.TransverseForce);

            // Torque beyond friction goes into the bolts in shear. So does sideways force beyond friction.
            float torqueExcess = Math.Max(0f, T - slipT);
            float sideExcess = Math.Max(0f, F - sideClamp);
            float shearFromTorque = torqueExcess / (BoltCount * BoltCircleRadius * ShankArea);
            float shearFromSide = sideExcess / (BoltCount * ShankArea);
            BoltShearStress = shearFromTorque + shearFromSide;
            _util = Math.Max(BoltShearStress / shearStrength, Math.Max(T / Math.Max(1f, slipT), F / Math.Max(1f, sideClamp)) * 0.5f);
            if (_util > 1f) _util = 1f;

            bool slipNow = torqueExcess > 0f || sideExcess > 0f;
            if (slipNow && !Slipping)
            {
                rig.Log.AddEvent(rig.Time, EventSeverity.Warning, Name, "Screech from the hub", true);
                rig.Log.AddEvent(rig.Time, EventSeverity.Warning, Name,
                    string.Format("Flange slipped: torque {0:0} Nm vs friction {1:0} Nm, side force {2:0} N vs {3:0} N", T, slipT, F, sideClamp), false);
                // Embedding: the first slip flattens surface roughness and some clamp is lost at once.
                Preload *= 0.95f;
            }
            Slipping = slipNow;

            if (BoltShearStress > shearStrength)
            {
                BoltCount = 0;
                Fail(rig, string.Format("Bolts sheared: {0:0} MPa vs {1:0} MPa shear strength", BoltShearStress / 1e6f, shearStrength / 1e6f),
                    "BANG! The bolts sheared off.");
                return;
            }

            if (Slipping)
            {
                // Each slipping revolution: the threads back off a little (Junker loosening) and the wheel walks off-centre.
                double ratio = Math.Max(torqueExcess / Math.Max(1f, slipT), sideExcess / Math.Max(1f, sideClamp));
                double severity = Math.Min(5.0, 0.2 + ratio);
                SlipCycles += load.Cycles;
                Preload -= (float)(load.Cycles * 0.004 * severity * SpecPreload);
                if (Preload < 0f) Preload = 0f;
                Wobble += (float)((Clearance - Wobble) * Math.Min(1.0, load.Cycles * 0.003 * severity));

                if (!_warnedLoose && PreloadFraction < 0.5f)
                {
                    _warnedLoose = true;
                    rig.Log.AddEvent(rig.Time, EventSeverity.Warning, Name, "Rattling from the hub", true);
                    rig.Log.AddEvent(rig.Time, EventSeverity.Warning, Name, string.Format("Bolt preload down to {0:0}% of spec", PreloadFraction * 100), false);
                }

                if (Preload < 0.03f * SpecPreload)
                {
                    _boltBackoutProgress += load.Cycles;
                    if (_boltBackoutProgress > 300)
                    {
                        _boltBackoutProgress = 0;
                        BoltCount--;
                        rig.Log.AddEvent(rig.Time, EventSeverity.Warning, Name, "Something small went flying", true);
                        rig.Log.AddEvent(rig.Time, EventSeverity.Warning, Name, string.Format("A bolt backed all the way out, {0} left", BoltCount), false);
                        if (BoltCount <= 0)
                            Fail(rig, "Every bolt backed out", "The wheel came off the shaft!");
                    }
                }
            }
        }
    }
}

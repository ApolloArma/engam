using System;
using System.Collections.Generic;

namespace Engam.Sim
{
    public enum MaterialId
    {
        MildSteel,
        AlloySteel,
        Aluminium,
        CastIron,
        Titanium,
    }

    /// <summary>
    /// An engineering material. All values are SI: Pa, kg/m^3, J/(kg K), W/(m K), degrees C.
    /// There is no best material, only trade-offs: strength vs weight vs heat vs weldability vs warning before failure.
    /// </summary>
    [Serializable]
    public sealed class Material
    {
        public MaterialId Id;
        public string Name;
        public float Density;
        public float YoungsModulus;
        public float ShearModulus;
        public float Poisson;
        public float YieldStrength;
        public float UltimateStrength;

        /// <summary>Stress amplitude a polished test bar survives for ~1e7 cycles.</summary>
        public float FatigueStrength;
        /// <summary>Steels and titanium: below FatigueStrength they last forever. Aluminium never does.</summary>
        public bool HasEnduranceLimit;
        /// <summary>Slope b in N = 1e7 * (Sf / sigma_a)^b.</summary>
        public float FatigueExponent;
        /// <summary>Brittle materials break at their ultimate strength without bending first: no warning.</summary>
        public bool Brittle;

        public float SpecificHeat;
        public float ThermalConductivity;
        /// <summary>Temperature (C) at which strength has dropped to about 10% of room temperature.</summary>
        public float SofteningTemp;
        /// <summary>Internal damping ratio. Cast iron soaks up vibration, titanium rings.</summary>
        public float DampingRatio;
        /// <summary>0..1, how well it takes a weld. Multiplies weld strength.</summary>
        public float Weldability;

        /// <summary>Strength multiplier at a given temperature (1 at room temperature).</summary>
        public float StrengthFactor(float tempC)
        {
            float x = (tempC - 20f) / (SofteningTemp - 20f);
            if (x <= 0f) return 1f;
            float f = 1f - 0.9f * x * x;
            return f < 0.05f ? 0.05f : f;
        }

        public float YieldAt(float tempC) { return YieldStrength * StrengthFactor(tempC); }
        public float UltimateAt(float tempC) { return UltimateStrength * StrengthFactor(tempC); }
        public float ShearYieldAt(float tempC) { return 0.577f * YieldAt(tempC); }
        /// <summary>Brittle materials fail in torsion along a 45 degree tensile plane, so shear ultimate ~ tensile ultimate.</summary>
        public float ShearUltimateAt(float tempC) { return (Brittle ? 1.0f : 0.75f) * UltimateAt(tempC); }

        /// <summary>Cycles to failure at a fully reversed stress amplitude. Infinity means no damage.</summary>
        public double CyclesToFailure(float stressAmplitude, float fatigueStrength)
        {
            if (stressAmplitude <= 0f) return double.PositiveInfinity;
            if (HasEnduranceLimit && stressAmplitude <= fatigueStrength) return double.PositiveInfinity;
            double n = 1e7 * Math.Pow(fatigueStrength / stressAmplitude, FatigueExponent);
            return n < 1.0 ? 1.0 : n;
        }
    }

    /// <summary>Rough handbook values. Good enough to make the trade-offs real; not for designing real machines.</summary>
    public static class Materials
    {
        public static readonly Material MildSteel = new Material
        {
            Id = MaterialId.MildSteel, Name = "Mild steel",
            Density = 7850f, YoungsModulus = 200e9f, ShearModulus = 79e9f, Poisson = 0.29f,
            YieldStrength = 300e6f, UltimateStrength = 440e6f,
            FatigueStrength = 200e6f, HasEnduranceLimit = true, FatigueExponent = 9f, Brittle = false,
            SpecificHeat = 486f, ThermalConductivity = 51f, SofteningTemp = 600f,
            DampingRatio = 0.002f, Weldability = 1.0f,
        };

        public static readonly Material AlloySteel = new Material
        {
            Id = MaterialId.AlloySteel, Name = "Alloy steel (4140)",
            Density = 7850f, YoungsModulus = 205e9f, ShearModulus = 80e9f, Poisson = 0.29f,
            YieldStrength = 655e6f, UltimateStrength = 1020e6f,
            FatigueStrength = 480e6f, HasEnduranceLimit = true, FatigueExponent = 10f, Brittle = false,
            SpecificHeat = 473f, ThermalConductivity = 42.6f, SofteningTemp = 620f,
            DampingRatio = 0.0015f, Weldability = 0.55f,
        };

        public static readonly Material Aluminium = new Material
        {
            Id = MaterialId.Aluminium, Name = "Aluminium (6061-T6)",
            Density = 2700f, YoungsModulus = 68.9e9f, ShearModulus = 26e9f, Poisson = 0.33f,
            YieldStrength = 276e6f, UltimateStrength = 310e6f,
            FatigueStrength = 96e6f, HasEnduranceLimit = false, FatigueExponent = 7f, Brittle = false,
            SpecificHeat = 896f, ThermalConductivity = 167f, SofteningTemp = 260f,
            DampingRatio = 0.001f, Weldability = 0.5f,
        };

        public static readonly Material CastIron = new Material
        {
            Id = MaterialId.CastIron, Name = "Grey cast iron",
            Density = 7200f, YoungsModulus = 100e9f, ShearModulus = 40e9f, Poisson = 0.26f,
            YieldStrength = 214e6f, UltimateStrength = 214e6f,
            FatigueStrength = 97e6f, HasEnduranceLimit = true, FatigueExponent = 10f, Brittle = true,
            SpecificHeat = 460f, ThermalConductivity = 46f, SofteningTemp = 520f,
            DampingRatio = 0.01f, Weldability = 0.3f,
        };

        public static readonly Material Titanium = new Material
        {
            Id = MaterialId.Titanium, Name = "Titanium (Ti-6Al-4V)",
            Density = 4430f, YoungsModulus = 113.8e9f, ShearModulus = 44e9f, Poisson = 0.342f,
            YieldStrength = 880e6f, UltimateStrength = 950e6f,
            FatigueStrength = 510e6f, HasEnduranceLimit = true, FatigueExponent = 10f, Brittle = false,
            SpecificHeat = 526f, ThermalConductivity = 6.7f, SofteningTemp = 480f,
            DampingRatio = 0.001f, Weldability = 0.7f,
        };

        public static readonly IReadOnlyList<Material> All = new[] { MildSteel, AlloySteel, Aluminium, CastIron, Titanium };

        public static Material Get(MaterialId id)
        {
            for (int i = 0; i < All.Count; i++)
                if (All[i].Id == id) return All[i];
            throw new ArgumentOutOfRangeException(nameof(id));
        }
    }
}

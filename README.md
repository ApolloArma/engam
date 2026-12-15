# Engam

A co-op engineering game: build machines from real parts to escape places that want to kill you.

This repo currently holds the **first prototype**: a motor, a shaft and a heavy spinning wheel on a test stand.
Turn the power up until something breaks, then read the logs to find out why.

## Open it

1. Install **Unity 6.3 LTS** (any Unity 6 / `6000.x` should work) with Unity Hub.
2. Unity Hub > **Add > Add project from disk** > pick this folder. Unity generates `Library/` and the rest of `ProjectSettings/` on first open.
3. In the editor menu: **Engam > Create Motor Test Scene**. This writes `Assets/Scenes/MotorTest.unity` and opens it.
4. Press **Play**.

Headless alternative for step 3:
`Unity -batchmode -quit -projectPath . -executeMethod Engam.EditorTools.MotorTestSceneBuilder.CreateFromCommandLine`

## Controls

| Key / control | What it does |
| --- | --- |
| Up / Down (Shift = x5) | Supply voltage +/- 10 V. More volts = more speed. |
| Space | Cut power (the machine coasts) |
| Current limit slider | How hard the drive may push. Raise it to break things faster. |
| Brake slider | Clamp a brake on the wheel to load the motor |
| Time 1x, 1/4x, 1/20x | Slow motion |
| R | Rebuild a fresh machine from the current design |
| Design... | Pick materials, sizes, weld vs bolts, bolt tightness, welder skill |
| T | Truth view: the simulation's hidden state (fatigue %, bolt preload). Off by default: you only know what you measure. |
| L | Export logs to `RigLogs/<timestamp>/` (samples.csv + events.csv) |

## What can break

| Failure | How you cause it | Warning signs (if you measure) |
| --- | --- | --- |
| Wheel bursts | Spin past the burst speed (~8300 rpm for the default steel wheel, ~6100 for cast iron, which gives no warning) | Hoop stress climbs with speed squared |
| Shaft twists off | Hard start with a thin or weak shaft and a high current limit | Torque spike on the torque meter |
| Shaft bends or fatigues | Sit near the shaft's critical speed with an unbalanced or wobbling wheel | Vibration (g) peaks around the critical speed |
| Bolts loosen and back out | Under-tightened or weak bolts, vibration, torque spikes | Screech, rattling, rising vibration, then bolts fly |
| Weld cracks | Poor welder, thin throat, hard-to-weld material, bending at an overhung root | None. Welds just let go. |
| Motor burns out | High current for a long time (stall it against the brake) | Motor temperature, current |

One loose bolt can kill the machine: the `loose-bolts` scenario below loses its bolts, the wheel wobbles, vibration grows, and the shaft snaps.

## How it works

`Assets/Engam/Sim/` is plain C# with **no Unity dependency** (`noEngineReferences`). It is deterministic and runs the same inside Unity and in the headless test bench.

- **Parts** have a material, size and thickness. Materials (mild steel, alloy steel, aluminium, cast iron, titanium) differ in density, stiffness, strength, fatigue, heat, damping and weldability. None is best.
- **Rotation**: motor side and wheel side are two inertias joined by the shaft as a torsional spring-damper, stepped at up to 4 kHz inside each Unity physics tick.
- **Vibration**: the wheel's off-centre mass whirls the shaft. Amplitude follows the textbook resonance curve around the critical speed, with a build-up lag so you can accelerate through resonance but not sit on it.
- **Stress and failure**: torsion and bending in the shaft, hoop stress in the wheel, loads through each joint. Static overload, yielding (permanent bend, which adds imbalance), and fatigue (Miner's rule with Goodman mean-stress correction).
- **Joints**: welds are rigid and conduct heat but have hidden quality and poor fatigue life. Bolted flanges carry torque by friction; when they slip, bolts take shear, back out under vibration, and let the wheel wobble.
- **Heat**: lumped temperatures for motor, shaft and wheel; motor I²R losses, bearing friction, air drag and slipping joints heat things; conduction through the shaft and joints; air cooling. Hot metal is weaker.
- **Sensors** have a mount point, sample rate, noise and range. They saturate, and they die when the part they are on leaves.
- **The log** records every sample and two kinds of events: what a person in the room would notice (bang, screech, smoke) and the hidden ground truth, for checking your diagnosis later.

Unity side (`Assets/Engam/Prototype/`): `MotorTestRig` steps the sim in `FixedUpdate`, draws the rig from primitives, tints hot parts, shakes the camera, and turns failures into rigidbody debris. `ControlRoomHud` is a throwaway IMGUI panel.

### Simplifications to revisit

- Numbers are handbook-ish, chosen for plausible behaviour, not for designing real machines.
- Vibration is one mode (first bending) and reported as an amplitude, not a waveform. Half the whirl bending is treated as alternating stress for fatigue (true synchronous whirl does not reverse).
- One temperature per part; no thermal expansion or thermal loss of bolt preload yet.
- Debris speed is capped (default 40 m/s) so you can watch it.

## Test bench (no Unity needed)

```
dotnet run --project tools/SimHarness               # all scenarios + sanity checks
dotnet run --project tools/SimHarness -- loose-bolts  # one scenario: sensor timeline, events, CSV logs in logs/
```

Scenarios: `turn-it-up`, `cast-iron-wheel`, `loose-bolts`, `thin-tube-hard-start`, `stall-burnout`, `overhung-weld`, `gentle`.
The bench compiles with C# 9 (what Unity 6 uses), so code that builds here builds in Unity.

## Layout

```
Assets/Engam/Sim/         engine-free simulation core (Engam.Sim.asmdef)
Assets/Engam/Prototype/   Unity components for the test scene
Assets/Engam/Editor/      menu item that builds the test scene
tools/SimHarness/         .NET 8 console test bench
```

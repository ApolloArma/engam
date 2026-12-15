using System;
using System.IO;
using Engam.Sim;
using UnityEngine;

namespace Engam.Prototype
{
    /// <summary>
    /// Placeholder UI (Unity IMGUI, zero setup): the operator's controls, the control-room sensor wall,
    /// the event log, and a design panel to change materials and sizes.
    ///
    /// Keys: Up/Down = voltage +/-10 V (Shift for 50), Space = power cut, R = rebuild, T = truth view, L = export logs.
    /// </summary>
    [RequireComponent(typeof(MotorTestRig))]
    public sealed class ControlRoomHud : MonoBehaviour
    {
        [Tooltip("Show the simulation's hidden ground truth (fatigue %, bolt preload). Off = you only know what you measure.")]
        public bool ShowTruth;
        [Tooltip("Seconds of history in each sensor graph.")]
        public float GraphSeconds = 15f;

        MotorTestRig _rig;
        bool _showDesign;
        Vector2 _eventScroll, _designScroll;
        string _lastExport;
        Texture2D _white;
        GUIStyle _big, _small, _value, _redButton;
        float _timeScale = 1f;

        void Awake()
        {
            _rig = GetComponent<MotorTestRig>();
            _white = Texture2D.whiteTexture;
        }

        void OnGUI()
        {
            var rig = _rig.Rig;
            if (rig == null) return;
            EnsureStyles();
            HandleKeys(rig);

            float scale = Mathf.Max(1f, Screen.height / 900f);
            GUI.matrix = Matrix4x4.Scale(new Vector3(scale, scale, 1f));
            float w = Screen.width / scale, h = Screen.height / scale;

            OperatorPanel(rig, new Rect(10, 10, 300, 330));
            SensorWall(rig, new Rect(w - 370, 10, 360, h - 20));
            EventLog(rig, new Rect(10, h - 230, Mathf.Min(760f, w - 400f), 220));
            if (_showDesign) DesignPanel(new Rect(320, 10, 330, h - 250));
        }

        // ---- Operator ----------------------------------------------------------------------------

        void OperatorPanel(Drivetrain rig, Rect r)
        {
            GUILayout.BeginArea(r, GUI.skin.box);
            GUILayout.Label("OPERATOR", _big);

            GUILayout.Label(string.Format("Supply: {0:0} V", rig.SupplyVoltage));
            rig.SupplyVoltage = Mathf.Round(GUILayout.HorizontalSlider(rig.SupplyVoltage, 0f, rig.Config.Motor.MaxVoltage));
            GUILayout.BeginHorizontal();
            if (GUILayout.Button("-50")) rig.SupplyVoltage = Mathf.Max(0f, rig.SupplyVoltage - 50f);
            if (GUILayout.Button("-10")) rig.SupplyVoltage = Mathf.Max(0f, rig.SupplyVoltage - 10f);
            if (GUILayout.Button("+10")) rig.SupplyVoltage += 10f;
            if (GUILayout.Button("+50")) rig.SupplyVoltage += 50f;
            GUILayout.EndHorizontal();

            GUILayout.Label(string.Format("Drive current limit: {0:0} A", rig.Config.Motor.CurrentLimit));
            rig.Config.Motor.CurrentLimit = Mathf.Round(GUILayout.HorizontalSlider(rig.Config.Motor.CurrentLimit, 10f, 3000f));

            GUILayout.Label(string.Format("Brake on wheel: {0:0} Nm", rig.BrakeTorque));
            rig.BrakeTorque = Mathf.Round(GUILayout.HorizontalSlider(rig.BrakeTorque, 0f, 1000f));

            GUILayout.Space(4);
            var prev = GUI.backgroundColor;
            GUI.backgroundColor = rig.PowerCut ? Color.green : Color.red;
            if (GUILayout.Button(rig.PowerCut ? "POWER IS CUT (Space to restore)" : "CUT POWER (Space)", _redButton, GUILayout.Height(34)))
                rig.PowerCut = !rig.PowerCut;
            GUI.backgroundColor = prev;

            GUILayout.BeginHorizontal();
            GUILayout.Label("Time", GUILayout.Width(40));
            if (GUILayout.Toggle(_timeScale == 1f, "1x", GUI.skin.button)) _timeScale = 1f;
            if (GUILayout.Toggle(_timeScale == 0.25f, "1/4x", GUI.skin.button)) _timeScale = 0.25f;
            if (GUILayout.Toggle(_timeScale == 0.05f, "1/20x", GUI.skin.button)) _timeScale = 0.05f;
            GUILayout.EndHorizontal();
            Time.timeScale = _timeScale;

            GUILayout.BeginHorizontal();
            if (GUILayout.Button("Rebuild (R)")) _rig.Rebuild();
            if (GUILayout.Button(_showDesign ? "Hide design" : "Design...")) _showDesign = !_showDesign;
            GUILayout.EndHorizontal();
            GUILayout.BeginHorizontal();
            ShowTruth = GUILayout.Toggle(ShowTruth, " Truth view (T)");
            if (GUILayout.Button("Export logs (L)")) Export(rig);
            GUILayout.EndHorizontal();
            GUILayout.Label(string.Format("t = {0:0.0} s", rig.Time), _small);
            GUILayout.EndArea();
        }

        void HandleKeys(Drivetrain rig)
        {
            var e = Event.current;
            if (e.type != EventType.KeyDown) return;
            float step = e.shift ? 50f : 10f;
            switch (e.keyCode)
            {
                case KeyCode.UpArrow: rig.SupplyVoltage = Mathf.Min(rig.Config.Motor.MaxVoltage, rig.SupplyVoltage + step); break;
                case KeyCode.DownArrow: rig.SupplyVoltage = Mathf.Max(0f, rig.SupplyVoltage - step); break;
                case KeyCode.Space: rig.PowerCut = !rig.PowerCut; break;
                case KeyCode.R: _rig.Rebuild(); break;
                case KeyCode.T: ShowTruth = !ShowTruth; break;
                case KeyCode.L: Export(rig); break;
                default: return;
            }
            e.Use();
        }

        // ---- Control room ------------------------------------------------------------------------

        void SensorWall(Drivetrain rig, Rect r)
        {
            GUILayout.BeginArea(r, GUI.skin.box);
            GUILayout.Label("CONTROL ROOM", _big);
            GUILayout.Label("You only know what you measure.", _small);
            foreach (var s in rig.Sensors)
            {
                GUILayout.BeginHorizontal();
                GUILayout.Label(s.Name, GUILayout.Width(110));
                string v = s.Dead ? "NO SIGNAL" : (s.LastValue.ToString(Mathf.Abs(s.LastValue) < 10f ? "0.00" : "0") + " " + s.Config.Unit + (s.Saturated ? "  SAT" : ""));
                var prev = GUI.contentColor;
                GUI.contentColor = s.Dead ? Color.gray : (s.Saturated ? new Color(1f, 0.5f, 0.2f) : Color.white);
                GUILayout.Label(v, _value);
                GUI.contentColor = prev;
                GUILayout.EndHorizontal();
                var g = GUILayoutUtility.GetRect(320, 34);
                Graph(g, rig.Log.Get(s.Name), rig.Time, s.Dead ? Color.gray : new Color(0.3f, 0.9f, 0.5f));
            }

            if (ShowTruth) TruthBlock(rig);
            GUILayout.EndArea();
        }

        void TruthBlock(Drivetrain rig)
        {
            GUILayout.Space(6);
            GUILayout.Label("TRUTH (debug, not available in game)", _small);
            GUILayout.Label(string.Format("Critical speed {0:0} rpm, whirl {1:0.000} mm, side force {2:0} N",
                Drivetrain.ToRpm(rig.CriticalSpeed), rig.WhirlAmplitude * 1000f, rig.TransverseForce), _small);
            GUILayout.Label(string.Format("Wheel hoop {0:0} MPa (bursts ~{1:0} rpm)", rig.Wheel.HoopStress / 1e6f, Drivetrain.ToRpm(rig.Wheel.BurstSpeed(rig.Wheel.TempC))), _small);
            GUILayout.Label(string.Format("Shaft fatigue {0:0.0}%, bend {1:0.00} mm, twist {2:0.0} deg",
                rig.Shaft.FatigueDamage * 100.0, rig.Shaft.PermanentBend * 1000f, rig.Shaft.PermanentTwistRad * Mathf.Rad2Deg), _small);
            JointTruth(rig.MotorJoint);
            JointTruth(rig.WheelJoint);
        }

        void JointTruth(Engam.Sim.Joint j)
        {
            var b = j as BoltedJoint;
            var w = j as WeldJoint;
            if (b != null)
                GUILayout.Label(string.Format("{0}: {1} bolts, preload {2:0}%, wobble {3:0.00} mm{4}", j.Name, b.BoltCount, b.PreloadFraction * 100f, b.Wobble * 1000f, b.Slipping ? ", SLIPPING" : ""), _small);
            else if (w != null)
                GUILayout.Label(string.Format("{0}: weld quality {1:0.00}, stress {2:0} MPa, fatigue {3:0.0}%", j.Name, w.Quality, w.Stress / 1e6f, w.FatigueDamage * 100.0), _small);
            if (j.Broken) GUILayout.Label("   BROKEN: " + j.BrokenReason, _small);
        }

        void Graph(Rect r, System.Collections.Generic.IReadOnlyList<Sample> samples, double now, Color c)
        {
            if (Event.current.type != EventType.Repaint) return;
            GUI.color = new Color(0f, 0f, 0f, 0.5f);
            GUI.DrawTexture(r, _white);
            if (samples.Count < 2) { GUI.color = Color.white; return; }

            double t0 = now - GraphSeconds;
            int start = samples.Count - 1;
            while (start > 0 && samples[start - 1].Time >= t0) start--;
            float min = float.MaxValue, max = float.MinValue;
            for (int i = start; i < samples.Count; i++)
            {
                float v = samples[i].Value;
                if (float.IsNaN(v)) continue;
                if (v < min) min = v;
                if (v > max) max = v;
            }
            if (min > max) { GUI.color = Color.white; return; }
            if (max - min < 1e-3f) { max += 0.5f; min -= 0.5f; }

            GUI.color = c;
            int columns = (int)r.width;
            for (int i = start; i < samples.Count; i++)
            {
                float v = samples[i].Value;
                if (float.IsNaN(v)) continue;
                float x = r.x + (float)((samples[i].Time - t0) / GraphSeconds) * columns;
                float y = r.yMax - 2f - (v - min) / (max - min) * (r.height - 4f);
                GUI.DrawTexture(new Rect(x, y, 2f, 2f), _white);
            }
            GUI.color = new Color(1f, 1f, 1f, 0.6f);
            GUI.Label(new Rect(r.x + 2, r.y - 2, 120, 16), max.ToString("0.#"), _small);
            GUI.Label(new Rect(r.x + 2, r.yMax - 16, 120, 16), min.ToString("0.#"), _small);
            GUI.color = Color.white;
        }

        // ---- Event log ---------------------------------------------------------------------------

        void EventLog(Drivetrain rig, Rect r)
        {
            GUILayout.BeginArea(r, GUI.skin.box);
            GUILayout.Label(ShowTruth ? "LOG (with hidden truth)" : "WHAT YOU NOTICED", _big);
            _eventScroll = GUILayout.BeginScrollView(_eventScroll);
            for (int i = rig.Log.Events.Count - 1; i >= 0; i--)
            {
                var e = rig.Log.Events[i];
                if (!e.Observable && !ShowTruth) continue;
                var prev = GUI.contentColor;
                GUI.contentColor = !e.Observable ? new Color(0.6f, 0.6f, 0.7f) : (e.Severity == EventSeverity.Failure ? new Color(1f, 0.4f, 0.3f) : (e.Severity == EventSeverity.Warning ? new Color(1f, 0.85f, 0.3f) : Color.white));
                GUILayout.Label(string.Format("{0,7:0.00}s  {1}: {2}", e.Time, e.Source, e.Message), _small);
                GUI.contentColor = prev;
            }
            GUILayout.EndScrollView();
            if (_lastExport != null) GUILayout.Label("Saved logs to " + _lastExport, _small);
            GUILayout.EndArea();
        }

        void Export(Drivetrain rig)
        {
            string root = Application.isEditor ? Path.Combine(Application.dataPath, "..", "RigLogs") : Path.Combine(Application.persistentDataPath, "RigLogs");
            string dir = Path.GetFullPath(Path.Combine(root, DateTime.Now.ToString("yyyyMMdd-HHmmss")));
            // The export always includes hidden truth so you can check your diagnosis afterwards (events.csv, observable=0 rows).
            rig.Log.ExportCsv(dir, includeHiddenEvents: true);
            _lastExport = dir;
            Debug.Log("Rig logs exported to " + dir);
        }

        // ---- Design ------------------------------------------------------------------------------

        static readonly string[] MaterialNames = { "Mild steel", "Alloy steel", "Aluminium", "Cast iron", "Titanium" };

        void DesignPanel(Rect r)
        {
            var c = _rig.Config;
            GUILayout.BeginArea(r, GUI.skin.box);
            GUILayout.Label("DESIGN (applies on Rebuild)", _big);
            _designScroll = GUILayout.BeginScrollView(_designScroll);

            GUILayout.Label("Shaft", _big);
            c.Shaft.Material = (MaterialId)GUILayout.SelectionGrid((int)c.Shaft.Material, MaterialNames, 3);
            c.Shaft.OuterDiameter = Slider("Diameter", c.Shaft.OuterDiameter * 1000f, 10f, 100f, "mm") / 1000f;
            float wall = Slider("Wall (0 = solid)", c.Shaft.WallThickness * 1000f, 0f, c.Shaft.OuterDiameter * 500f, "mm") / 1000f;
            c.Shaft.WallThickness = wall < 0.0005f ? 0f : wall;
            c.Shaft.Length = Slider("Length", c.Shaft.Length * 1000f, 200f, 1200f, "mm") / 1000f;
            c.Shaft.Support = (ShaftSupport)GUILayout.Toolbar((int)c.Shaft.Support, new[] { "Between bearings", "Overhung" });

            GUILayout.Label("Wheel", _big);
            c.Wheel.Material = (MaterialId)GUILayout.SelectionGrid((int)c.Wheel.Material, MaterialNames, 3);
            c.Wheel.Radius = Slider("Radius", c.Wheel.Radius * 1000f, 50f, 600f, "mm") / 1000f;
            c.Wheel.Thickness = Slider("Thickness", c.Wheel.Thickness * 1000f, 5f, 200f, "mm") / 1000f;
            c.Wheel.BalanceErrorMicrons = Slider("Balance error", c.Wheel.BalanceErrorMicrons, 0f, 500f, "um");

            JointDesign("Motor <-> shaft", c.MotorJoint);
            JointDesign("Shaft <-> wheel", c.WheelJoint);

            GUILayout.Label("Bearings", _big);
            c.BearingDamping = Slider("Damping", c.BearingDamping * 100f, 0.5f, 20f, "%") / 100f;

            if (GUILayout.Button("Rebuild with this design", GUILayout.Height(28))) _rig.Rebuild();
            GUILayout.EndScrollView();
            GUILayout.EndArea();
        }

        void JointDesign(string title, JointConfig j)
        {
            GUILayout.Label(title, _big);
            j.Type = (ConnectionType)GUILayout.Toolbar((int)j.Type, new[] { "Weld", "Bolts" });
            if (j.Type == ConnectionType.Weld)
            {
                j.WeldThroat = Slider("Weld throat", j.WeldThroat * 1000f, 1f, 15f, "mm") / 1000f;
                j.WeldSkill = Slider("Welder skill", j.WeldSkill * 100f, 10f, 100f, "%") / 100f;
            }
            else
            {
                j.BoltCount = Mathf.RoundToInt(Slider("Bolts", j.BoltCount, 1f, 12f, ""));
                j.BoltDiameter = Mathf.Round(Slider("Bolt size M", j.BoltDiameter * 1000f, 4f, 24f, "")) / 1000f;
                j.BoltGrade = (BoltGrade)GUILayout.Toolbar((int)j.BoltGrade, new[] { "4.6", "8.8", "10.9" });
                j.Tightness = Slider("Tightened to", j.Tightness * 100f / 0.75f, 5f, 130f, "% of spec") / 100f * 0.75f;
            }
        }

        float Slider(string label, float value, float min, float max, string unit)
        {
            GUILayout.BeginHorizontal();
            GUILayout.Label(string.Format("{0}: {1:0.#} {2}", label, value, unit), GUILayout.Width(170));
            value = GUILayout.HorizontalSlider(value, min, max);
            GUILayout.EndHorizontal();
            return value;
        }

        void EnsureStyles()
        {
            if (_big != null) return;
            _big = new GUIStyle(GUI.skin.label) { fontStyle = FontStyle.Bold, fontSize = 14 };
            _small = new GUIStyle(GUI.skin.label) { fontSize = 11, wordWrap = true };
            _value = new GUIStyle(GUI.skin.label) { fontStyle = FontStyle.Bold, fontSize = 14, alignment = TextAnchor.MiddleRight };
            _redButton = new GUIStyle(GUI.skin.button) { fontStyle = FontStyle.Bold, fontSize = 14 };
        }
    }
}

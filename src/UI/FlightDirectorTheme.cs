using System.Globalization;
using UnityEngine;

namespace MuMech.FlightDirector.UI
{
    /// <summary>
    /// One visual language for Flight and Editor domains: colors, styles and shared rows.
    /// Styles are rebuilt only when GUI.skin changes; UI code never creates GUIStyles ad hoc.
    /// </summary>
    public static class FlightDirectorTheme
    {
        public static readonly Color Green = new Color(0.55f, 0.82f, 0.55f);
        public static readonly Color Orange = new Color(0.95f, 0.68f, 0.42f);
        public static readonly Color Blue = new Color(0.55f, 0.78f, 0.95f);
        public static readonly Color Muted = new Color(0.72f, 0.75f, 0.8f);
        public static readonly Color Warning = new Color(1f, 0.62f, 0.45f);

        private static GUISkin builtForSkin;
        private static GUIStyle title;
        private static GUIStyle small;
        private static GUIStyle status;
        private static GUIStyle fold;
        private static GUIStyle value;
        private static GUIStyle bigButton;
        private static GUIStyle section;

        public static GUIStyle Title { get { Ensure(); return title; } }
        public static GUIStyle Small { get { Ensure(); return small; } }
        public static GUIStyle Status { get { Ensure(); return status; } }
        public static GUIStyle Fold { get { Ensure(); return fold; } }
        public static GUIStyle Value { get { Ensure(); return value; } }
        public static GUIStyle BigButton { get { Ensure(); return bigButton; } }
        public static GUIStyle Section { get { Ensure(); return section; } }

        public static void Ensure()
        {
            GUISkin skin = GUI.skin;
            if (skin != null && ReferenceEquals(skin, builtForSkin) && title != null) return;
            builtForSkin = skin;

            title = new GUIStyle(GUI.skin.label)
            {
                fontSize = 14,
                fontStyle = FontStyle.Bold
            };
            small = new GUIStyle(GUI.skin.label)
            {
                fontSize = 11
            };
            status = new GUIStyle(GUI.skin.label)
            {
                fontSize = 11,
                wordWrap = true
            };
            fold = new GUIStyle(GUI.skin.button)
            {
                alignment = TextAnchor.MiddleLeft,
                fontStyle = FontStyle.Bold,
                fixedHeight = 22f
            };
            value = new GUIStyle(GUI.skin.label)
            {
                alignment = TextAnchor.MiddleCenter,
                fontSize = 11
            };
            bigButton = new GUIStyle(GUI.skin.button)
            {
                fontSize = 14,
                fontStyle = FontStyle.Bold,
                fixedHeight = 32f
            };
            section = new GUIStyle(GUI.skin.box)
            {
                padding = new RectOffset(6, 6, 4, 4)
            };
        }

        public static double StepperRow(string label, double current, double min, double max, double step, string format, string unit, float labelWidth = 152f)
        {
            Ensure();
            GUILayout.BeginHorizontal();
            GUILayout.Label(label, small, GUILayout.Width(labelWidth));
            if (GUILayout.Button("-", GUILayout.Width(24))) current = Mathf.Max((float)min, (float)(current - step));
            GUILayout.Label(current.ToString(format, CultureInfo.InvariantCulture) + " " + unit, value, GUILayout.Width(62));
            if (GUILayout.Button("+", GUILayout.Width(24))) current = Mathf.Min((float)max, (float)(current + step));
            GUILayout.EndHorizontal();
            return current;
        }

        public static void Separator()
        {
            GUILayout.Space(3);
        }
    }
}

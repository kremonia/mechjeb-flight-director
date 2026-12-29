using System;
using System.Collections.Generic;
using System.Globalization;
using UnityEngine;
using MuMech.FlightDirector;
using MuMech.FlightDirector.UI;

namespace MuMech
{
    /// <summary>
    /// Own-code docking alignment helper: live camera from the selected own docking port
    /// with a target marker overlay, plus a DPAI-style alignment gauge (target axis
    /// deviation + roll) and numeric closing/offset readouts. Advisory only: it never
    /// writes attitude, throttle or RCS controls.
    /// </summary>
    public class MechJebModuleDockingWindow : DisplayModule
    {
        private const float WindowWidth = 340f;
        private const float ContentWidth = 320f;
        private const float DisplaySizePx = 320f;
        private const int RenderSize = 480;
        private const float ReadoutStripHeight = 54f;
        private const float CameraFovDeg = 55f;
        private const float CameraForwardOffsetM = 0.10f;
        private const float AlignmentRangeDeg = 20f;
        private const float CdiRangeDeg = 45f;
        private const float VelocityRangeMS = 1.5f;
        private static readonly Color VelocityColor = new Color(1f, 0.90f, 0.25f, 1f);
        private static readonly Color AlignmentColor = new Color(1f, 0.62f, 0.22f, 1f);
        private static readonly Color CdiColor = new Color(0.35f, 0.90f, 0.45f, 0.90f);
        private static readonly Color SchematicBackground = new Color(0.035f, 0.05f, 0.075f, 1f);

        private readonly List<ModuleDockingNode> sourcePorts = new List<ModuleDockingNode>(4);
        private readonly List<ModuleDockingNode> targetPorts = new List<ModuleDockingNode>(8);
        private ModuleDockingNode selectedSource;
        private ModuleDockingNode selectedTarget;
        private Vessel targetVessel;
        private Vessel cachedVessel;
        private ITargetable cachedVesselTarget;
        private int cachedPartCount = -1;
        private float nextPortRefresh;

        private DockingGeometryResult geometry = DockingGeometryResult.Invalid;
        private bool schematicView;
        private string statusText = "No data";
        private Color statusColor = Color.white;

        private Camera dockCamera;
        private GameObject dockCameraObject;
        private RenderTexture renderTexture;
        private Texture2D whiteTexture;
        private Texture2D ringTexture;
        private Texture2D dotTexture;
        private GUILayoutOption[] windowOptions;
        private bool vesselEventsHooked;

        public MechJebModuleDockingWindow(MechJebCore core) : base(core)
        {
            Priority = 901;
            Enabled = false;
            ShowInFlight = true;
            ShowInEditor = false;
            Hidden = true;
        }

        public override string GetName() => "Docking Alignment";
        public override string IconName() => "Docking Alignment";

        protected override GUILayoutOption[] WindowOptions()
        {
            if (windowOptions == null)
                windowOptions = new[] { GUILayout.Width(WindowWidth) };
            return windowOptions;
        }

        protected override void OnModuleEnabled()
        {
            base.OnModuleEnabled();
            HookVesselEvents();
        }

        protected override void OnModuleDisabled()
        {
            UnhookVesselEvents();
            DisableCamera();
            base.OnModuleDisabled();
        }

        public override void OnDestroy()
        {
            UnhookVesselEvents();
            CleanupResources();
            base.OnDestroy();
        }

        private void HookVesselEvents()
        {
            if (vesselEventsHooked) return;
            try
            {
                GameEvents.onVesselChange.Add(OnVesselChanged);
                vesselEventsHooked = true;
            }
            catch (Exception) { }
        }

        private void UnhookVesselEvents()
        {
            if (!vesselEventsHooked) return;
            vesselEventsHooked = false;
            try { GameEvents.onVesselChange.Remove(OnVesselChanged); }
            catch (Exception) { }
        }

        private void OnVesselChanged(Vessel v)
        {
            if (v == null || v != Vessel) DisableCamera();
        }

        // ------------------------------------------------------------------
        // Update: snapshots and camera (never physics/control)
        // ------------------------------------------------------------------
        public override void OnUpdate()
        {
            if (!HighLogic.LoadedSceneIsFlight || Vessel == null || Vessel != FlightGlobals.ActiveVessel || !ShowInFlight)
            {
                DisableCamera();
                return;
            }
            HookVesselEvents();
            EnsureResources();
            if (cachedVessel != Vessel)
            {
                cachedVessel = Vessel;
                selectedSource = null;
                selectedTarget = null;
                targetVessel = null;
                nextPortRefresh = 0f;
            }
            RefreshPortsIfNeeded(false);
            UpdateGeometryAndCamera();
        }

        private void EnsureResources()
        {
            if (whiteTexture == null)
            {
                whiteTexture = new Texture2D(1, 1, TextureFormat.RGBA32, false);
                whiteTexture.SetPixel(0, 0, Color.white);
                whiteTexture.Apply();
                whiteTexture.hideFlags = HideFlags.HideAndDontSave;
            }
            if (ringTexture == null)
                ringTexture = BuildRingTexture(128, 0.88f, 0.085f);
            if (dotTexture == null)
                dotTexture = BuildDotTexture(64, 0.90f);
            if (dockCamera == null)
            {
                dockCameraObject = new GameObject("FlightDirectorDockingCamera");
                dockCameraObject.hideFlags = HideFlags.HideAndDontSave;
                dockCamera = dockCameraObject.AddComponent<Camera>();
                dockCamera.enabled = false;
                dockCamera.depth = -10f;
                dockCamera.clearFlags = CameraClearFlags.SolidColor;
                dockCamera.backgroundColor = new Color(0.012f, 0.016f, 0.025f, 1f);
                dockCamera.nearClipPlane = 0.04f;
                dockCamera.farClipPlane = 6000f;
                dockCamera.fieldOfView = CameraFovDeg;
                dockCamera.allowHDR = false;
                dockCamera.allowMSAA = false;
                dockCamera.useOcclusionCulling = false;
                Camera main = FlightCamera.fetch != null ? FlightCamera.fetch.mainCamera : Camera.main;
                if (main != null) dockCamera.cullingMask = main.cullingMask;
            }
            if (renderTexture == null)
            {
                renderTexture = new RenderTexture(RenderSize, RenderSize, 24, RenderTextureFormat.ARGB32,
                    RenderTextureReadWrite.Default);
                renderTexture.name = "FlightDirectorDockingRT";
                renderTexture.antiAliasing = 1;
                renderTexture.filterMode = FilterMode.Bilinear;
                renderTexture.wrapMode = TextureWrapMode.Clamp;
                renderTexture.hideFlags = HideFlags.HideAndDontSave;
                renderTexture.Create();
                dockCamera.targetTexture = renderTexture;
            }
        }

        private void DisableCamera()
        {
            if (dockCamera != null) dockCamera.enabled = false;
        }

        private void CleanupResources()
        {
            if (dockCamera != null)
            {
                dockCamera.enabled = false;
                dockCamera.targetTexture = null;
            }
            if (renderTexture != null)
            {
                renderTexture.Release();
                UnityEngine.Object.Destroy(renderTexture);
                renderTexture = null;
            }
            if (dockCameraObject != null)
            {
                UnityEngine.Object.Destroy(dockCameraObject);
                dockCameraObject = null;
                dockCamera = null;
            }
            if (whiteTexture != null) { UnityEngine.Object.Destroy(whiteTexture); whiteTexture = null; }
            if (ringTexture != null) { UnityEngine.Object.Destroy(ringTexture); ringTexture = null; }
            if (dotTexture != null) { UnityEngine.Object.Destroy(dotTexture); dotTexture = null; }
        }

        private static Texture2D BuildRingTexture(int size, float radius, float thickness)
        {
            var tex = new Texture2D(size, size, TextureFormat.RGBA32, false);
            var pixels = new Color[size * size];
            float aa = 1.5f / size;
            float half = thickness * 0.5f;
            for (int y = 0; y < size; y++)
            {
                float dy = ((y + 0.5f) / size) * 2f - 1f;
                for (int x = 0; x < size; x++)
                {
                    float dx = ((x + 0.5f) / size) * 2f - 1f;
                    float d = Mathf.Sqrt(dx * dx + dy * dy);
                    float a = Mathf.Clamp01((half + aa - Mathf.Abs(d - radius)) / (2f * aa));
                    pixels[y * size + x] = new Color(1f, 1f, 1f, a);
                }
            }
            tex.SetPixels(pixels);
            tex.Apply();
            tex.wrapMode = TextureWrapMode.Clamp;
            tex.filterMode = FilterMode.Bilinear;
            tex.hideFlags = HideFlags.HideAndDontSave;
            return tex;
        }

        private static Texture2D BuildDotTexture(int size, float radius)
        {
            var tex = new Texture2D(size, size, TextureFormat.RGBA32, false);
            var pixels = new Color[size * size];
            float aa = 1.5f / size;
            for (int y = 0; y < size; y++)
            {
                float dy = ((y + 0.5f) / size) * 2f - 1f;
                for (int x = 0; x < size; x++)
                {
                    float dx = ((x + 0.5f) / size) * 2f - 1f;
                    float d = Mathf.Sqrt(dx * dx + dy * dy);
                    float a = Mathf.Clamp01((radius + aa - d) / (2f * aa));
                    pixels[y * size + x] = new Color(1f, 1f, 1f, a);
                }
            }
            tex.SetPixels(pixels);
            tex.Apply();
            tex.wrapMode = TextureWrapMode.Clamp;
            tex.filterMode = FilterMode.Bilinear;
            tex.hideFlags = HideFlags.HideAndDontSave;
            return tex;
        }

        // ------------------------------------------------------------------
        // Port selection
        // ------------------------------------------------------------------
        private void RefreshPortsIfNeeded(bool force)
        {
            float now = Time.realtimeSinceStartup;
            ITargetable kspTarget = FlightGlobals.fetch != null ? FlightGlobals.fetch.VesselTarget : null;
            int partCount = Vessel != null && Vessel.parts != null ? Vessel.parts.Count : 0;
            if (!force && now < nextPortRefresh && ReferenceEquals(kspTarget, cachedVesselTarget) &&
                cachedPartCount == partCount)
                return;
            nextPortRefresh = now + 0.2f;
            cachedVesselTarget = kspTarget;
            cachedPartCount = partCount;

            CollectDockingPorts(Vessel, sourcePorts);

            ModuleDockingNode directTarget = kspTarget as ModuleDockingNode;
            Vessel tv = directTarget != null ? directTarget.vessel : (kspTarget != null ? kspTarget.GetVessel() : null);
            if (tv == Vessel) tv = null;
            targetVessel = tv;

            if (selectedSource != null && !sourcePorts.Contains(selectedSource)) selectedSource = null;
            if (selectedSource == null)
            {
                selectedSource = FindReferencePort();
                if (selectedSource == null && sourcePorts.Count > 0 && tv != null && tv.loaded)
                {
                    Vector3 referencePos = directTarget != null && directTarget.GetTransform() != null
                        ? directTarget.GetTransform().position
                        : (tv.GetTransform() != null ? tv.GetTransform().position : (Vector3)tv.CoM);
                    selectedSource = FindNearestSource(referencePos);
                }
                if (selectedSource == null && sourcePorts.Count > 0) selectedSource = sourcePorts[0];
            }

            targetPorts.Clear();
            if (tv != null && tv.loaded && tv.parts != null)
            {
                for (int pi = 0; pi < tv.parts.Count; pi++)
                {
                    Part part = tv.parts[pi];
                    if (part == null || part.Modules == null) continue;
                    for (int mi = 0; mi < part.Modules.Count; mi++)
                    {
                        ModuleDockingNode node = part.Modules[mi] as ModuleDockingNode;
                        if (node == null || node.GetTransform() == null) continue;
                        if (!IsPortFree(node)) continue;
                        if (selectedSource != null && !ArePortsCompatible(selectedSource, node)) continue;
                        targetPorts.Add(node);
                    }
                }
            }

            if (selectedTarget != null && !targetPorts.Contains(selectedTarget)) selectedTarget = null;
            if (selectedTarget == null && directTarget != null && targetPorts.Contains(directTarget))
                selectedTarget = directTarget;
            if (selectedTarget == null && targetPorts.Count > 0)
            {
                Vector3 referencePos = selectedSource != null && selectedSource.GetTransform() != null
                    ? selectedSource.GetTransform().position
                    : (Vector3)Vessel.CoM;
                selectedTarget = FindNearestTarget(referencePos);
            }
        }

        private static void CollectDockingPorts(Vessel vessel, List<ModuleDockingNode> sink)
        {
            sink.Clear();
            if (vessel == null || vessel.parts == null) return;
            for (int pi = 0; pi < vessel.parts.Count; pi++)
            {
                Part part = vessel.parts[pi];
                if (part == null || part.Modules == null) continue;
                for (int mi = 0; mi < part.Modules.Count; mi++)
                {
                    ModuleDockingNode node = part.Modules[mi] as ModuleDockingNode;
                    if (node != null && node.GetTransform() != null) sink.Add(node);
                }
            }
        }

        private ModuleDockingNode FindReferencePort()
        {
            Part refPart = Vessel.GetReferenceTransformPart();
            Transform refTransform = Vessel.ReferenceTransform;
            if (refPart == null || refTransform == null || refPart.Modules == null) return null;
            ModuleDockingNode best = null;
            double bestAngle = 2.0;
            Vector3 refUp = refTransform.up;
            for (int i = 0; i < refPart.Modules.Count; i++)
            {
                ModuleDockingNode node = refPart.Modules[i] as ModuleDockingNode;
                if (node == null) continue;
                Transform t = node.GetTransform();
                if (t == null) continue;
                double dot = FlightDirectorMath.Clamp(Vector3d.Dot((Vector3d)t.forward, (Vector3d)refUp), -1.0, 1.0);
                double angle = Math.Acos(dot) * FlightDirectorMath.RadToDeg;
                if (angle < bestAngle) { bestAngle = angle; best = node; }
            }
            return best;
        }

        private ModuleDockingNode FindNearestSource(Vector3 referencePos)
        {
            ModuleDockingNode best = null;
            float bestSqr = float.MaxValue;
            for (int i = 0; i < sourcePorts.Count; i++)
            {
                ModuleDockingNode node = sourcePorts[i];
                Transform t = node.GetTransform();
                if (t == null) continue;
                float sqr = (t.position - referencePos).sqrMagnitude;
                if (sqr < bestSqr) { bestSqr = sqr; best = node; }
            }
            return best;
        }

        private ModuleDockingNode FindNearestTarget(Vector3 referencePos)
        {
            ModuleDockingNode best = null;
            float bestSqr = float.MaxValue;
            for (int i = 0; i < targetPorts.Count; i++)
            {
                ModuleDockingNode node = targetPorts[i];
                Transform t = node.GetTransform();
                if (t == null) continue;
                float sqr = (t.position - referencePos).sqrMagnitude;
                if (sqr < bestSqr) { bestSqr = sqr; best = node; }
            }
            return best;
        }

        private static bool IsPortFree(ModuleDockingNode node)
        {
            string state = node != null ? node.state : null;
            if (string.IsNullOrEmpty(state)) return true;
            return !state.StartsWith("Docked", StringComparison.Ordinal) && state != "PreAttached";
        }

        internal static bool ArePortsCompatible(ModuleDockingNode source, ModuleDockingNode target)
        {
            if (source == null || target == null) return false;
            if (source.gendered != target.gendered) return false;
            if (source.gendered && source.genderFemale == target.genderFemale) return false;
            string a = source.nodeType;
            string b = target.nodeType;
            if (string.IsNullOrEmpty(a) || string.IsNullOrEmpty(b)) return false;
            string[] sa = a.Split(',');
            string[] sb = b.Split(',');
            for (int i = 0; i < sa.Length; i++)
            {
                string ta = sa[i].Trim();
                if (ta.Length == 0) continue;
                for (int j = 0; j < sb.Length; j++)
                    if (string.Equals(ta, sb[j].Trim(), StringComparison.OrdinalIgnoreCase)) return true;
            }
            return false;
        }

        private void CycleSource(int direction)
        {
            if (sourcePorts.Count == 0) return;
            int idx = selectedSource != null ? sourcePorts.IndexOf(selectedSource) : -1;
            int next = idx < 0
                ? (direction > 0 ? 0 : sourcePorts.Count - 1)
                : (idx + direction + sourcePorts.Count) % sourcePorts.Count;
            selectedSource = sourcePorts[next];
            RefreshPortsIfNeeded(true);
        }

        private void CycleTarget(int direction)
        {
            if (targetPorts.Count == 0) return;
            int idx = selectedTarget != null ? targetPorts.IndexOf(selectedTarget) : -1;
            int next = idx < 0
                ? (direction > 0 ? 0 : targetPorts.Count - 1)
                : (idx + direction + targetPorts.Count) % targetPorts.Count;
            selectedTarget = targetPorts[next];
            if (selectedTarget != null && Vessel != null && Vessel.isActiveVessel && FlightGlobals.fetch != null)
            {
                try { FlightGlobals.fetch.SetVesselTarget(selectedTarget, true); }
                catch (Exception) { }
            }
            RefreshPortsIfNeeded(true);
        }

        private string SourceLabel()
        {
            if (selectedSource == null) return "no port";
            string name = PortTitle(selectedSource);
            return sourcePorts.Count > 1 ? name + " (" + (sourcePorts.IndexOf(selectedSource) + 1) + "/" + sourcePorts.Count + ")" : name;
        }

        private string TargetLabel()
        {
            if (selectedTarget == null)
            {
                if (targetVessel == null) return "no target";
                if (!targetVessel.loaded) return "not loaded";
                return targetPorts.Count == 0 ? "no ports" : "select port";
            }
            string name = PortTitle(selectedTarget);
            return targetPorts.Count > 1 ? name + " (" + (targetPorts.IndexOf(selectedTarget) + 1) + "/" + targetPorts.Count + ")" : name;
        }

        private static string PortTitle(ModuleDockingNode node)
        {
            Part part = node != null ? node.part : null;
            if (part != null)
            {
                if (part.partInfo != null && !string.IsNullOrEmpty(part.partInfo.title)) return part.partInfo.title;
                if (!string.IsNullOrEmpty(part.name)) return part.name;
            }
            return "docking port";
        }

        // ------------------------------------------------------------------
        // Geometry and camera
        // ------------------------------------------------------------------
        private void UpdateGeometryAndCamera()
        {
            geometry = DockingGeometryResult.Invalid;

            Transform sourceTransform = selectedSource != null ? selectedSource.GetTransform() : null;
            if (sourceTransform == null)
            {
                DisableCamera();
                statusText = "No docking port on vessel";
                statusColor = FlightDirectorTheme.Warning;
                return;
            }

            Vector3 sourceForward = sourceTransform.forward;
            Vector3 sourceUp = sourceTransform.up;
            Vector3 camPos = sourceTransform.position + sourceForward * CameraForwardOffsetM;
            Quaternion camRot = Quaternion.LookRotation(sourceForward, sourceUp);
            if (dockCamera != null)
            {
                dockCamera.transform.position = camPos;
                dockCamera.transform.rotation = camRot;
                dockCamera.aspect = 1f;
                dockCamera.enabled = !schematicView;
            }

            Transform targetTransform = selectedTarget != null ? selectedTarget.GetTransform() : null;
            if (targetTransform == null)
            {
                UpdateStatusNoGeometry();
                return;
            }

            Vessel tv = targetVessel;
            if (tv == null)
            {
                UpdateStatusNoGeometry();
                return;
            }

            Vector3d sourceVel = (Vector3d)Vessel.obt_velocity;
            Vector3d targetVel = (Vector3d)tv.obt_velocity;
            try
            {
                Vector3d sourceArm = (Vector3d)sourceTransform.position - Vessel.CoM;
                Vector3d targetArm = (Vector3d)targetTransform.position - tv.CoM;
                sourceVel += Vector3d.Cross((Vector3d)Vessel.angularVelocity, sourceArm);
                targetVel += Vector3d.Cross((Vector3d)tv.angularVelocity, targetArm);
            }
            catch (Exception) { }

            var input = new DockingGeometryInput(
                (Vector3d)sourceTransform.position,
                (Vector3d)sourceForward,
                (Vector3d)sourceTransform.right,
                (Vector3d)sourceUp,
                (Vector3d)targetTransform.position,
                (Vector3d)targetTransform.forward,
                (Vector3d)targetTransform.up,
                sourceVel - targetVel);
            geometry = DockingGeometry.Evaluate(in input);
            UpdateStatusGeometry();
        }

        private bool AnyDockedSourcePort()
        {
            for (int i = 0; i < sourcePorts.Count; i++)
            {
                ModuleDockingNode node = sourcePorts[i];
                string state = node != null ? node.state : null;
                if (!string.IsNullOrEmpty(state) && state.StartsWith("Docked", StringComparison.Ordinal)) return true;
            }
            return false;
        }

        private void UpdateStatusNoGeometry()
        {
            if (selectedTarget == null)
            {
                if (AnyDockedSourcePort())
                {
                    statusText = "Vessel already docked";
                    statusColor = FlightDirectorTheme.Green;
                }
                else if (targetVessel != null && !targetVessel.loaded)
                {
                    statusText = "Target not loaded (move closer)";
                    statusColor = FlightDirectorTheme.Warning;
                }
                else if (targetVessel != null && targetPorts.Count == 0)
                {
                    statusText = "No free compatible ports on target";
                    statusColor = FlightDirectorTheme.Orange;
                }
                else if (FlightGlobals.fetch == null || FlightGlobals.fetch.VesselTarget == null)
                {
                    statusText = "No target — select a vessel or port on the map";
                    statusColor = FlightDirectorTheme.Warning;
                }
                else
                {
                    statusText = "No target port";
                    statusColor = FlightDirectorTheme.Warning;
                }
                return;
            }
            statusText = "No target data";
            statusColor = FlightDirectorTheme.Warning;
        }

        private void UpdateStatusGeometry()
        {
            if (!geometry.Valid)
            {
                statusText = "No docking geometry";
                statusColor = FlightDirectorTheme.Warning;
                return;
            }
            if (!geometry.TargetAhead)
            {
                statusText = "Target behind port — turn around";
                statusColor = FlightDirectorTheme.Warning;
                return;
            }
            bool orient = geometry.AxisAligned(1.0);
            bool offset = geometry.OffsetAligned(0.15);
            if (orient && offset)
            {
                statusText = "Aligned — ready to dock";
                statusColor = FlightDirectorTheme.Green;
            }
            else if (orient)
            {
                statusText = "Axis aligned — center X/Y offset";
                statusColor = FlightDirectorTheme.Blue;
            }
            else if (offset)
            {
                statusText = "Offset small — align the axis";
                statusColor = FlightDirectorTheme.Blue;
            }
            else
            {
                statusText = "Move toward the docking axis";
                statusColor = FlightDirectorTheme.Blue;
            }
        }

        // ------------------------------------------------------------------
        // IMGUI
        // ------------------------------------------------------------------
        protected override void WindowGUI(int windowID)
        {
            FlightDirectorTheme.Ensure();
            if (Vessel == null)
            {
                base.WindowGUI(windowID);
                return;
            }
            GUILayout.BeginVertical(GUILayout.Width(ContentWidth));

            GUILayout.BeginHorizontal();
            GUILayout.Label("Own port", FlightDirectorTheme.Small, GUILayout.Width(68));
            if (GUILayout.Button("<", GUILayout.Width(24))) CycleSource(-1);
            GUILayout.Label(SourceLabel(), FlightDirectorTheme.Small, GUILayout.ExpandWidth(true));
            if (GUILayout.Button(">", GUILayout.Width(24))) CycleSource(+1);
            GUILayout.EndHorizontal();

            GUILayout.BeginHorizontal();
            GUILayout.Label("Target", FlightDirectorTheme.Small, GUILayout.Width(68));
            if (GUILayout.Button("<", GUILayout.Width(24))) CycleTarget(-1);
            GUILayout.Label(TargetLabel(), FlightDirectorTheme.Small, GUILayout.ExpandWidth(true));
            if (GUILayout.Button(">", GUILayout.Width(24))) CycleTarget(+1);
            GUILayout.EndHorizontal();

            GUILayout.Space(2);
            Rect displayRect = GUILayoutUtility.GetRect(DisplaySizePx, DisplaySizePx,
                GUILayout.Width(DisplaySizePx), GUILayout.Height(DisplaySizePx));
            DrawDisplay(displayRect);

            GUILayout.Space(4);
            if (GUILayout.Button(schematicView ? "View: Schematic" : "View: Camera", GUILayout.Width(ContentWidth)))
                schematicView = !schematicView;

            GUILayout.Space(2);
            Color oldColor = GUI.contentColor;
            GUI.contentColor = statusColor;
            GUILayout.Label(statusText, FlightDirectorTheme.Status, GUILayout.Width(ContentWidth));
            GUI.contentColor = oldColor;

            GUILayout.EndVertical();
            base.WindowGUI(windowID);
        }

        private void DrawDisplay(Rect rect)
        {
            if (Event.current.type != EventType.Repaint) return;

            if (!schematicView && dockCamera != null && dockCamera.enabled && renderTexture != null)
            {
                GUI.color = Color.white;
                GUI.DrawTexture(rect, renderTexture, ScaleMode.StretchToFill, false);
            }
            else
            {
                Color old = GUI.color;
                GUI.color = SchematicBackground;
                GUI.DrawTexture(rect, whiteTexture, ScaleMode.StretchToFill, false);
                GUI.color = old;
            }
            DrawRectOutline(rect, new Color(0.30f, 0.36f, 62f / 255f, 0.95f), 1.2f);

            float cx = rect.x + rect.width * 0.5f;
            float cy = rect.y + rect.height * 0.5f;      // must match the camera image centre
            Rect field = rect;

            DrawAxisScale(field, cx, cy);

            if (geometry.Valid)
            {
                DrawRollArc(rect, cx);
                if (geometry.TargetAhead) DrawCdiLines(field, cx, cy);
                DrawAlignmentMarker(field, cx, cy);
                DrawVelocityLines(field, cx, cy);
            }

            DrawCenterReticle(cx, cy);

            if (geometry.Valid) DrawReadoutStrip(rect);
            else
            {
                Color old = GUI.contentColor;
                GUI.contentColor = FlightDirectorTheme.Muted;
                GUI.Label(new Rect(rect.x, cy - 10f, rect.width, 20f), "No docking data", FlightDirectorTheme.Value);
                GUI.contentColor = old;
            }
        }

        private void DrawAxisScale(Rect field, float cx, float cy)
        {
            Color axis = new Color(0.85f, 0.90f, 0.95f, 0.24f);
            DrawGuiLine(new Vector2(field.xMin + 8f, cy), new Vector2(field.xMax - 8f, cy), axis, 1f);
            DrawGuiLine(new Vector2(cx, field.yMin + 8f), new Vector2(cx, field.yMax - ReadoutStripHeight - 4f), axis, 1f);
            float step = field.width / 20f;
            for (int i = -7; i <= 7; i++)
            {
                if (i == 0) continue;
                float off = i * step;
                DrawGuiLine(new Vector2(cx + off, cy - 4f), new Vector2(cx + off, cy + 4f), axis, 1f);
                DrawGuiLine(new Vector2(cx - 4f, cy + off), new Vector2(cx + 4f, cy + off), axis, 1f);
            }
        }

        private void DrawCenterReticle(float cx, float cy)
        {
            Color c = new Color(0.95f, 0.97f, 1f, 0.85f);
            DrawOutlinedLine(new Vector2(cx - 13f, cy), new Vector2(cx - 4f, cy), c, 1.6f);
            DrawOutlinedLine(new Vector2(cx + 4f, cy), new Vector2(cx + 13f, cy), c, 1.6f);
            DrawOutlinedLine(new Vector2(cx, cy - 13f), new Vector2(cx, cy - 4f), c, 1.6f);
            DrawOutlinedLine(new Vector2(cx, cy + 4f), new Vector2(cx, cy + 13f), c, 1.6f);
        }

        private void DrawRollArc(Rect rect, float cx)
        {
            float arcCx = cx;
            float arcCy = rect.y + rect.height * 0.30f;
            float radius = rect.width * 0.225f;
            Color arcColor = new Color(0.85f, 0.90f, 0.95f, 0.35f);

            const int segments = 24;
            Vector2 prev = Vector2.zero;
            for (int i = 0; i <= segments; i++)
            {
                float angle = (-60f + 120f * i / segments) * Mathf.Deg2Rad;
                Vector2 p = new Vector2(arcCx + Mathf.Sin(angle) * radius, arcCy - Mathf.Cos(angle) * radius);
                if (i > 0) DrawGuiLine(prev, p, arcColor, 1.2f);
                prev = p;
            }
            for (int deg = -60; deg <= 60; deg += 10)
            {
                float angle = deg * Mathf.Deg2Rad;
                Vector2 dir = new Vector2(Mathf.Sin(angle), -Mathf.Cos(angle));
                float inner = radius - ((deg % 30 == 0) ? 6f : 3f);
                DrawGuiLine(new Vector2(arcCx, arcCy) + dir * inner, new Vector2(arcCx, arcCy) + dir * (radius + 2f),
                    arcColor, 1.2f);
            }

            float roll = (float)FlightDirectorMath.Clamp(geometry.RollErrorDeg, -60.0, 60.0);
            float rollAngle = roll * Mathf.Deg2Rad;
            Vector2 rollDir = new Vector2(Mathf.Sin(rollAngle), -Mathf.Cos(rollAngle));
            Vector2 markerA = new Vector2(arcCx, arcCy) + rollDir * (radius - 4f);
            Vector2 markerB = new Vector2(arcCx, arcCy) + rollDir * (radius + 10f);
            DrawOutlinedLine(markerA, markerB, AlignmentColor, 2.6f);
        }

        private void DrawCdiLines(Rect field, float cx, float cy)
        {
            double axial = geometry.AxialDistanceM;
            if (axial <= 1e-6) return;
            double lateralAngle = Math.Atan2(geometry.LateralOffsetM, axial) * FlightDirectorMath.RadToDeg;
            double verticalAngle = Math.Atan2(geometry.VerticalOffsetM, axial) * FlightDirectorMath.RadToDeg;
            float nx = (float)FlightDirectorMath.Clamp(lateralAngle / CdiRangeDeg, -1.0, 1.0);
            float ny = (float)FlightDirectorMath.Clamp(verticalAngle / CdiRangeDeg, -1.0, 1.0);

            float rangeX = field.width * 0.5f - 8f;
            float rangeY = Mathf.Min(cy - (field.yMin + 8f), field.yMax - ReadoutStripHeight - 6f - cy);
            float x = cx + nx * rangeX;
            float y = cy - ny * rangeY;
            DrawOutlinedLine(new Vector2(x, field.yMin + 6f),
                new Vector2(x, field.yMax - ReadoutStripHeight - 4f), CdiColor, 2.2f);
            DrawOutlinedLine(new Vector2(field.xMin + 6f, y), new Vector2(field.xMax - 6f, y), CdiColor, 2.2f);
        }

        private void DrawAlignmentMarker(Rect field, float cx, float cy)
        {
            double yawN = geometry.YawErrorDeg / AlignmentRangeDeg;
            double pitchN = geometry.PitchErrorDeg / AlignmentRangeDeg;
            double mag = Math.Sqrt(yawN * yawN + pitchN * pitchN);
            float range = field.width * 0.30f;

            if (mag > 1.0)
            {
                float dx = (float)(yawN / mag);
                float dy = (float)(-pitchN / mag);
                Vector2 pos = new Vector2(cx + dx * range, cy + dy * range);
                Vector2 dir = new Vector2(dx, dy);
                Vector2 perp = new Vector2(-dy, dx);
                Vector2 tip = pos + dir * 12f;
                Vector2 baseCenter = pos - dir * 6f;
                DrawOutlinedLine(baseCenter + perp * 8f, tip, AlignmentColor, 2.6f);
                DrawOutlinedLine(baseCenter - perp * 8f, tip, AlignmentColor, 2.6f);
                return;
            }

            float x = cx + (float)yawN * range;
            float y = cy - (float)pitchN * range;
            DrawMarker(x, y, 38f, 9f, AlignmentColor, true);
        }

        private void DrawVelocityLines(Rect field, float cx, float cy)
        {
            double vxRaw = geometry.LateralVelocityMS / VelocityRangeMS;
            double vyRaw = geometry.VerticalVelocityMS / VelocityRangeMS;
            float vx = (float)FlightDirectorMath.Clamp(vxRaw, -1.0, 1.0);
            float vy = (float)FlightDirectorMath.Clamp(vyRaw, -1.0, 1.0);
            float rangeX = field.width * 0.5f - 8f;
            float rangeY = Mathf.Min(cy - (field.yMin + 8f), field.yMax - ReadoutStripHeight - 6f - cy);
            float x = cx + vx * rangeX;
            float y = cy - vy * rangeY;
            Color cxColor = Math.Abs(vxRaw) > 1.0 ? new Color(1f, 0.55f, 0.22f, 0.95f) : VelocityColor;
            Color cyColor = Math.Abs(vyRaw) > 1.0 ? new Color(1f, 0.55f, 0.22f, 0.95f) : VelocityColor;
            DrawOutlinedLine(new Vector2(x, field.yMin + 6f),
                new Vector2(x, field.yMax - ReadoutStripHeight - 4f), cxColor, 2.2f);
            DrawOutlinedLine(new Vector2(field.xMin + 6f, y), new Vector2(field.xMax - 6f, y), cyColor, 2.2f);
        }

        private void DrawMarker(float x, float y, float size, float dotSize, Color color, bool filled)
        {
            float half = size * 0.5f;
            Color old = GUI.color;
            GUI.color = new Color(0f, 0f, 0f, 0.50f);
            GUI.DrawTexture(new Rect(x - half - 4f, y - half - 4f, size + 8f, size + 8f), dotTexture,
                ScaleMode.StretchToFill, true);
            GUI.color = color;
            GUI.DrawTexture(new Rect(x - half, y - half, size, size), ringTexture, ScaleMode.StretchToFill, true);
            if (filled)
            {
                GUI.DrawTexture(new Rect(x - dotSize * 0.5f, y - dotSize * 0.5f, dotSize, dotSize), dotTexture,
                    ScaleMode.StretchToFill, true);
            }
            GUI.color = old;
        }

        private void DrawReadoutStrip(Rect rect)
        {
            float stripH = ReadoutStripHeight;
            Rect strip = new Rect(rect.x + 1f, rect.yMax - stripH, rect.width - 2f, stripH - 1f);
            Color oldColor = GUI.color;
            GUI.color = new Color(0f, 0f, 0f, 0.58f);
            GUI.DrawTexture(strip, whiteTexture, ScaleMode.StretchToFill, false);
            GUI.color = oldColor;

            if (!geometry.Valid) return;
            float hw = rect.width * 0.5f;
            float y = strip.y + 4f;
            Color oldContent = GUI.contentColor;
            GUI.contentColor = Color.white;
            GUI.Label(new Rect(strip.x, y, hw, 16f),
                string.Format(CultureInfo.InvariantCulture, "DST {0:F1} m", geometry.DistanceM), FlightDirectorTheme.Value);
            GUI.Label(new Rect(strip.x + hw, y, hw, 16f),
                string.Format(CultureInfo.InvariantCulture, "AXIAL {0:+0.00;-0.00;0.00} m/s", geometry.ClosureSpeedMS),
                FlightDirectorTheme.Value);
            y += 16f;
            GUI.Label(new Rect(strip.x, y, hw, 16f),
                string.Format(CultureInfo.InvariantCulture, "X {0:+0.00;-0.00}  Y {1:+0.00;-0.00} m",
                    geometry.LateralOffsetM, geometry.VerticalOffsetM), FlightDirectorTheme.Value);
            GUI.Label(new Rect(strip.x + hw, y, hw, 16f),
                string.Format(CultureInfo.InvariantCulture, "ROLL {0:+0.0;-0.0}°", geometry.RollErrorDeg),
                FlightDirectorTheme.Value);
            y += 16f;
            GUI.Label(new Rect(strip.x, y, hw, 16f),
                string.Format(CultureInfo.InvariantCulture, "YAW {0:+0.0;-0.0}°  PITCH {1:+0.0;-0.0}°",
                    geometry.YawErrorDeg, geometry.PitchErrorDeg), FlightDirectorTheme.Value);
            GUI.Label(new Rect(strip.x + hw, y, hw, 16f),
                string.Format(CultureInfo.InvariantCulture, "AXIS {0:F1}°", geometry.AxisErrorDeg),
                FlightDirectorTheme.Value);
            GUI.contentColor = oldContent;
        }

        private void DrawRing(Rect rect, Color color)
        {
            Color old = GUI.color;
            GUI.color = color;
            GUI.DrawTexture(rect, ringTexture, ScaleMode.StretchToFill, true);
            GUI.color = old;
        }

        private void DrawRectOutline(Rect rect, Color color, float width)
        {
            DrawGuiLine(new Vector2(rect.xMin, rect.yMin), new Vector2(rect.xMax, rect.yMin), color, width);
            DrawGuiLine(new Vector2(rect.xMax, rect.yMin), new Vector2(rect.xMax, rect.yMax), color, width);
            DrawGuiLine(new Vector2(rect.xMax, rect.yMax), new Vector2(rect.xMin, rect.yMax), color, width);
            DrawGuiLine(new Vector2(rect.xMin, rect.yMax), new Vector2(rect.xMin, rect.yMin), color, width);
        }

        private void DrawOutlinedLine(Vector2 a, Vector2 b, Color color, float width)
        {
            DrawGuiLine(a, b, new Color(0f, 0f, 0f, 0.45f), width + 2.2f);
            DrawGuiLine(a, b, color, width);
        }

        private void DrawGuiLine(Vector2 a, Vector2 b, Color color, float width)
        {
            Vector2 d = b - a;
            float len = d.magnitude;
            if (len < 0.01f) return;
            float angle = Mathf.Atan2(d.y, d.x) * Mathf.Rad2Deg;
            Matrix4x4 oldMatrix = GUI.matrix;
            Color oldColor = GUI.color;
            GUI.color = color;
            GUIUtility.RotateAroundPivot(angle, a);
            GUI.DrawTexture(new Rect(a.x, a.y - width * 0.5f, len, width), whiteTexture, ScaleMode.StretchToFill, true);
            GUI.matrix = oldMatrix;
            GUI.color = oldColor;
        }
    }
}

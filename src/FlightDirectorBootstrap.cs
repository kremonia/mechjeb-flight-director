using UnityEngine;

namespace MuMech
{
    /// <summary>
    /// Fallback loader: MechJebCore normally discovers ComputerModule subclasses in all
    /// loaded assemblies, but if the module registry was built before this assembly was
    /// loaded we add the Flight Director module explicitly. Also draws the docking
    /// alignment button attached to MechJeb's Docking Autopilot panel.
    /// </summary>
    [KSPAddon(KSPAddon.Startup.Flight, false)]
    public class FlightDirectorBootstrap : MonoBehaviour
    {
        private const string DockingButtonLabel = "Docking Alignment";
        private const string DockingButtonOpenLabel = "● Docking Alignment";
        private MechJebCore cachedCore;
        private Vessel cachedVessel;
        private MechJebModuleDockingGuidance cachedGuidance;
        private MechJebModuleDockingWindow cachedDockingWindow;

        void Update()
        {
            Vessel v = FlightGlobals.ActiveVessel;
            if (v == null)
            {
                ClearCache();
                return;
            }
            MechJebCore core = v.GetMasterMechJeb();
            if (core == null)
            {
                ClearCache();
                return;
            }
            if (core != cachedCore || v != cachedVessel)
            {
                cachedCore = core;
                cachedVessel = v;
                cachedGuidance = null;
                cachedDockingWindow = null;
            }
            if (core.GetComputerModule<MechJebModuleFlightDirector>() == null)
            {
                var module = new MechJebModuleFlightDirector(core);
                core.AddComputerModule(module);
            }
            if (cachedDockingWindow == null)
            {
                cachedDockingWindow = core.GetComputerModule<MechJebModuleDockingWindow>();
                if (cachedDockingWindow == null)
                {
                    cachedDockingWindow = new MechJebModuleDockingWindow(core);
                    core.AddComputerModule(cachedDockingWindow);
                }
            }
            if (cachedGuidance == null)
                cachedGuidance = core.GetComputerModule<MechJebModuleDockingGuidance>();
        }

        private void ClearCache()
        {
            cachedCore = null;
            cachedVessel = null;
            cachedGuidance = null;
            cachedDockingWindow = null;
        }

        void OnGUI()
        {
            if (!HighLogic.LoadedSceneIsFlight) return;
            if (cachedCore == null || !cachedCore.ShowGui) return;
            MechJebModuleDockingGuidance guidance = cachedGuidance;
            if (guidance == null || !guidance.Enabled || !guidance.ShowInCurrentScene) return;
            Rect w = guidance.WindowPos;
            if (w.width < 40f || w.height < 10f) return;

            Matrix4x4 oldMatrix = GUI.matrix;
            GUISkin oldSkin = GUI.skin;
            int oldDepth = GUI.depth;
            GUI.matrix = Matrix4x4.TRS(Vector3.zero, Quaternion.identity,
                new Vector3(GuiUtils.Scale, GuiUtils.Scale, 1f));
            if (GuiUtils.Skin != null) GUI.skin = GuiUtils.Skin;
            GUI.depth = -100;

            bool open = cachedDockingWindow != null && cachedDockingWindow.Enabled;
            float y = Mathf.Min(w.yMax + 2f, GuiUtils.ScaledScreenHeight - 24f);
            var rect = new Rect(w.xMin + 4f, y, w.width - 8f, 22f);
            if (GUI.Button(rect, open ? DockingButtonOpenLabel : DockingButtonLabel))
                ToggleDockingWindow();

            GUI.depth = oldDepth;
            GUI.skin = oldSkin;
            GUI.matrix = oldMatrix;
        }

        private void ToggleDockingWindow()
        {
            if (cachedCore == null) return;
            MechJebModuleDockingWindow win = cachedDockingWindow;
            if (win == null)
            {
                win = cachedCore.GetComputerModule<MechJebModuleDockingWindow>();
                if (win == null)
                {
                    win = new MechJebModuleDockingWindow(cachedCore);
                    cachedCore.AddComputerModule(win);
                }
                cachedDockingWindow = win;
            }
            win.Hidden = true;
            win.ShowInFlight = true;
            win.Enabled = !win.Enabled;
        }
    }
}

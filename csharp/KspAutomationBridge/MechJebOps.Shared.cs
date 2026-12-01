using System;
using System.Collections.Generic;
using System.Reflection;
using KSP.UI.Screens;
using MechJebLib.FuelFlowSimulation;
using MuMech;
using JObj = System.Collections.Generic.Dictionary<string, object>;

namespace KspAutomationBridge
{
    /// <summary>The MechJeb 2.15.3 calls (compile-verified against the installed MechJeb2.dll).</summary>
    internal static partial class MechJebOps
    {
        private static readonly string[] AbortModules = { "all", "ascent", "landing", "node", "rendezvous", "dock", "staging", "smartass", "predictor" };

        // MechJebCore instances (typed object so this class loads without MechJeb) whose autostager
        // /mj-execute-node claimed for the node executor. Main thread only.
        private static readonly List<object> NodeStagingClaims = new List<object>();

        // AutostageLimit saved when a claim pushed it to 0, restored on release. The vessel's saved
        // limit (e.g. left by an earlier ascent) can forbid staging below the current stage, which
        // silently turns autostage=true into "stop at the first burnout".
        private static readonly Dictionary<object, int> NodeStagingSavedLimits = new Dictionary<object, int>();

        private static readonly string[] PlanOperations =
        {
            "circularize", "apoapsis", "periapsis", "ellipticize", "eccentricity", "semi_major", "inclination", "lan",
            "longitude", "plane", "kill_rel_vel", "hohmann", "lambert", "interplanetary", "course_correction",
            "moon_return", "resonant_orbit"
        };

        public static JObj Invoke(string op, BridgeRequest req)
        {
            switch (op)
            {
                case "ascent": return Ascent(req);
                case "execute-node": return ExecuteNode(req);
                case "land": return Land(req);
                case "landing-prediction": return LandingPrediction(req);
                case "rendezvous": return Rendezvous(req);
                case "dock": return Dock(req);
                case "plan": return Plan(req);
                case "abort": return Abort(req);
                case "status": return Status(req);
                case "stage-stats": return StageStats(req);
                default: throw new BridgeException(404, "Unknown MechJeb operation '" + op + "'.");
            }
        }

        private static void SaveAndZeroAutostageLimit(MechJebCore core)
        {
            NodeStagingSavedLimits[core] = core.Staging.AutostageLimit.Val;
            core.Staging.AutostageLimit.Val = 0;
        }

        private static void RestoreAutostageLimit(MechJebCore core)
        {
            int saved;
            if (NodeStagingSavedLimits.TryGetValue(core, out saved))
            {
                core.Staging.AutostageLimit.Val = saved;
                NodeStagingSavedLimits.Remove(core);
            }
        }

        /// <summary>Releases autostager claims once their node executor is idle; called every frame.</summary>
        internal static void Tick()
        {
            for (int i = NodeStagingClaims.Count - 1; i >= 0; i--)
            {
                MechJebCore core = NodeStagingClaims[i] as MechJebCore;
                if (core == null) // destroyed with its vessel (Unity null)
                {
                    NodeStagingSavedLimits.Remove(core);
                    NodeStagingClaims.RemoveAt(i);
                    continue;
                }
                if (!core.Node.Enabled)
                {
                    core.Staging.Users.Remove(core.Node);
                    RestoreAutostageLimit(core);
                    NodeStagingClaims.RemoveAt(i);
                }
            }
        }

        // ------------------------------------------------------------------ shared

        private static MechJebCore RequireCore(out Vessel vessel)
        {
            vessel = Util.RequireActiveVessel();
            MechJebCore core = vessel.GetMasterMechJeb();
            if (core == null)
            {
                throw new BridgeException(409, "The active vessel has no MechJeb core.",
                    "Install MechJebForAll.cfg (adds MechJebCore to every command part) and reload, or add a MechJeb part.");
            }
            return core;
        }

        private static bool Set(BridgeRequest req, string key, EditableDoubleMult target, JObj applied)
        {
            double? v = req.Num(key);
            if (!v.HasValue)
            {
                return false;
            }
            target.Val = v.Value;
            applied[key] = v.Value;
            return true;
        }

        private static bool Set(BridgeRequest req, string key, EditableDouble target, JObj applied)
        {
            double? v = req.Num(key);
            if (!v.HasValue)
            {
                return false;
            }
            target.Val = v.Value;
            applied[key] = v.Value;
            return true;
        }

        private static bool Set(BridgeRequest req, string key, EditableInt target, JObj applied)
        {
            int? v = req.Int(key);
            if (!v.HasValue)
            {
                return false;
            }
            target.Val = v.Value;
            applied[key] = v.Value;
            return true;
        }

        private static bool? Flag(BridgeRequest req, string key, JObj applied)
        {
            bool? b = req.Bool(key);
            if (b.HasValue)
            {
                applied[key] = b.Value;
            }
            return b;
        }

        private static List<object> Nodes(Vessel vessel)
        {
            List<object> list = new List<object>();
            if (vessel.patchedConicSolver == null)
            {
                return list;
            }
            double now = Planetarium.GetUniversalTime();
            foreach (ManeuverNode n in vessel.patchedConicSolver.maneuverNodes)
            {
                JObj o = new JObj();
                o["ut"] = n.UT;
                o["timeTo_s"] = n.UT - now;
                o["prograde_mps"] = n.DeltaV.z;
                o["normal_mps"] = n.DeltaV.y;
                o["radial_mps"] = n.DeltaV.x;
                o["dv_mps"] = n.DeltaV.magnitude;
                list.Add(o);
            }
            return list;
        }

        private static ITargetable ResolveTarget(BridgeRequest req, bool required)
        {
            string bodyName = req.Str("targetBody");
            if (bodyName != null)
            {
                return Util.RequireBody(bodyName);
            }
            if (req.Has("targetPersistentId"))
            {
                return Util.ResolveVessel(req, "targetPersistentId", null, true);
            }
            string name = req.Str("target");
            if (name != null)
            {
                CelestialBody body = Util.FindBody(name);
                if (body != null)
                {
                    return body;
                }
                return Util.ResolveVessel(req, "targetPersistentId", "target", true);
            }
            if (required)
            {
                throw new BridgeException(400, "Missing target: pass targetPersistentId (vessel), target (vessel or body name) or targetBody.");
            }
            return null;
        }

        private static void SetTarget(MechJebCore core, ITargetable target)
        {
            // FlightGlobals only sets vessel.targetObject, which MechJeb reads on its next FixedUpdate;
            // setting core.Target directly avoids acting on a stale target in this frame.
            FlightGlobals.fetch.SetVesselTarget(target);
            core.Target.Set(target);
        }

        private static JObj TargetInfo(MechJebCore core)
        {
            JObj t = new JObj();
            MechJebModuleTargetController tc = core.Target;
            t["exists"] = tc.NormalTargetExists;
            t["name"] = tc.NormalTargetExists ? tc.Name : null;
            t["type"] = tc.Target != null ? tc.Target.GetType().Name : null;
            t["distance_m"] = tc.NormalTargetExists ? (object)(double)tc.Distance : null;
            t["relativeSpeed_mps"] = tc.NormalTargetExists ? (object)tc.RelativeVelocity.magnitude : null;
            if (tc.PositionTargetExists && tc.targetBody != null)
            {
                JObj p = new JObj();
                p["body"] = tc.targetBody.bodyName;
                p["lat"] = (double)tc.targetLatitude;
                p["lon"] = (double)tc.targetLongitude;
                t["position"] = p;
            }
            else
            {
                t["position"] = null;
            }
            return t;
        }
    }
}

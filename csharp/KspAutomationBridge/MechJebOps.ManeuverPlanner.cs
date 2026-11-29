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
        // ------------------------------------------------------------------ maneuver planner

        private static JObj Plan(BridgeRequest req)
        {
            Vessel vessel;
            MechJebCore core = RequireCore(out vessel);
            string opName = req.Choice("operation", PlanOperations, null);
            bool place = req.Bool("place", false);
            string planFrom = req.Choice("planFrom", new[] { "current", "last_node" }, "current");
            bool replaceExisting = req.Bool("replaceExisting", false);
            List<ManeuverNode> existing = vessel.patchedConicSolver != null ? vessel.patchedConicSolver.maneuverNodes : new List<ManeuverNode>();
            if (replaceExisting && (!place || planFrom == "last_node"))
            {
                throw new BridgeException(400, "replaceExisting needs place=true and planFrom=current.");
            }
            if (place && planFrom == "current" && existing.Count > 0 && !replaceExisting)
            {
                throw new BridgeException(409, "The vessel already has " + existing.Count + " maneuver node(s); a plan from the current orbit would not match them.",
                    "Pass replaceExisting=true to delete them first, or planFrom=last_node to plan after the last node.");
            }

            ITargetable target = ResolveTarget(req, false);
            if (target != null)
            {
                SetTarget(core, target);
            }
            JObj settings = new JObj();
            Operation op = BuildOperation(opName, req, core, settings);
            ConfigureTime(op, req, settings);

            Orbit orbit = vessel.orbit;
            double ut = Planetarium.GetUniversalTime();
            if (planFrom == "last_node")
            {
                if (existing.Count == 0)
                {
                    throw new BridgeException(409, "planFrom=last_node needs an existing maneuver node.");
                }
                ManeuverNode last = existing[existing.Count - 1];
                orbit = last.nextPatch;
                if (orbit == null)
                {
                    throw new BridgeException(409, "The last maneuver node has no computed trajectory after it yet.",
                        "Let the game run a frame (or re-read the nodes) and retry.");
                }
                ut = last.UT;
            }

            List<ManeuverParameters> plan = op.MakeNodes(orbit, ut, core.Target);
            string error = op.GetErrorMessage();
            if (plan == null || plan.Count == 0)
            {
                throw new BridgeException(409, "MechJeb could not plan '" + opName + "': " + (string.IsNullOrEmpty(error) ? "no maneuver produced" : error),
                    "Check the target, time reference and operation parameters (settings are echoed in docs/BRIDGE_API.md).");
            }

            List<object> nodes = new List<object>();
            Orbit o = orbit;
            for (int i = 0; i < plan.Count; i++)
            {
                ManeuverParameters mp = plan[i];
                Vector3d local = o.DeltaVToManeuverNodeCoordinates(mp.UT, mp.dV);
                JObj n = new JObj();
                n["ut"] = mp.UT;
                n["timeTo_s"] = mp.UT - Planetarium.GetUniversalTime();
                n["dv_mps"] = mp.dV.magnitude;
                n["prograde_mps"] = local.z;
                n["normal_mps"] = local.y;
                n["radial_mps"] = local.x;
                // Later nodes are expressed on the orbit perturbed by the earlier burns (no SOI changes);
                // a first node past the end of its patch (an SOI change) is placed on another patch.
                n["componentsExact"] = i == 0 && WithinPatch(o, mp.UT);
                nodes.Add(n);
                o = o.PerturbedOrbit(mp.UT, mp.dV);
            }

            JObj d = new JObj();
            d["operation"] = opName;
            d["planFrom"] = planFrom;
            d["target"] = core.Target.NormalTargetExists ? TargetInfo(core) : null;
            d["settings"] = settings;
            d["nodes"] = nodes;
            d["placed"] = place;
            if (!string.IsNullOrEmpty(error))
            {
                d["plannerMessage"] = error;
            }
            if (place)
            {
                if (replaceExisting)
                {
                    while (vessel.patchedConicSolver.maneuverNodes.Count > 0)
                    {
                        vessel.patchedConicSolver.maneuverNodes[0].RemoveSelf();
                    }
                }
                foreach (ManeuverParameters mp in plan)
                {
                    vessel.PlaceManeuverNode(orbit, mp.dV, mp.UT);
                }
                d["vesselNodes"] = Nodes(vessel);
            }
            return d;
        }

        /// <summary>Whether ut lies on this patch (before an SOI change or impact ends it).</summary>
        private static bool WithinPatch(Orbit o, double ut)
        {
            switch (o.patchEndTransition)
            {
                case Orbit.PatchTransitionType.ENCOUNTER:
                case Orbit.PatchTransitionType.ESCAPE:
                case Orbit.PatchTransitionType.IMPACT:
                    return ut <= o.EndUT;
                default:
                    return true; // INITIAL, FINAL, MANEUVER: the conic itself continues
            }
        }

        private static Operation BuildOperation(string name, BridgeRequest req, MechJebCore core, JObj settings)
        {
            switch (name)
            {
                case "circularize":
                    return new OperationCircularize();
                case "apoapsis":
                {
                    OperationApoapsis op = new OperationApoapsis();
                    op.NewApA.Val = Required(req, "newApoapsis", settings);
                    return op;
                }
                case "periapsis":
                {
                    OperationPeriapsis op = new OperationPeriapsis();
                    op.NewPeA.Val = Required(req, "newPeriapsis", settings);
                    return op;
                }
                case "ellipticize":
                {
                    OperationEllipticize op = new OperationEllipticize();
                    op.NewApA.Val = Required(req, "newApoapsis", settings);
                    op.NewPeA.Val = Required(req, "newPeriapsis", settings);
                    return op;
                }
                case "eccentricity":
                {
                    OperationEccentricity op = new OperationEccentricity();
                    op.NewEcc.Val = Required(req, "newEccentricity", settings);
                    return op;
                }
                case "semi_major":
                {
                    OperationSemiMajor op = new OperationSemiMajor();
                    op.NewSma.Val = Required(req, "newSemiMajorAxis", settings);
                    return op;
                }
                case "inclination":
                {
                    OperationInclination op = new OperationInclination();
                    op.NewInc.Val = Required(req, "newInclination", settings);
                    return op;
                }
                case "lan":
                    // MechJeb reads the new LAN from the target controller's longitude field.
                    core.Target.targetLongitude = Required(req, "newLan", settings);
                    return new OperationLan();
                case "longitude":
                    core.Target.targetLongitude = Required(req, "newLongitude", settings);
                    return new OperationLongitude();
                case "plane":
                    return new OperationPlane();
                case "kill_rel_vel":
                    return new OperationKillRelVel();
                case "hohmann":
                {
                    OperationGeneric op = new OperationGeneric();
                    op.MatchOrbit = RequiredFlag(req, "rendezvous", settings);
                    op.Capture = RequiredFlag(req, "capture", settings);
                    bool? b = req.Bool("planCapture");
                    op.PlanCapture = b.HasValue ? b.Value : op.Capture;
                    b = req.Bool("coplanar");
                    if (b.HasValue)
                    {
                        op.Coplanar = b.Value;
                    }
                    double? lag = req.Num("lagTime");
                    if (lag.HasValue)
                    {
                        op.LagTime.Val = lag.Value;
                    }
                    settings["planCapture"] = op.PlanCapture;
                    settings["coplanar"] = op.Coplanar;
                    settings["lagTime"] = op.LagTime.Val;
                    return op;
                }
                case "lambert":
                {
                    OperationLambert op = new OperationLambert();
                    op.InterceptInterval.Val = Required(req, "interceptInterval", settings);
                    return op;
                }
                case "interplanetary":
                {
                    throw new BridgeException(503, "MechJeb 2.16 removed OperationInterplanetaryTransfer.",
                        "Plan the transfer with the transfer planner or OperationLambert instead.");
                }
                case "course_correction":
                {
                    OperationCourseCorrection op = new OperationCourseCorrection();
                    if (core.Target.Target is CelestialBody)
                    {
                        op.Periapsis.Val = Required(req, "finalPeriapsis", settings);
                    }
                    else
                    {
                        op.InterceptDistance.Val = Required(req, "interceptDistance", settings);
                    }
                    return op;
                }
                case "moon_return":
                {
                    OperationMoonReturn op = new OperationMoonReturn();
                    op.Periapsis.Val = Required(req, "moonReturnAltitude", settings);
                    return op;
                }
                case "resonant_orbit":
                {
                    OperationResonantOrbit op = new OperationResonantOrbit();
                    op.ResonanceNumerator.Val = req.RequireInt("resonanceNumerator");
                    op.ResonanceDenominator.Val = req.RequireInt("resonanceDenominator");
                    settings["resonanceNumerator"] = op.ResonanceNumerator.Val;
                    settings["resonanceDenominator"] = op.ResonanceDenominator.Val;
                    return op;
                }
                default:
                    throw new BridgeException(400, "Unsupported operation '" + name + "'.");
            }
        }

        private static double Required(BridgeRequest req, string key, JObj settings)
        {
            double v = req.RequireNum(key);
            settings[key] = v;
            return v;
        }

        private static bool RequiredFlag(BridgeRequest req, string key, JObj settings)
        {
            bool v = req.RequireBool(key);
            settings[key] = v;
            return v;
        }

        /// <summary>
        /// Sets the operation's time selector (a private field, static for most operations). timeRef is
        /// required whenever the operation has one; its allowed values are listed in the error.
        /// </summary>
        private static void ConfigureTime(Operation op, BridgeRequest req, JObj settings)
        {
            FieldInfo field = op.GetType().GetField("_timeSelector", BindingFlags.NonPublic | BindingFlags.Static | BindingFlags.Instance);
            if (field == null)
            {
                if (req.Has("timeRef"))
                {
                    throw new BridgeException(400, "This operation computes its own burn time; drop timeRef.");
                }
                settings["timeRef"] = "computed";
                return;
            }
            TimeSelector selector = (TimeSelector)(field.IsStatic ? field.GetValue(null) : field.GetValue(op));
            FieldInfo allowedField = typeof(TimeSelector).GetField("_allowedTimeRef", BindingFlags.Instance | BindingFlags.NonPublic);
            TimeReference[] allowed = selector != null && allowedField != null ? (TimeReference[])allowedField.GetValue(selector) : null;
            if (selector == null || allowed == null || allowed.Length == 0)
            {
                throw new BridgeException(500, "Could not read this MechJeb operation's time selector.");
            }
            string[] names = new string[allowed.Length];
            for (int i = 0; i < allowed.Length; i++)
            {
                names[i] = allowed[i].ToString().ToLowerInvariant();
            }
            string choice = req.Choice("timeRef", names, allowed.Length == 1 ? names[0] : null);
            int index = Array.IndexOf(names, choice);
            selector._currentTimeRef = index;
            settings["timeRef"] = choice;
            settings["allowedTimeRefs"] = names;
            if (allowed[index] == TimeReference.X_FROM_NOW)
            {
                selector.LeadTime.Val = Required(req, "leadTime", settings);
            }
            else if (allowed[index] == TimeReference.ALTITUDE)
            {
                selector.CircularizeAltitude.Val = Required(req, "atAltitude", settings);
            }
        }
    }
}

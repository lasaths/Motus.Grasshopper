using Grasshopper.Kernel;
using Grasshopper.Kernel.Types;
using Motus.Core;
using Motus.Geometry;
using Motus.GH.Components;
using Motus.GH.Data;
using Motus.GH.Rhino;
using Rhino.Geometry;
using System.Collections.Generic;
using System.Drawing;
using System.Linq;

namespace Motus.GH.Planning;

// GH1-only members of PlanInputSnapshot; the Grasshopper-free part is in PlanInputSnapshot.cs.
internal sealed partial class PlanInputSnapshot
{
    public static bool TryCollect(
        IGH_DataAccess da,
        MotusPlanComponent owner,
        out PlanInputSnapshot? snapshot,
        out string? error)
    {
        snapshot = null;
        error = null;

        var robotIdx = MotusPlanInputs.IndexOf(owner, MotusPlanInputs.Robot);
        var goalIdx = MotusPlanInputs.IndexOf(owner, MotusPlanInputs.Goal);
        var startIdx = MotusPlanInputs.IndexOf(owner, MotusPlanInputs.Start);
        var stepIdx = MotusPlanInputs.IndexOf(owner, MotusPlanInputs.Step);
        var collisionIdx = MotusPlanInputs.IndexOf(owner, MotusPlanInputs.Collision);
        var groupIdx = MotusPlanInputs.IndexOf(owner, MotusPlanInputs.Group);
        var attachIdx = MotusPlanInputs.IndexOf(owner, MotusPlanInputs.Attach);
        var rrtIdx = MotusPlanInputs.IndexOf(owner, MotusPlanInputs.RrtSettings);

        if (robotIdx < 0 || goalIdx < 0)
            return false;

        if (!GhExtract.TryRobotGoo(da, robotIdx, out var robotGoo))
            return false;

        robotGoo.EnsureBundledTool();
        var context = RobotContext.FromGoo(robotGoo);

        if (!GhExtract.TryGoals(da, goalIdx, out var goals, out var goalErrors))
        {
            error = goalErrors.Count > 0
                ? string.Join(" | ", goalErrors)
                : "Provide at least one valid Plane or Joint State goal.";
            return false;
        }

        if (owner.BodyPathMode && (context.Mechanism is null || goals.Count < 2 || goals.Any(g => g.plane is null)))
        {
            error = "Body-path gait mode requires a legged Mechanism and at least two plane origins. Use TCP/joint mode for tip goals.";
            return false;
        }
        for (var gi = 0; gi < goals.Count; gi++)
        {
            if (goals[gi].joints is not { } goalJs)
                continue;
            if (!GhExtract.ValidateJointStateForPlan(goalJs, context.Model, $"Goal[{gi}]", out error))
                return false;
        }

        if (!GhExtract.TryStartOrHome(da, startIdx, context, out var start, out var usedDefaultStart, out error))
            return false;
        Plane? aerialStartPlane = null;
        var aerial = Units.IsAerial(context.EffectiveModel.Preset)
                     || Units.IsAerial(context.Model.Preset)
                     || context.EffectiveModel.Preset.AxisCount == 0;
        if (aerial && startIdx >= 0)
        {
            IGH_Goo? startGoo = null;
            if (da.GetData(startIdx, ref startGoo) && startGoo is not null && startGoo.CastTo<Plane>(out var startPl))
                aerialStartPlane = startPl;
        }
        var linStep = MotusPlanComponent.DefaultLinStepMeters;
        var stepInput = linStep;
        if (stepIdx >= 0 && da.GetData(stepIdx, ref stepInput))
            linStep = stepInput;

        var collisionParse = GhExtract.ParseCollisionInput(da, collisionIdx);
        if (collisionParse.Error is not null)
        {
            error = collisionParse.Error;
            return false;
        }

        var planningContext = GhExtract.BuildPlanningContext(
            context.EffectiveModel,
            da,
            collisionIdx,
            groupIdx,
            attachIdx,
            collisionParse.Scene);

        var rrtSettings = GhExtract.ResolveRrtSettings(da, rrtIdx, owner);
        var needsSampling = GhExtract.GoalsNeedSamplingPlanner(goals, planningContext)
            || (context.MobilityGoal is not null && goals.Any(g => g.joints is not null));
        var fingerprintRrt = needsSampling ? rrtSettings : RrtPlanSettings.Defaults;
        var fingerprint = PlanInputFingerprint.Compute(
            context.Model,
            robotGoo.BaseFrameOverride,
            robotGoo.Tool,
            goals,
            start,
            planningContext,
            linStep,
            fingerprintRrt.PlannerId,
            fingerprintRrt.MaxIterations,
            fingerprintRrt.MaxPlanTimeSeconds,
            fingerprintRrt.GoalBias,
            fingerprintRrt.StepRadians,
            robotGoo.Tree?.Fingerprint,
            robotGoo.MobilityGoal);

        snapshot = new PlanInputSnapshot
        {
            Context = context,
            Goals = goals,
            Start = start,
            UsedDefaultStart = usedDefaultStart,
            PlanningContext = planningContext,
            LinStepMeters = linStep,
            RrtSettings = rrtSettings,
            CollisionInputWired = collisionParse.Wired,
            CollisionWarning = collisionParse.Warning,
            Fingerprint = PlanInputFingerprint.WithAerialStartPlane(fingerprint, aerialStartPlane) + ":bodyPath=" + owner.BodyPathMode,
            BodyPathMode = owner.BodyPathMode,
            AerialStartPlane = aerialStartPlane,
            IsAutoPlan = owner.AutoPlanEnabled,
            Chain = robotGoo.Chain,
            Tree = robotGoo.Tree,
            Stewart = robotGoo.Stewart,
            Mechanism = robotGoo.Mechanism,
            HipStanceRadians = robotGoo.HipStanceRadians,
            FemurStanceRadians = robotGoo.FemurStanceRadians,
            TibiaStanceRadians = robotGoo.TibiaStanceRadians,
            PreviewGeometry = robotGoo.EffectivePreviewGeometry(),
            PreviewMeshColors = robotGoo.PreviewMeshColors,
            BaseFrameOverride = robotGoo.BaseFrameOverride,
            MobilityGoal = robotGoo.MobilityGoal,
            ToolSnapshot = robotGoo.Tool,
            TreeDriverHome = robotGoo.TreeDriverHome
        };
        return true;
    }
}

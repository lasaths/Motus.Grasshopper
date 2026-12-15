using Motus.Core;
using Motus.OMPL.NET;
using Rhino.Geometry;
using System.Collections.Generic;
using System.Globalization;
using System.Text;

namespace Motus.GH.Rhino;

/// <summary>Stable fingerprint of Motus Plan inputs for auto-replan detection.</summary>
public static class PlanInputFingerprint
{
    public static string Compute(
        RobotModel model,
        Frame? baseFrameOverride,
        ToolDefinition? toolOverride,
        IReadOnlyList<(JointState? joints, Plane? plane)> goals,
        JointState start,
        PlanningContext context,
        double linStepMeters = 0.005,
        SamplingPlannerId plannerId = SamplingPlannerId.RrtConnect,
        int rrtMaxIterations = 4000,
        double rrtMaxPlanTimeSeconds = 0,
        double rrtGoalBias = 0.08,
        double rrtStepRadians = 0.12,
        long? treeFingerprint = null,
        MobilityModel? mobilityGoal = null)
    {
        var sb = new StringBuilder(512);
        sb.Append("model:").Append(model.Preset.ModelName).Append('|');
        sb.Append("linStep:").Append(linStepMeters.ToString("R", CultureInfo.InvariantCulture)).Append('|');
        sb.Append("rrt:").Append(plannerId).Append(',')
            .Append(rrtMaxIterations).Append(',')
            .Append(rrtMaxPlanTimeSeconds.ToString("R", CultureInfo.InvariantCulture)).Append(',')
            .Append(rrtGoalBias.ToString("R", CultureInfo.InvariantCulture)).Append(',')
            .Append(rrtStepRadians.ToString("R", CultureInfo.InvariantCulture)).Append('|');
        sb.Append(System.Text.Json.JsonSerializer.Serialize(model.Preset)).Append('|');
        sb.Append(System.Text.Json.JsonSerializer.Serialize(model.JointNames)).Append('|');
        if (model.CollisionModel is { } collisionModel)
        {
            foreach (var link in collisionModel.Links)
            {
                sb.Append(link.LinkIndex).Append(':').Append(link.LinkName).Append('|');
                AppendCollisionObject(sb, link.LocalGeometry);
            }
            if (collisionModel.ToolGeometry is { } toolGeometry) AppendCollisionObject(sb, toolGeometry);
            sb.Append(collisionModel.ToolGeometryInFlangeFrame).Append('|');
            AppendFrame(sb, "toolAttach", collisionModel.ToolGeometryAttachOffset);
        }
        AppendFrame(sb, "base", baseFrameOverride);
        if (mobilityGoal is MobilityModel.HolonomicSE2 se2)
        {
            sb.Append("mobility:se2:")
                .Append(se2.X.ToString("R", CultureInfo.InvariantCulture)).Append(',')
                .Append(se2.Y.ToString("R", CultureInfo.InvariantCulture)).Append(',')
                .Append(se2.Z.ToString("R", CultureInfo.InvariantCulture)).Append(',')
                .Append(se2.YawRadians.ToString("R", CultureInfo.InvariantCulture)).Append('|');
        }
        else if (mobilityGoal is MobilityModel.HolonomicSE3 se3)
        {
            sb.Append("mobility:se3:")
                .Append(se3.X.ToString("R", CultureInfo.InvariantCulture)).Append(',')
                .Append(se3.Y.ToString("R", CultureInfo.InvariantCulture)).Append(',')
                .Append(se3.Z.ToString("R", CultureInfo.InvariantCulture)).Append(',')
                .Append(se3.RollRadians.ToString("R", CultureInfo.InvariantCulture)).Append(',')
                .Append(se3.PitchRadians.ToString("R", CultureInfo.InvariantCulture)).Append(',')
                .Append(se3.YawRadians.ToString("R", CultureInfo.InvariantCulture)).Append('|');
        }
        if (treeFingerprint is { } tfp)
            sb.Append("tree:").Append(tfp).Append('|');
        if (toolOverride is not null)
        {
            sb.Append(System.Text.Json.JsonSerializer.Serialize(toolOverride.Capabilities)).Append('|');
            sb.Append(toolOverride.GeometryInFlangeFrame).Append('|');
            AppendFrame(sb, "toolGeometryOffset", toolOverride.GeometryAttachOffset);
            sb.Append("toolName:").Append(toolOverride.Name).Append('|');
            AppendFrame(sb, "toolTcp", toolOverride.Tcp);
            if (toolOverride.Geometry is { } geom)
                AppendCollisionObject(sb, geom);
            if (toolOverride.Bindings is { Count: > 0 } bindings)
            {
                sb.Append("bd:");
                foreach (var b in bindings)
                {
                    sb.Append(b.Parameter).Append('=')
                        .Append(b.DriverJoint).Append(',')
                        .Append(b.OpenValue.ToString("R", CultureInfo.InvariantCulture)).Append(',')
                        .Append(b.ClosedDriverValue.ToString("R", CultureInfo.InvariantCulture)).Append(';');
                }
                sb.Append('|');
            }
        }
        AppendJoints(sb, "start", start.Positions);
        for (var i = 0; i < goals.Count; i++)
        {
            var goal = goals[i];
            if (goal.plane is { } plane)
                AppendPlane(sb, $"g{i}", plane);
            else if (goal.joints is { } joints)
                AppendJoints(sb, $"g{i}", joints.Positions);
        }

        var objects = context.Scene.Objects.OrderBy(o => o.Name, StringComparer.Ordinal).ToList();
        sb.Append("scene:").Append(objects.Count).Append('|');
        foreach (var obj in objects)
            AppendCollisionObject(sb, obj);

        foreach (var pair in context.Scene.AllowedPairs.OrderBy(p => p.A).ThenBy(p => p.B))
            sb.Append(System.Text.Json.JsonSerializer.Serialize(new[] { pair.A, pair.B })).Append('|');
        var group = context.ActiveGroup;
        if (group is not null)
        {
            sb.Append("group:").Append(group.Name).Append('|')
                .Append(group.BaseLink).Append('|').Append(group.TipLink).Append('|');
            foreach (var joint in group.JointNames)
                sb.Append(joint).Append(',');
            sb.Append('|');
        }

        var attached = context.Attached.OrderBy(a => a.Name, StringComparer.Ordinal).ToList();
        sb.Append("attach:").Append(attached.Count).Append('|');
        foreach (var body in attached)
        {
            sb.Append(body.Name).Append('|');
            AppendFrame(sb, "tcp", body.TcpLocalPose);
            if (body.SourceSceneObjectName is { } source)
                sb.Append("src:").Append(source).Append('|');
            AppendCollisionObject(sb, body.Geometry);
        }

        return sb.ToString();
    }

    internal static string WithAerialStartPlane(string fingerprint, Plane? aerialStart)
    {
        if (aerialStart is not { } plane)
            return fingerprint;
        var sb = new StringBuilder(fingerprint);
        AppendPlane(sb, "aerialStart", plane);
        return sb.ToString();
    }

    private static void AppendJoints(StringBuilder sb, string label, IReadOnlyList<double> joints)
    {
        sb.Append(label).Append(':');
        foreach (var q in joints)
            sb.Append(q.ToString("R", CultureInfo.InvariantCulture)).Append(',');
        sb.Append('|');
    }

    private static void AppendPlane(StringBuilder sb, string label, Plane plane)
    {
        sb.Append(label).Append(":p:")
            .Append(plane.OriginX.ToString("R", CultureInfo.InvariantCulture)).Append(',')
            .Append(plane.OriginY.ToString("R", CultureInfo.InvariantCulture)).Append(',')
            .Append(plane.OriginZ.ToString("R", CultureInfo.InvariantCulture)).Append(',')
            .Append(plane.XAxis.X.ToString("R", CultureInfo.InvariantCulture)).Append(',')
            .Append(plane.XAxis.Y.ToString("R", CultureInfo.InvariantCulture)).Append(',')
            .Append(plane.XAxis.Z.ToString("R", CultureInfo.InvariantCulture)).Append(',')
            .Append(plane.YAxis.X.ToString("R", CultureInfo.InvariantCulture)).Append(',')
            .Append(plane.YAxis.Y.ToString("R", CultureInfo.InvariantCulture)).Append(',')
            .Append(plane.YAxis.Z.ToString("R", CultureInfo.InvariantCulture)).Append('|');
    }

    private static void AppendFrame(StringBuilder sb, string label, Frame? frame)
    {
        if (frame is not { } f) return;
        sb.Append(label).Append(":f:")
            .Append(f.X.ToString("R", CultureInfo.InvariantCulture)).Append(',')
            .Append(f.Y.ToString("R", CultureInfo.InvariantCulture)).Append(',')
            .Append(f.Z.ToString("R", CultureInfo.InvariantCulture)).Append(',')
            .Append(f.Qw.ToString("R", CultureInfo.InvariantCulture)).Append(',')
            .Append(f.Qx.ToString("R", CultureInfo.InvariantCulture)).Append(',')
            .Append(f.Qy.ToString("R", CultureInfo.InvariantCulture)).Append(',')
            .Append(f.Qz.ToString("R", CultureInfo.InvariantCulture)).Append('|');
    }

    private static void AppendCollisionObject(StringBuilder sb, CollisionObject obj)
    {
        sb.Append(obj.Name).Append('|').Append(obj.Shape).Append('|');
        AppendFrame(sb, "pose", obj.Pose);
        sb.Append(obj.ExtentX.ToString("R", CultureInfo.InvariantCulture)).Append(',')
            .Append(obj.ExtentY.ToString("R", CultureInfo.InvariantCulture)).Append(',')
            .Append(obj.ExtentZ.ToString("R", CultureInfo.InvariantCulture)).Append('|')
            // ContentHash is computed once at CollisionObject construction (verts/indices or extents).
            .Append("mesh:").Append(obj.ContentHash).Append('|');
    }
}

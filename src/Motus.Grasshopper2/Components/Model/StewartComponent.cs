using Grasshopper2.Components;
using Grasshopper2.Parameters;
using GrasshopperIO;
using Motus.Core;
using Motus.Geometry;
using Motus.Gh2.Support;
using Motus.GH.Data;
using Motus.GH.Rhino;
using Rhino.Geometry;

namespace Motus.Gh2.Components.Model;

[IoId("21881f3d-019e-4e5e-a0d1-446fab9440b3")]
public sealed class StewartComponent : MotusComponent
{
    public StewartComponent()
        : base("Motus Stewart",
            "Stewart/Gough hexapod (6 prismatic legs). Family=stewart; JointState = leg lengths in meters. Wire Base+Plat points or classic Br/Pr; Plan with TCP plane goals.",
            "Model", 1) { }

    public StewartComponent(IReader reader) : base(reader) { }

    protected override string IconName => "polygon";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddText("Path", "P", "Optional Stewart JSON (schemaVersion=1). Leave empty for Base/Plat or classic hex.", Access.Item, Requirement.MayBeMissing);
        inputs.AddPoint("Base", "Base", "Optional 6 base anchor points (m). With Plat → custom geometry (skips classic Br/Pr).", Access.Twig, Requirement.MayBeMissing);
        inputs.AddPoint("Plat", "Plat", "Optional 6 platform anchor points in plate frame (m). With Base → custom geometry.", Access.Twig, Requirement.MayBeMissing);
        inputs.AddNumber("BaseRadius", "Br", "Classic base anchor radius (m) when Base/Plat unwired.").Set(0.5);
        inputs.AddNumber("PlatformRadius", "Pr", "Classic platform anchor radius (m) when Base/Plat unwired.").Set(0.3);
        inputs.AddNumber("MinStroke", "Lmin", "Min leg length (m).").Set(0.35);
        inputs.AddNumber("MaxStroke", "Lmax", "Max leg length (m).").Set(0.90);
        inputs.AddText("Name", "N", "Model name.").Set("stewart_classic");
        inputs.AddNumber("PairSep", "Sep", "Classic pair angular separation (rad) when Base/Plat unwired.").Set(0.15);
    }

    protected override void AddOutputs(OutputAdder outputs)
    {
        outputs.AddGeneric("Robot", "Rb", "Stewart robot (Family=stewart).");
        outputs.AddMesh("Mesh", "M", "Platform, base and leg preview meshes at home, in the GH1 preview colours.", Access.Twig);
    }

    protected override void Process(IDataAccess access)
    {
        access.GetItem(0, out string? path);
        var basePts = TwigItems.Read<Point3d>(access, 1, out _);
        var platPts = TwigItems.Read<Point3d>(access, 2, out _);
        access.GetItem(3, out double br);
        access.GetItem(4, out double pr);
        access.GetItem(5, out double lmin);
        access.GetItem(6, out double lmax);
        access.GetItem(7, out string? name);
        access.GetItem(8, out double sep);
        name ??= "stewart_classic";

        try
        {
            StewartRobot stewart;
            if (!string.IsNullOrWhiteSpace(path))
            {
                if (!File.Exists(path))
                {
                    access.AddError("File not found", $"Stewart JSON not found: {path}");
                    return;
                }
                stewart = StewartRobot.LoadFile(path);
            }
            else if (basePts.Count > 0 || platPts.Count > 0)
            {
                if (!TryAnchors(basePts, platPts, lmin, lmax, name, out stewart, out var err))
                {
                    access.AddError("Invalid anchors", err!);
                    return;
                }
            }
            else
            {
                if (!double.IsFinite(sep) || sep <= 0 || sep >= Math.PI)
                {
                    access.AddError("Invalid PairSep", "PairSep must be finite and in (0, π).");
                    return;
                }
                stewart = new StewartRobot(StewartPlatform.CreateClassic(name, br, pr, lmin, lmax, sep, sep));
            }

            var mid = 0.5 * (stewart.Platform.StrokeLimits[0].Min + stewart.Platform.StrokeLimits[0].Max);
            var homePose = new CartesianPose(new Frame(0, 0, mid));
            var homeIk = stewart.InverseKinematics.TrySolveDetailed(homePose);
            var home = homeIk.Success && homeIk.JointState is not null ? homeIk.JointState : stewart.Platform.HomeLengths();

            var goo = new RobotModelGoo(stewart.Model) { Stewart = stewart.Platform, PreviewHome = home };
            var preview = KinematicsPreview.StewartPreview(stewart.Platform, home, homePose);

            access.SetItem(0, goo);
            ColouredMeshes.Set(access, 1, preview.Meshes, preview.Colors);
            if (!homeIk.Success)
                access.AddWarning("Home IK", $"Home IK: {homeIk}");
        }
        catch (Exception ex)
        {
            access.AddError("Stewart failed", ex.Message);
        }
    }

    // Copy of the private GH1 MotusStewartComponent.TryAnchors / TryVec3.
    private static bool TryAnchors(List<Point3d> basePts, List<Point3d> platPts, double lmin, double lmax, string name,
        out StewartRobot stewart, out string? error)
    {
        stewart = null!;
        error = null;
        if (basePts.Count != StewartPlatform.LegCount || platPts.Count != StewartPlatform.LegCount)
        {
            error = $"Base and Plat need exactly {StewartPlatform.LegCount} points each (got Base={basePts.Count}, Plat={platPts.Count}).";
            return false;
        }

        if (!double.IsFinite(lmin) || !double.IsFinite(lmax) || lmin <= 0 || lmax <= lmin)
        {
            error = "Lmin/Lmax must satisfy 0 < Lmin < Lmax (m).";
            return false;
        }

        var baseAnchors = new Vec3[StewartPlatform.LegCount];
        var platAnchors = new Vec3[StewartPlatform.LegCount];
        for (var i = 0; i < StewartPlatform.LegCount; i++)
        {
            if (!TryVec3(basePts[i], out baseAnchors[i]))
            {
                error = $"Base[{i}] is non-finite.";
                return false;
            }
            if (!TryVec3(platPts[i], out platAnchors[i]))
            {
                error = $"Plat[{i}] is non-finite.";
                return false;
            }
        }

        var limits = Enumerable.Range(0, StewartPlatform.LegCount).Select(_ => JointLimit.Meters(lmin, lmax)).ToArray();
        var modelName = string.IsNullOrWhiteSpace(name) ? "stewart_custom" : name.Trim();
        stewart = new StewartRobot(new StewartPlatform(modelName, baseAnchors, platAnchors, limits));
        return true;
    }

    private static bool TryVec3(Point3d p, out Vec3 v)
    {
        if (!p.IsValid || !double.IsFinite(p.X) || !double.IsFinite(p.Y) || !double.IsFinite(p.Z))
        {
            v = default;
            return false;
        }
        v = new Vec3(p.X, p.Y, p.Z);
        return true;
    }
}

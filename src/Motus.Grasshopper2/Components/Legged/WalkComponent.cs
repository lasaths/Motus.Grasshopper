using System.Text.RegularExpressions;
using Grasshopper2.Components;
using Grasshopper2.Data;
using Grasshopper2.Parameters;
using GrasshopperIO;
using Motus.Core;
using Motus.Geometry;
using Motus.Gh2.Support;
using Motus.GH.Components;
using Motus.GH.Data;
using Motus.GH.Planning;
using Motus.GH.Preview;
using Rhino.Geometry;

namespace Motus.Gh2.Components.Legged;

/// <summary>
/// Foot-target gait for an N-leg walker (Family=legged). GH1 draws coloured meshes, leg wires and contact
/// rings itself; GH2 gives the coloured meshes on the Meshes output (Display.Colour meta) and drops the wires and rings.
/// </summary>
[IoId("4acec085-067f-445a-8963-143ea2b09d47")]
public sealed class WalkComponent : MotusComponent
{
    private static readonly Regex RxDoiParen = new(@"\s*\([^)]*doi:\s*[^)]+\)", RegexOptions.IgnoreCase | RegexOptions.Compiled);
    private static readonly Regex RxDoiBare = new(@"\s*;?\s*DOI\s+10\.[^\s);]+", RegexOptions.IgnoreCase | RegexOptions.Compiled);
    private static readonly Regex RxLegIk = new(@"\s*LegIk3R=analytic[^.]*\.", RegexOptions.IgnoreCase | RegexOptions.Compiled);

    public WalkComponent()
        : base("Motus Walk", "Walk Mechanism along Path/Planes (optional Terrain + Pose). Family=legged — not Stewart / not UR MoveJ.", "Legged") { }

    public WalkComponent(IReader reader) : base(reader) { }

    protected override string IconName => "polygon";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddGeneric("Mechanism", "Mech", "From Motus Mechanism (Body+Leg).");
        inputs.AddGeneric("Pose", "Pose", "Optional body-pose policy (omit = Auto).", Access.Item, Requirement.MayBeMissing);
        inputs.AddCurve("Path", "P", "Walk path curve (m).", Access.Item, Requirement.MayBeMissing);
        inputs.AddPlane("Planes", "Pl", "Optional path as plane list (origins, m).", Access.Twig, Requirement.MayBeMissing);
        inputs.AddNumber("Speed", "Spd", "Walk speed along path (m/s).").Set(0.06);
        inputs.AddNumber("Step", "St", "Nominal step length along path (m).").Set(0.04);
        inputs.AddNumber("Lift", "Lf", "Swing foot lift (m); keep ≥ terrain Amp for hills.").Set(0.02);
        inputs.AddGeneric("Terrain", "Tn", "Optional ground Mesh/Brep/Surface/Extrusion/SubD/Box (m); omit = flat Z=0.", Access.Twig, Requirement.MayBeMissing);
    }

    protected override void AddOutputs(OutputAdder outputs)
    {
        outputs.AddGeneric("Robot", "Rb", "Gait robot (full drivers) or tip-path robot when no Path.");
        outputs.AddGeneric("State", "Js", "Full-driver stance.");
        outputs.AddGeneric("Trajectory", "Tr", "Gait trajectory when Path/Planes wired.");
        outputs.AddCurve("PathCurve", "Pc", "Resolved walk path curve (m).");
        outputs.AddPlane("PathPlanes", "Pp", "Body planes sampled along path.", Access.Twig);
        outputs.AddMesh("Meshes", "M", "Preview meshes in the GH1 preview colours.", Access.Twig);
        outputs.AddCurve("Support", "Sp", "Support polygon (foot tips).");
        outputs.AddText("Validity", "V", "Gait validation status; invalid gait emits no Trajectory.");
    }

    protected override void Process(IDataAccess access)
    {
        access.GetItem(0, out object? mechValue);
        access.GetItem(1, out object? poseValue);
        access.GetItem(2, out object? pathValue);
        var pathPlanes = TwigItems.Read<Plane>(access, 3, out _);
        access.GetItem(4, out double speed);
        access.GetItem(5, out double stepLen);
        access.GetItem(6, out double lift);
        var terrainValues = TwigItems.Read<object>(access, 7, out _);

        if (mechValue is not LeggedMechanismGoo { Value: not null } mechGoo)
        {
            access.AddError("Mechanism missing", "Mech required — wire Motus Mechanism (Body + Leg).");
            return;
        }
        if (poseValue is not null and not IBodyPoseSolver)
        {
            access.AddError("Invalid Pose", "Pose must come from Motus Body Pose.");
            return;
        }

        var pathCurve = ToCurve(pathValue);
        if (pathValue is not null && pathCurve is null)
            access.AddWarning("Path ignored", $"Path must be a curve (got {pathValue.GetType().Name}).");

        var mechanism = mechGoo.Value;
        var hs = mechGoo.HipStance;
        var fs = mechGoo.FemurStance;
        var ts = mechGoo.TibiaStance;

        var terrainGeom = new List<object>(terrainValues.Count);
        TerrainHeightRhino.CollectFromObjects(terrainValues, terrainGeom);

        var hasPath = (pathCurve is not null && pathCurve.IsValid) || pathPlanes.Count >= 2;
        var hasTerrainGeom = terrainGeom.Count > 0;

        if (!double.IsFinite(speed) || !double.IsFinite(stepLen) || !double.IsFinite(lift)
            || !double.IsFinite(hs) || !double.IsFinite(fs) || !double.IsFinite(ts))
        {
            access.AddError("Invalid input", "Speed / Step / Lift / stance must be finite.");
            return;
        }

        try
        {
            var q = WalkingHexShared.BuildStanceQ(mechanism, hs, fs, ts, null);
            var tree = mechanism.Assemble();
            var tip = tree.ExtractSerialTip(mechanism.BodyLinkName, mechanism.TipLinkName);
            var driverNames = WalkingHexShared.DriverNames(tree);
            var allLimits = WalkingHexShared.LimitsAllDrivers(tree);
            RobotDescription? desc = null;
            try { desc = WalkingHexShared.BuildDescription(mechanism); }
            catch { /* numerical-only legs may lack Lengths3R visuals */ }

            RobotPreset preset;
            SerialJointChain? chain;
            JointState previewHome;
            JointState? treeDriverHome;
            if (hasPath)
            {
                preset = new RobotPreset
                {
                    Manufacturer = mechanism.ToPreset(limits: allLimits).Manufacturer,
                    ModelName = mechanism.ModelName + "_gait",
                    Family = Units.LeggedFamily,
                    AxisCount = tree.DriverCount,
                    JointLimits = allLimits,
                    BaseFrame = BaseFrame.Identity,
                    ToolFrame = ToolFrame.Identity,
                    Notes = $"Legged gait ({tree.DriverCount}-DOF, Family=legged). Trajectory → Preview — not UR MoveJ.",
                    SourceNote = "Motus Walk",
                };
                chain = null;
                previewHome = new JointState(q);
                treeDriverHome = null;
            }
            else
            {
                var tipLimits = WalkingHexShared.LimitsAlongTip(tree, tip.JointNames);
                preset = new RobotPreset
                {
                    Manufacturer = RobotManufacturer.Unknown,
                    ModelName = mechanism.ModelName,
                    Family = Units.LeggedFamily,
                    AxisCount = tip.Chain.Joints.Length,
                    JointLimits = tipLimits,
                    BaseFrame = BaseFrame.Identity,
                    ToolFrame = tip.TipToolOffset is { } off ? new ToolFrame(off, "foot") : ToolFrame.Identity,
                    Notes = "Legged tip-path (one leg). Wire Path for gait, or Mechanism → Walk without Path.",
                    SourceNote = "Motus Walk",
                };
                chain = tip.Chain;
                var tipHome = new double[preset.AxisCount];
                var tipOff = 0;
                for (var i = 0; i < mechanism.LegCount; i++)
                {
                    if (string.Equals(mechanism.Legs[i].Name, mechanism.TipLegName, StringComparison.Ordinal))
                    {
                        tipOff = mechanism.DriverOffsets[i];
                        break;
                    }
                }
                for (var i = 0; i < tipHome.Length && tipOff + i < q.Length; i++)
                    tipHome[i] = q[tipOff + i];
                previewHome = new JointState(tipHome);
                treeDriverHome = new JointState(q);
            }

            var model = new RobotModel(preset, jointNames: driverNames);
            var goo = new RobotModelGoo(model)
            {
                Chain = chain,
                Tree = tree,
                PreviewHome = previewHome,
                TreeDriverHome = treeDriverHome,
                PreviewGeometry = desc is not null ? MechanismPreviewGeometry.Build(desc) : null,
                Mechanism = mechanism,
                HipStanceRadians = hs,
                FemurStanceRadians = fs,
                TibiaStanceRadians = ts,
            };

            TrajectoryGoo? trajGoo = null;
            Curve? pathCurveOut = null;
            List<Plane> pathPlanesOut = [];
            LeggedGait.TerrainHeight? terrain = null;
            var bodyPose = poseValue as IBodyPoseSolver;
            if (hasPath)
            {
                terrain = TerrainHeightRhino.TryCreate(terrainGeom, out var terrainWarn);
                if (terrainWarn is not null)
                    access.AddWarning("Terrain", terrainWarn);
                else if (terrain is not null)
                    lift = CheckTerrain(access, terrain, pathPlanes, pathCurve, lift);

                // Auto pose: TerrainSupport when Tn wired, else PathFollow (clearance = BodyZ).
                bodyPose ??= hasTerrainGeom || terrain is not null
                    ? new TerrainSupportBodyPose(clearanceMeters: 0)
                    : new PathFollowBodyPose(clearanceMeters: mechanism.NominalBodyClearance);

                if (!LeggedGaitRhino.TryBuild(mechanism, bodyPose, pathCurve, pathPlanes, speed, stepLen, lift,
                        hs, fs, ts, model, out var gait, out var gaitErr, terrain))
                {
                    access.AddError("Gait failed", gaitErr);
                    return;
                }

                var validation = LeggedGait.ValidateForPlan(gait!.GaitResult);
                if (!validation.Success)
                {
                    access.AddError("Invalid gait", string.Join("; ", validation.Errors));
                    access.SetItem(7, "Invalid: " + string.Join("; ", validation.Errors));
                    return;
                }
                foreach (var warning in validation.Warnings)
                {
                    var cleaned = StripMethodCite(warning);
                    if (!string.IsNullOrWhiteSpace(cleaned)) access.AddRemark("Gait", cleaned);
                }

                trajGoo = new TrajectoryGoo(gait.Trajectory)
                {
                    Tree = tree,
                    PreviewGeometry = goo.PreviewGeometry,
                    PreviewMeshColors = goo.PreviewMeshColors,
                    TreeDriverHome = new JointState(q),
                    BasePath = gait.BasePath,
                    TerrainSampler = terrain ?? FlatTerrain,
                };
                pathCurveOut = gait.PathCurve;
                pathPlanesOut = gait.PathPlanes.ToList();
                if (gait.Warning is { } warn)
                {
                    var cleaned = StripMethodCite(warn);
                    if (!string.IsNullOrWhiteSpace(cleaned)) access.AddRemark("Gait", cleaned);
                }
                if (double.IsFinite(gait.MinStaticStabilityMarginMeters))
                    access.AddRemark("Stability", $"SSM min={gait.MinStaticStabilityMarginMeters:F4} m.");
            }
            else
            {
                access.AddRemark("No path", "Wire Path or Planes (≥2) for gait Tr → Preview. Or use tip-path Rb → Plan.");
            }

            var previewQ = q;
            Frame? previewBase = null;
            LeggedGait.TerrainHeight? previewTerrain = null;
            if (hasPath && trajGoo?.BasePath is { Count: > 0 } bp && trajGoo.Value is { Points.Count: > 0 } traj)
            {
                var mid = traj.Points.Count / 2;
                previewQ = traj.Points[mid].JointState.Positions.ToArray();
                previewBase = bp[Math.Min(mid, bp.Count - 1)];
                previewTerrain = trajGoo.TerrainSampler;
            }

            var preview = WalkingHexPreview.Build(mechanism, previewQ, previewBase, previewTerrain);

            access.SetItem(7, hasPath ? "Valid gait (SSM checked)." : "Stance only — no trajectory.");
            access.SetItem(0, goo);
            access.SetItem(1, new JointState(q));
            if (trajGoo is not null) access.SetItem(2, trajGoo);
            if (pathCurveOut is not null) access.SetItem(3, pathCurveOut);
            access.SetTwig(4, Garden.TwigFromList(pathPlanesOut));
            ColouredMeshes.Set(access, 5, preview.Meshes, preview.Colors);
            if (preview.SupportPolygon is not null) access.SetItem(6, preview.SupportPolygon);
        }
        catch (Exception ex)
        {
            access.AddError("Walk failed", ex.Message);
        }
    }

    private static Curve? ToCurve(object? value) => value switch
    {
        Curve c => c,
        Line l => new LineCurve(l),
        Polyline p => p.ToPolylineCurve(),
        Arc a => new ArcCurve(a),
        Circle ci => new ArcCurve(ci),
        _ => null
    };

    /// <summary>GH1 terrain probe: remark the start height and raise Lift to cover the terrain span under the path.</summary>
    private static double CheckTerrain(IDataAccess access, LeggedGait.TerrainHeight terrain, List<Plane> pathPlanes, Curve? pathCurve, double lift)
    {
        var probeX = pathPlanes.Count > 0 ? pathPlanes[0].OriginX : pathCurve!.PointAtStart.X;
        var probeY = pathPlanes.Count > 0 ? pathPlanes[0].OriginY : pathCurve!.PointAtStart.Y;
        var z0 = terrain(probeX, probeY);
        if (double.IsFinite(z0))
            access.AddRemark("Terrain", $"Terrain active — path projected onto support plane (probe Z={z0:F3} m).");
        else
            access.AddWarning("Terrain miss", $"Terrain miss at path start ({probeX:F3},{probeY:F3}) — enlarge Ground or move path.");

        double zMin = double.PositiveInfinity, zMax = double.NegativeInfinity;
        void Acc(double x, double y)
        {
            var z = terrain(x, y);
            if (!double.IsFinite(z)) return;
            if (z < zMin) zMin = z;
            if (z > zMax) zMax = z;
        }
        if (pathPlanes.Count >= 2)
        {
            foreach (var pl in pathPlanes) Acc(pl.OriginX, pl.OriginY);
        }
        else if (pathCurve is not null)
        {
            for (var i = 0; i <= 8; i++)
            {
                var p = pathCurve.PointAt(pathCurve.Domain.ParameterAt(i / 8.0));
                Acc(p.X, p.Y);
            }
        }
        if (double.IsFinite(zMin) && double.IsFinite(zMax))
        {
            var span = zMax - zMin;
            var need = Math.Max(0.02, 0.55 * span);
            if (lift < need)
            {
                lift = need;
                access.AddRemark("Lift raised", $"Lift raised to {lift:F3} m for terrain span {span:F3} m.");
            }
        }
        return lift;
    }

    private static double FlatTerrain(double x, double y) => 0;

    /// <summary>DOI / method-stack blobs stay in Motus.NET MethodProvenance, not in messages (copy of GH1).</summary>
    private static string StripMethodCite(string message)
    {
        if (string.IsNullOrEmpty(message)) return message;
        var cleaned = RxDoiParen.Replace(message, "");
        cleaned = RxDoiBare.Replace(cleaned, "");
        cleaned = RxLegIk.Replace(cleaned, "");
        return cleaned.Trim().TrimEnd(',', ';');
    }
}

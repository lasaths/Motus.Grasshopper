using Grasshopper2.Components;
using Grasshopper2.Parameters;
using GrasshopperIO;
using Motus.Core;
using Motus.Geometry;
using Motus.Gh2.Support;
using Motus.GH.Data;
using Motus.GH.Rhino;
using Motus.GH.Urdf;
using Rhino.Geometry;

namespace Motus.Gh2.Components.Model;

[IoId("8e7fece4-05b3-4dd4-a322-a1bcfc336303")]
public sealed class JointTableComponent : MotusComponent
{
    public JointTableComponent()
        : base("Motus Joint Table",
            "Build a Motus robot from a joint table (parent/child/type/origin). Plan uses tip path; optional AllDrivers promotes side branches.",
            "Model", 1) { }

    public JointTableComponent(IReader reader) : base(reader) { }

    protected override string IconName => "tree-structure";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddText("Parent", "Par", "Parent link names (first row root, usually base_link).", Access.Twig, Requirement.MayBeMissing);
        inputs.AddText("Child", "Ch", "Child link names.", Access.Twig, Requirement.MayBeMissing);
        inputs.AddText("Type", "Ty", "R / P / C / F per joint.", Access.Twig, Requirement.MayBeMissing);
        inputs.AddNumber("Ox", "Ox", "Joint origin X (m).", Access.Twig, Requirement.MayBeMissing);
        inputs.AddNumber("Oy", "Oy", "Joint origin Y (m).", Access.Twig, Requirement.MayBeMissing);
        inputs.AddNumber("Oz", "Oz", "Joint origin Z (m).", Access.Twig, Requirement.MayBeMissing);
        inputs.AddText("Name", "N", "Optional joint names.", Access.Twig, Requirement.MayBeMissing);
        inputs.AddText("Tip", "Tip", "Tip link for Plan/serial chain (default: last Child).", Access.Item, Requirement.MayBeMissing);
        inputs.AddPlane("Base", "B", "Optional base frame (ignored when BaseSE2 wired).", Access.Item, Requirement.MayBeMissing);
        inputs.AddNumber("Home", "Q", "Optional home q along Plan DOF order (tip first; + side branches when AllDrivers).", Access.Twig, Requirement.MayBeMissing);
        inputs.AddNumber("BaseSE2", "SE2", "Optional holonomic base goal X, Y, Yaw(rad); also used as preview base frame.", Access.Twig, Requirement.MayBeMissing);
        inputs.AddBoolean("AllDrivers", "All",
            "When true, Plan/Joint State = tip path + side-branch drivers (same layout as Motus Robot AllDrivers). Tip-descendant tools stay off Plan. Default tip path only.").Set(false);
    }

    protected override void AddOutputs(OutputAdder outputs)
    {
        outputs.AddGeneric("Robot", "Rb", "Robot model (same as Motus Robot).");
        outputs.AddMesh("Mesh", "M", "Robot preview meshes at home pose.", Access.Twig);
    }

    protected override void Process(IDataAccess access)
    {
        var parents = TwigItems.Read<string>(access, 0, out _);
        var children = TwigItems.Read<string>(access, 1, out _);
        var types = TwigItems.Read<string>(access, 2, out _);
        var ox = TwigItems.Read<double>(access, 3, out _);
        if (parents.Count == 0 || children.Count == 0 || types.Count == 0 || ox.Count == 0)
        {
            access.AddError("Table incomplete", "Wire Parent, Child, Type, Ox lists (same length).");
            return;
        }

        var oy = TwigItems.Read<double>(access, 4, out _);
        var oz = TwigItems.Read<double>(access, 5, out _);
        var names = TwigItems.Read<string>(access, 6, out _);
        access.GetItem(7, out string? tipLink);
        var hasBase = access.GetItem(8, out Plane basePl) && basePl.IsValid;
        var home = TwigItems.Read<double>(access, 9, out _);
        var baseSe2 = TwigItems.Read<double>(access, 10, out _);
        access.GetItem(11, out bool allDrivers);

        var n = parents.Count;
        if (children.Count != n || types.Count != n || ox.Count != n)
        {
            access.AddError("Length mismatch", "Parent/Child/Type/Ox must be the same length.");
            return;
        }

        try
        {
            var rows = new JointTableRow[n];
            for (var i = 0; i < n; i++)
            {
                rows[i] = new JointTableRow(
                    i < names.Count && !string.IsNullOrWhiteSpace(names[i]) ? names[i] : $"j{i}",
                    parents[i], children[i], types[i], ox[i],
                    i < oy.Count ? oy[i] : 0,
                    i < oz.Count ? oz[i] : 0,
                    0, 0, 1,
                    -Math.PI, Math.PI);
            }

            var tree = JointTableTrees.FromRows(rows, "joint_table");
            var root = string.IsNullOrWhiteSpace(parents[0]) ? "base_link" : parents[0].Trim();
            if (string.IsNullOrWhiteSpace(tipLink))
                tipLink = children[^1];
            tipLink = tipLink.Trim();

            var tip = tree.ExtractSerialTip(root, tipLink);
            IReadOnlyList<JointLimit> limits;
            IReadOnlyList<string>? jointNames = tip.JointNames;
            int axisCount;
            string sourceNote;

            if (allDrivers && tree.DriverCount > tip.Chain.Joints.Length)
            {
                var layout = PlanDofComposer.TipThenSideBranches(tree, tip.JointNames, tipLink, excludeTipDescendants: true);
                limits = layout.Limits;
                jointNames = layout.JointNames;
                axisCount = layout.JointNames.Count;
                sourceNote = "Motus Joint Table; tip + side-branch drivers";
                access.AddRemark("AllDrivers",
                    $"AllDrivers: Plan has {axisCount} axes (tip {layout.TipAxisCount} + side branches). Plane/LIN = tip IK (branches held); joint goals move side branches.");
            }
            else
            {
                limits = LimitsAlongTip(tree, tip.JointNames);
                axisCount = tip.Chain.Joints.Length;
                sourceNote = "Motus Joint Table";
                if (tree.DriverCount != tip.Chain.Joints.Length)
                {
                    access.AddWarning("Side branches",
                        $"Tree has {tree.DriverCount} drivers; Plan/Joint State use tip path '{tipLink}' ({tip.Chain.Joints.Length} axes). Side branches are TreeFK preview only (enable AllDrivers to promote).");
                }
            }

            if (limits.Count != axisCount)
            {
                access.AddError("DOF mismatch", $"Plan DOF joint count mismatch ({limits.Count} vs {axisCount}).");
                return;
            }

            var preset = new RobotPreset
            {
                Manufacturer = RobotManufacturer.Unknown,
                ModelName = "joint_table",
                Family = "serial",
                AxisCount = axisCount,
                JointLimits = limits,
                BaseFrame = BaseFrame.Identity,
                ToolFrame = tip.TipToolOffset is { } off ? new ToolFrame(off, "tool") : ToolFrame.Identity,
                SourceNote = sourceNote,
            };

            var model = jointNames is null ? new RobotModel(preset) : new RobotModel(preset, collisionModel: null, jointNames);
            var goo = new RobotModelGoo(model) { Chain = tip.Chain, Tree = tree };

            if (baseSe2.Count >= 3)
            {
                var mobility = new MobilityModel.HolonomicSE2(baseSe2[0], baseSe2[1], baseSe2[2]);
                goo.MobilityGoal = mobility;
                goo.BaseFrameOverride = mobility.BaseFrame;
            }
            else if (hasBase)
                goo.BaseFrameOverride = FrameConversion.FromPlane(basePl);

            if (home.Count > 0)
            {
                var q = new double[preset.AxisCount];
                for (var i = 0; i < q.Length; i++) q[i] = i < home.Count ? home[i] : 0;
                var homeState = new JointState(q);
                var val = homeState.Validate(preset.JointLimits);
                if (!val.IsValid)
                {
                    access.AddError("Home out of limits", string.Join(" ", val.Errors));
                    return;
                }
                goo.PreviewHome = homeState;
            }

            if (tree.DriverCount > tip.Chain.Joints.Length)
            {
                var fullQ = new double[tree.DriverCount];
                if (home.Count > 0)
                {
                    IReadOnlyList<string> order = jointNames ?? tip.JointNames;
                    var byName = new Dictionary<string, double>(order.Count, StringComparer.OrdinalIgnoreCase);
                    for (var i = 0; i < order.Count && i < home.Count; i++)
                        byName[order[i]] = home[i];
                    for (var di = 0; di < tree.DriverCount; di++)
                    {
                        var jName = tree.Joints[tree.DriverJointIndices[di]].Name;
                        if (byName.TryGetValue(jName, out var v))
                            fullQ[di] = v;
                    }
                }
                goo.TreeDriverHome = new JointState(fullQ);
            }

            access.SetItem(0, goo);
            RobotPreview.SetMeshes(access, 1, goo, $"jointtbl:{tree.Fingerprint}");
        }
        catch (Exception ex)
        {
            access.AddError("Joint table failed", ex.Message);
        }
    }

    // Copy of the private GH1 MotusJointTableComponent.LimitsAlongTip.
    private static List<JointLimit> LimitsAlongTip(KinematicTree tree, IReadOnlyList<string> tipJointNames)
    {
        var byName = new Dictionary<string, KinematicJoint>(tree.Joints.Count, StringComparer.OrdinalIgnoreCase);
        foreach (var j in tree.Joints)
            byName[j.Name] = j;

        var limits = new List<JointLimit>(tipJointNames.Count);
        foreach (var name in tipJointNames)
        {
            if (!byName.TryGetValue(name, out var j))
                throw new InvalidOperationException($"Tip joint '{name}' missing from tree.");
            var vel = j.Velocity ?? Math.PI;
            limits.Add(new JointLimit(j.Lower, j.Upper, j.Type == KinematicJointType.Prismatic ? JointCoordinateUnit.Meters : JointCoordinateUnit.Radians, vel, vel * 2));
        }
        return limits;
    }
}

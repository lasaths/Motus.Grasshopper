using Grasshopper2.Components;
using Grasshopper2.Data;
using Grasshopper2.Parameters;
using GrasshopperIO;
using Motus.Core;
using Motus.Geometry;
using Motus.Gh2.Support;
using Motus.GH;
using Motus.GH.Rhino;
using Rhino.Geometry;

namespace Motus.Gh2.Components.Plan;

[IoId("9a519660-abcc-46ec-9ce0-dc45e8a8819b")]
public sealed class PickPlaceComponent : MotusComponent
{
    public PickPlaceComponent()
        : base("Motus Pick Place", "Expand grasp/place/object lists into Motus Move segments (LIN/SET/Attach/Detach cycles).", "Plan") { }

    public PickPlaceComponent(IReader reader) : base(reader) { }

    protected override string IconName => "line-segments";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddPlane("Grasp", "G", "Grasp TCP planes (visit order).", Access.Twig, Requirement.MayBeMissing);
        inputs.AddPlane("Place", "Pl", "Place TCP planes (same count as Grasp).", Access.Twig, Requirement.MayBeMissing);
        inputs.AddGeneric("Objects", "O", "Collision objects to attach (same count).", Access.Twig, Requirement.MayBeMissing);
        inputs.AddNumber("Approach", "Az", "Hover height above grasp/place along world +Z (m).").Set(0.08);
        inputs.AddNumber("Open", "Wopen", "Open jaw width (m).").Set(0.085);
        inputs.AddNumber("Close", "Wclose", "Close jaw width (m), brick short side.").Set(0.04);
        inputs.AddNumber("Step", "St", "LIN step (m).").Set(0.005);
        inputs.AddBoolean("Sampling Transfers", "RRT", "Route travel between hover poses with RRT-Connect; approaches and retracts remain LIN.").Set(false);
        inputs.AddText("Touch Bodies", "Touch", "Explicit gripper collision body names permitted to contact the current workpiece during grasp/release (e.g. robotiq_2f85).", Access.Twig, Requirement.MayBeMissing);
    }

    protected override void AddOutputs(OutputAdder outputs) =>
        outputs.AddGeneric("Segments", "Seg", "Motion segments for Motus Program.", Access.Twig);

    protected override void Process(IDataAccess access)
    {
        var graspPlanes = TwigItems.Read<Plane>(access, 0, out _);
        var placePlanes = TwigItems.Read<Plane>(access, 1, out _);
        var rawObjects = TwigItems.Read<object>(access, 2, out _);
        if (graspPlanes.Count == 0 || placePlanes.Count == 0 || rawObjects.Count == 0)
            return;

        access.GetItem(3, out double approach);
        access.GetItem(4, out double openW);
        access.GetItem(5, out double closeW);
        access.GetItem(6, out double step);
        access.GetItem(7, out bool sampling);
        var touchRaw = TwigItems.Read<string>(access, 8, out _);
        // Detach-at-place restores the workpiece into the gripper; without Touch, Program Tr is null: fail closed.
        if (!PickPlaceTouchContract.TryRequireTouch(touchRaw, out var touchBodies, out var touchErr))
        {
            access.AddError("Touch missing", touchErr!);
            return;
        }

        if (graspPlanes.Count != placePlanes.Count || graspPlanes.Count != rawObjects.Count)
        {
            access.AddError("Count mismatch", $"Grasp ({graspPlanes.Count}), Place ({placePlanes.Count}), Objects ({rawObjects.Count}) must match.");
            return;
        }

        if (!double.IsFinite(approach) || !double.IsFinite(step) || !double.IsFinite(openW) || !double.IsFinite(closeW)
            || approach < 0 || step <= 0 || openW < 0 || closeW < 0)
        {
            access.AddError("Invalid input", "Approach/Step/Open/Close must be non-negative (Step > 0).");
            return;
        }

        var grasps = new List<CartesianPose>(graspPlanes.Count);
        var places = new List<CartesianPose>(placePlanes.Count);
        var objects = new List<CollisionObject>(rawObjects.Count);
        for (var i = 0; i < graspPlanes.Count; i++)
        {
            if (!graspPlanes[i].IsValid || !placePlanes[i].IsValid)
            {
                access.AddError("Invalid plane", $"Invalid plane at index {i}.");
                return;
            }

            grasps.Add(new CartesianPose(FrameConversion.FromPlane(graspPlanes[i])));
            places.Add(new CartesianPose(FrameConversion.FromPlane(placePlanes[i])));
            if (rawObjects[i] is not CollisionObject co)
            {
                access.AddError("Invalid object", $"Objects[{i}] must be a Motus collision object.");
                return;
            }
            objects.Add(co);
        }

        var open = new EndEffectorState(new Dictionary<string, double> { ["width"] = openW });
        var close = new EndEffectorState(new Dictionary<string, double> { ["width"] = closeW });
        IReadOnlyList<MotionSegment> segments;
        try
        {
            segments = PickPlaceCycle.ExpandMany(grasps, places, objects, approach, open, close, step,
                options: new PickPlaceOptions { UseSamplingTransfers = sampling, TouchBodies = touchBodies.ToList() });
        }
        catch (Exception ex)
        {
            access.AddError("Pick place failed", ex.Message);
            return;
        }

        access.SetTwig(0, Garden.TwigFromList(segments));
    }
}

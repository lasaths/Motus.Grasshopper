using Grasshopper2.Components;
using Grasshopper2.Parameters;
using GrasshopperIO;
using Motus.Geometry;
using Motus.Gh2.Support;

namespace Motus.Gh2.Components.Urdf;

[IoId("227ce326-8f93-4c57-a5db-04482cc6ce10")]
public sealed class UrdfLinkComponent : MotusComponent
{
    public UrdfLinkComponent() : base("Motus Urdf Link", "URDF link from Rhino geometry (meters; Box/Mesh/Brep/Surface).", "Urdf") { }

    public UrdfLinkComponent(IReader reader) : base(reader) { }

    protected override string IconName => "stack";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddText("Name", "N", "Link name (unique within the description).");
        inputs.AddGeneric("Visual", "V", "Optional visual geometry in link frame (meters); empty creates a frame-only link.", Access.Twig, Requirement.MayBeMissing);
        inputs.AddGeneric("Collision", "C", "Optional collision geometry; policy controls whether omitted geometry uses Visual.", Access.Twig, Requirement.MayBeMissing);
        inputs.AddText("Collision Policy", "CP", "Visual (default), Explicit (only C), or None.").Set("Visual");
    }

    protected override void AddOutputs(OutputAdder outputs) =>
        outputs.AddGeneric("Link", "L", "URDF link.");

    protected override void Process(IDataAccess access)
    {
        if (!access.GetItem(0, out string? name) || string.IsNullOrWhiteSpace(name))
        {
            access.AddError("Name required", "Name is required.");
            return;
        }

        var visuals = TwigItems.Read<object>(access, 1, out _);
        var collisions = TwigItems.Read<object>(access, 2, out _);
        access.GetItem(3, out string? policy);
        policy = (policy ?? "Visual").Trim().ToLowerInvariant();
        if (policy is not ("visual" or "explicit" or "none"))
        {
            access.AddError("Bad policy", "Collision Policy must be Visual, Explicit or None.");
            return;
        }

        try
        {
            // Same as GH1: TryConvertAll fails on an empty list, so an empty Visual is an error
            // (the GH1 input description says it makes a frame-only link).
            if (!UrdfGeometryFromObject.TryConvertAll(visuals, out var visualGeoms, out var visualError))
            {
                access.AddError("Visual geometry", visualError ?? "Visual geometry is required.");
                return;
            }

            List<UrdfGeometry> collisionGeoms;
            if (policy == "none" || (policy == "explicit" && collisions.Count == 0))
                collisionGeoms = [];
            else if (collisions.Count == 0)
                collisionGeoms = visualGeoms;
            else if (!UrdfGeometryFromObject.TryConvertAll(collisions, out collisionGeoms, out var collisionError))
            {
                access.AddError("Collision geometry", collisionError ?? "Collision geometry is invalid.");
                return;
            }

            access.SetItem(0, new UrdfLink(name, visualGeoms, collisionGeoms));
        }
        catch (Exception ex)
        {
            access.AddError("Link failed", ex.Message);
        }
    }
}

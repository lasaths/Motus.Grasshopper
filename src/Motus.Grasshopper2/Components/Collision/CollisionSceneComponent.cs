using System.Xml.Linq;
using Grasshopper2.Components;
using Grasshopper2.Data;
using Grasshopper2.Parameters;
using GrasshopperIO;
using Motus.Core;
using Motus.Presets;
using Path = System.IO.Path;

namespace Motus.Gh2.Components.Collision;

[IoId("6cb36c64-a3ae-411b-8991-64b674d24409")]
public sealed class CollisionSceneComponent : MotusComponent
{
    public CollisionSceneComponent() : base("Motus Collision Scene", "Merge collision objects; optional SRDF allowed pairs and groups.", "Collision") { }

    public CollisionSceneComponent(IReader reader) : base(reader) { }

    protected override string IconName => "circles-three-plus";

    protected override void AddInputs(InputAdder inputs)
    {
        inputs.AddGeneric("Objects", "O", "Collision objects.", Access.Twig, Requirement.MayBeMissing);
        inputs.AddText("Srdf", "S", "Optional SRDF file path (disable_collisions pairs). Relative paths resolve beside the document.", Access.Item, Requirement.MayBeMissing);
    }

    protected override void AddOutputs(OutputAdder outputs)
    {
        outputs.AddGeneric("Scene", "Sc", "Collision scene.");
        outputs.AddGeneric("Groups", "G", "Planning groups from SRDF (optional).", Access.Twig);
        outputs.AddText("EndEffectors", "EE", "End-effector map from SRDF as name=parent_link entries.", Access.Twig);
        outputs.AddMesh("Mesh", "M", "Preview meshes of the scene obstacles.", Access.Twig);
    }

    protected override void Process(IDataAccess access)
    {
        var objects = new List<CollisionObject>();
        if (access.GetITwig(0, out var twig) && twig is not null)
        {
            var skipped = 0;
            for (var i = 0; i < twig.LeafCount; i++)
            {
                if (twig.NullAt(i)) continue;
                if (twig.ItemAt(i) is CollisionObject co) objects.Add(co);
                else skipped++;
            }
            if (skipped > 0)
                access.AddWarning("Skipped inputs", $"Skipped {skipped} non-collision input(s).");
        }

        var scene = new CollisionScene(objects);
        var groups = new List<PlanningGroup>();
        var endEffectors = new List<string>();
        if (access.GetItem(1, out string? srdfPath) && !string.IsNullOrWhiteSpace(srdfPath))
        {
            var resolved = ResolveBesideDocument(srdfPath);
            if (resolved is null)
            {
                access.AddWarning("SRDF not found", $"SRDF file not found: {srdfPath}");
            }
            else
            {
                try
                {
                    // shortcut: re-reads the SRDF each solve (GH1 cached by write time); add a cache if it shows in profiles.
                    var doc = XDocument.Load(resolved);
                    scene = SrdfLoader.MergeAllowedPairs(scene, SrdfLoader.LoadAllowedPairs(doc));
                    groups = SrdfLoader.LoadGroups(doc).ToList();
                    endEffectors = SrdfLoader.LoadEndEffectors(doc)
                        .Select(kv => $"{kv.Key}={kv.Value}")
                        .OrderBy(s => s, StringComparer.OrdinalIgnoreCase)
                        .ToList();
                }
                catch (Exception ex)
                {
                    access.AddWarning("SRDF load failed", $"SRDF load failed: {ex.Message}");
                }
            }
        }

        access.SetItem(0, scene);
        access.SetTwig(1, Garden.TwigFromList(groups));
        access.SetTwig(2, Garden.TwigFromList(endEffectors));
        CollisionPreview.SetMeshes(access, 3, scene);
    }

    /// <summary>Absolute path, or relative to the document folder and its parents (GH1 resolved the same way).</summary>
    // shortcut: no bundled resources/ lookup or stale-machine path recovery (GH1 UrdfPathResolver); port it with the Robot components.
    private string? ResolveBesideDocument(string path)
    {
        if (File.Exists(path)) return Path.GetFullPath(path);
        if (Path.IsPathRooted(path)) return null;
        var file = Document?.File;
        var dir = file is { HasPath: true } ? Path.GetDirectoryName(file.Path) : null;
        for (var i = 0; i < 8 && dir is not null; i++)
        {
            var candidate = Path.GetFullPath(Path.Combine(dir, path));
            if (File.Exists(candidate)) return candidate;
            dir = Directory.GetParent(dir)?.FullName;
        }
        return null;
    }
}

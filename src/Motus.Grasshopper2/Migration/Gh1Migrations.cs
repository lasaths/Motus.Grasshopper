using Grasshopper2.Doc.Migration;

namespace Motus.Gh2.Migration;

/// <summary>
/// Maps GH1 Motus components onto their GH2 counterparts so GH1 definitions open in GH2 with wires kept.
/// GH2 finds this table by itself. Inputs and outputs keep their GH1 order; extra GH2 outputs (the
/// preview "Mesh" outputs) come after the GH1 ones and start unconnected.
/// Only ported components are listed; the rest open as GH1 interop components until they are ported.
/// </summary>
public sealed class Gh1Migrations : IMigrationTable
{
    /// <summary>(GH1 ComponentGuid, GH2 IoId, GH1 input count, GH1 output count). Public for the tests.</summary>
    public static readonly (string Gh1, string Gh2, int Inputs, int Outputs)[] Rules =
    [
        ("c1a2b3c4-d5e6-4789-a012-3456789abcde", "94fcf1d7-cf4a-4e02-9fba-a90aa978adbd", 3, 1), // Collision Sphere
        ("7187b866-deb7-47b7-86a7-44b368af21d1", "91ccb9c9-e22c-49c2-af0d-106e8d755737", 4, 1), // Collision Plane
        ("d2b3c4d5-e6f7-4890-b123-456789abcdef", "5878ac7e-ebc4-401c-8b47-7017aff3c9f2", 5, 1), // Collision Box
        ("f4d5e6f7-a8b9-4012-d345-6789abcdef01", "ca964fd3-0534-4577-8832-45f1d3ad0604", 3, 1), // Collision Mesh
        ("e3c4d5e6-f7a8-4901-c234-56789abcdef0", "6cb36c64-a3ae-411b-8991-64b674d24409", 2, 3), // Collision Scene
        ("91e2a9db-cfb4-4a6c-99a3-305ba27fdf1e", "c64f4bd4-0f30-4123-8349-00e72f90244c", 5, 1), // Planning Group
        ("0c464ac8-0e1d-4c7a-9c8c-0a21f1046314", "c2f1cbcc-01dd-4ad7-a861-b2cbca22a491", 5, 1), // Attach Body
        ("86e87c03-366b-4de3-9448-3b154cd28f24", "8ce8d29e-1221-4ab2-bbea-0251c97c95e9", 4, 1), // Terrain Patch
    ];

    public IEnumerable<IMigrateBase> CreateMigrators() =>
        Rules.Select(r => (IMigrateBase)Gh1MigrationRule.Identity(r.Gh1, r.Gh2, r.Inputs, r.Outputs));
}

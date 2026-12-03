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
        ("aa3e8488-943e-426f-b205-e8db5f684998", "35cb849a-2fa8-4cb9-beea-320853ed6f03", 9, 1), // Robot
        ("84b06a7d-8a3d-46ec-968f-25e74c249ad1", "dcca1008-7f08-47ad-904e-2ffbc87a87c6", 0, 1), // UR10e Robotiq
        ("99b5f4ba-b62b-40d4-9ff2-89398b728af8", "0d2d8931-20ff-4e5b-8a90-74438381b0eb", 1, 4), // Robot Info
        ("5ecb9136-f695-46d7-9d36-5ee05628761e", "82a8a593-5a6c-4c5a-ad8d-52434162ae21", 5, 1), // Robot From Description
        ("2b3c4d5e-6f7a-4b2c-9d3e-4f5a6b7c8d92", "227ce326-8f93-4c57-a5db-04482cc6ce10", 4, 1), // Urdf Link
        ("3c4d5e6f-7a8b-4c3d-ae4f-5a6b7c8d9ea3", "d06a9259-1e0c-4934-9566-bfe67ad77757", 10, 1), // Urdf Joint
        ("4d5e6f7a-8b9c-4d4e-bf5a-6b7c8d9eafb4", "0b464dbb-ccd6-4eb3-9a18-077c93af7ea7", 4, 1), // Urdf Assemble
        ("5e6f7a8b-9c0d-4e5f-ca6b-7c8d9eafb0c5", "2fefb2ed-f7c3-4ca8-bfcc-d23068bae3ec", 1, 2), // Urdf Explode
        ("6f7a8b9c-0d1e-4f60-db7c-8d9eafb0c1d6", "bbb954eb-da9a-4bd6-ae84-8fcea0058f0f", 5, 1), // Urdf Attach
        ("2f6c1d3a-9b7e-4c5a-8e2d-6a1f4b3c7d90", "646c6e06-409f-45ab-ad02-bcd5d69cdb36", 3, 2), // Export URDF (GH2 adds a Write input)
    ];

    public IEnumerable<IMigrateBase> CreateMigrators() =>
        Rules.Select(r => (IMigrateBase)Gh1MigrationRule.Identity(r.Gh1, r.Gh2, r.Inputs, r.Outputs));
}

using Grasshopper2.Doc.Migration;

namespace Motus.Gh2.Migration;

/// <summary>
/// Maps GH1 Motus components onto their GH2 counterparts so GH1 definitions open in GH2 with wires kept.
/// GH2 finds this table by itself. Dynamic pins use semantic names; extra GH2 outputs (the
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
        ("c8f2a1d0-4e3b-4a7c-9d1e-2b6f8a0c5e71", "bfea1972-10dc-482e-88db-24aef81572df", 6, 1), // Serial Chain
        ("a9e1c3f0-7b2d-4e8a-9c1f-6d4b2a0e8f73", "21881f3d-019e-4e5e-a0d1-446fab9440b3", 9, 1), // Stewart
        ("b7c4e2a1-9f3d-4b6e-8c1d-2a5f9e0b3d71", "599e5d04-1562-439a-a2be-88152ad7cbfb", 9, 1), // Tool (GH2 adds a Cap input; the GH1 dropdown value is not carried over)
        ("c3d4e5f6-a7b8-4901-c234-56789abcdef2", "acb8ccfa-6484-4626-83bc-9a5646eb985b", 2, 1), // Load Mesh
        ("a1b2c3d4-e5f6-7890-abcd-ef1234567890", "cd0c7c9c-01ea-4abb-b88e-62e6d8fc3293", 4, 1), // Tool State (GH2 adds a Preset input; the GH1 dropdown value is not carried over)
        ("9a49a661-ff4c-4b96-bb57-c977ee6f9da2", "965bf3d3-d748-443a-8bb4-4c384c4860a9", 3, 1), // Leg
        ("92f0d969-c8ef-47c5-9ec7-514bebbd8441", "2bd85ec0-cc7e-4538-a2ce-569f02297d59", 4, 1), // Body
        ("aa18b783-9a1c-44f8-bd2b-e508c3d372ac", "ec100425-bdb9-414b-ba30-5d1f9190b9dd", 7, 1), // Mechanism
        ("76051f49-2641-4530-8b79-c5635a8e6eaf", "675429a7-8e4e-40a1-bd93-628dac8aa1f9", 2, 1), // Body Pose
        ("236f9a53-c07b-4663-bf27-950e20fb59ab", "4acec085-067f-445a-8963-143ea2b09d47", 8, 8), // Walk
        ("a1b2c3d4-5e6f-7081-92a3-b4c5d6e7f809", "bbd18bcd-84dc-4aba-a51e-d6cf59f30c69", 3, 1), // Reach Samples
        ("a4b5c6d7-e8f9-4012-b345-6789abcdef01", "e2a73cd8-f130-4915-ba31-b4028877cb1e", 5, 1), // Collision Boxes
        ("b5c6d7e8-f9a0-4123-c456-789abcdef012", "9a519660-abcc-46ec-9ce0-dc45e8a8819b", 9, 1), // Pick Place
        ("d9e3b2c1-5f4a-4b8d-9e2f-3c7a1d0b6f82", "8e7fece4-05b3-4dd4-a322-a1bcfc336303", 12, 1), // Joint Table
        ("380f17c2-5d5f-4f77-a251-8309f25ef61e", "1ece996d-1e22-4c1b-953d-5d6b44283a2b", 2, 1), // Joint State (GH2 adds Degrees and GH1 Reviewed)
        ("f1a2b3c4-d5e6-4789-a123-4567890abcde", "2f275784-5a6c-4aac-a641-96d9a9a9d058", 2, 1), // TCP Pose
        ("11d59b15-ffe2-488e-83b8-52eddf772025", "802e16ef-0779-4884-bb1a-9ffe8c960699", 5, 1), // Sampling Settings
        ("133ba1e0-5b0e-46f7-92e8-31aaa7e60a55", "bf9bf13d-030e-474b-b14d-5a26977ccc17", 2, 3), // Waypoints
        ("0a443b6f-605b-48e3-843c-cd0a709f8379", "6d125dd0-7861-49b8-b46e-fc05709dd2d3", 4, 4), // Export
        ("8bb0bae3-527f-4e80-a8a4-c8a88b7276de", "6b7d3064-30c2-4897-b67c-e7da34860249", 8, 4), // Plan (maximum GH1 layout)
        ("7c4e9a2f-1b3d-4e8a-9f6c-2d8b5a7e9c31", "9cbc41cd-3903-46a5-9ee1-5b65a0b171d5", 8, 1), // Move (union of GH1 pin layouts)
        ("8d5f0b3e-2c4e-4f9b-0a7d-3e9c6b8f0d42", "beccd265-9efa-4d25-8fe3-413dfd7f5126", 8, 3), // Program
        ("8585f8a2-f9c2-46a2-8216-959233e54b3d", "a53efc99-ffe9-40f8-86fb-cac5ae68aab6", 4, 2), // Assembly Structure
        ("d627c341-a801-4299-9c9e-dfe45d11a642", "0456d50b-0d5e-46bb-b202-6d15c478afc7", 6, 1), // Assembly Site
        ("dacb82c2-aaaa-4703-a074-ce482518c24f", "a1320c12-ed63-4f55-a51a-b553a5e567a4", 11, 4), // Assembly Plan
        ("edc2b97a-2acb-461b-95af-0530cd3c983d", "60f83ab2-b4b7-4952-b4cb-3d6fba0506db", 2, 5), // Assembly Preview
        ("cb74724b-20f3-4e11-9cc0-9dc8fdb4a89d", "16fd3718-40db-4748-a7b7-3ac1c611883c", 7, 8), // Assembly Bracing
        ("d4a8f1c2-3e5b-4a7d-9c1e-8f2b6d4e0a91", "0c46e70b-2c4a-4a08-af64-82be7c9cd26a", 4, 6), // Preview (GH2 adds Start Meshes and Obstacles outputs)
        // Intentionally GH1-only, no rule (Lassie, 15 Dec 2026): Motus Scrub Slider (e1f2a3b4-c5d6-4789-a012-3456789abc01)
        // and the 14 Motus typed params (Param_MotusRobot ... Param_MotusRobotDescription). GH2 uses its native slider and generic params.
    ];

    public IEnumerable<IMigrateBase> CreateMigrators()
    {
        foreach (var r in Rules)
        {
            if (r.Gh1 is SavedPins.JointState or SavedPins.Plan or SavedPins.Move)
                yield return new ReviewedMigration(r.Gh1, r.Gh2, r.Outputs);
            else
                yield return Gh1MigrationRule.Identity(r.Gh1, r.Gh2, r.Inputs, r.Outputs);
        }
    }

    private sealed class ReviewedMigration(string source, string target, int outputs) : IMigrateComponent
    {
        public Guid Grasshopper1Id => Guid.Parse(source);

        public Grasshopper2.Doc.IDocumentObject Migrate(Grasshopper2.Interop.IGH_Component component)
        {
            // Some GH1 definitions predate Plan's Duration output or the optional Robot input.
            var map = SavedPins.Map(source, Enumerable.Range(0, component.InputCount)
                .Select(i => component.Input(i).Name));
            if (component.OutputCount > outputs)
                throw new InvalidOperationException($"Unsupported GH1 {component.Name} output count {component.OutputCount}.");
            var outputMap = Enumerable.Range(0, component.OutputCount).Select(i => (i, i)).ToArray();
            var rule = new Gh1MigrationRule(source, target, map, outputMap)
                .WithValue(source == SavedPins.JointState ? 3 : 9, [false]);
            // GH1 exposes the option on Param_Number, not on the generic interop wrapper.
            if (source == SavedPins.JointState)
            {
                var joints = component.Input(map.Single(pair => pair.Target == 0).Source).UnderlyingObject;
                if (joints.GetType().GetProperty("UseDegrees")?.GetValue(joints) is bool degrees)
                    rule = rule.WithValue(2, [degrees]);
            }
            return ((IMigrateComponent)rule).Migrate(component);
        }
    }
}

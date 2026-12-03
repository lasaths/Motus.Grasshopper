using Grasshopper2.Data;
using Grasshopper2.Components;
using Motus.Core;
using Motus.GH.Rhino;
using Rhino.Geometry;

namespace Motus.Gh2.Components.Collision;

/// <summary>
/// GH1 drew collision meshes in DrawViewportMeshes. GH2 previews output geometry by itself, so the
/// collision components put their preview meshes on a "Mesh" output instead.
/// </summary>
internal static class CollisionPreview
{
    public static void SetMeshes(IDataAccess access, int index, CollisionObject obj)
    {
        var mesh = KinematicsPreview.CollisionObjectMesh(obj);
        access.SetTwig(index, Garden.TwigFromList(mesh is null ? new List<Mesh>() : [mesh]));
    }

    public static void SetMeshes(IDataAccess access, int index, CollisionScene scene) =>
        access.SetTwig(index, Garden.TwigFromList(KinematicsPreview.CollisionSceneMeshes(scene).ToList()));
}

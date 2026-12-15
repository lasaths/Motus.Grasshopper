using Grasshopper2.Components;
using Grasshopper2.Data;
using Motus.GH.Data;
using Motus.GH.Preview;

namespace Motus.Gh2.Support;

internal static class RobotPreview
{
    /// <summary>
    /// Home-pose robot meshes on a Mesh output. GH1 draws the same meshes itself as a white ghost; GH2 previews
    /// them through the output parameter instead.
    /// </summary>
    public static void SetMeshes(IDataAccess access, int index, RobotModelGoo goo, string? sourcePath)
    {
        RobotViewportPreview.Build(goo, sourcePath, out var meshes, out _);
        access.SetTwig(index, Garden.TwigFromList(meshes));
    }

    /// <summary>Robot input as the GH2 carrier, or null.</summary>
    public static RobotModelGoo? Read(IDataAccess access, int index) =>
        access.GetItem(index, out object? value) && value is RobotModelGoo { Value: not null } goo ? goo : null;
}

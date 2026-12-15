using Motus.Core;
using Motus.GH.Data;
using Motus.GH.Rhino;
using Motus.GH.Urdf;
using Rhino.Display;
using Rhino.Geometry;
using System.Drawing;

namespace Motus.GH.Preview;

internal static partial class RobotViewportPreview
{
  public static void Build(
    RobotModelGoo goo,
    string? sourcePath,
    out List<Mesh> meshes,
    out List<Line> wires)
  {
    meshes = [];
    wires = [];
    if (goo.Value is null) return;

    goo.EnsureChainFromPath(sourcePath);
    goo.UrdfSourcePath ??= sourcePath;
    var home = goo.PreviewHome ?? HomePoseLookup.HomeOrZeros(goo.Value, sourcePath);
    var ctx = RobotContext.FromGoo(goo);
    var geometry = RobotPreviewGeometry.ForViewport(
        ctx.PreviewGeometry ?? ctx.EffectiveModel.CollisionModel,
        goo.Tool);
    if (geometry is not null &&
        KinematicsPreview.PreviewMeshCache.TryCreate(
            ctx.EffectiveModel, geometry, ctx.Chain, ctx.Base, ctx.Tool, goo.Tool?.Capabilities,
            goo.PreviewMeshColors, goo.Tree, goo.Value?.JointNames, goo.Tool?.Bindings,
            goo.TreeDriverHome) is { } cache)
    {
      using (cache)
        meshes = cache.MeshesFor(home);
    }
    else
    {
      meshes = KinematicsPreview
        .LinkMeshes(ctx.EffectiveModel, home, geometry, ctx.Chain, ctx.Base, ctx.Tool)
        .ToList();
    }
    wires = KinematicsPreview
      .LinkLines(ctx.EffectiveModel, home, ctx.Chain, ctx.Base, ctx.Tool)
      .ToList();
  }

  /// <summary>Planning collision hull at home (includes tool collision geometry).</summary>
  public static List<Mesh> BuildPlanningCollisionMeshes(RobotModelGoo goo, string? sourcePath)
  {
    if (goo.Value is null) return [];

    goo.EnsureChainFromPath(sourcePath);
    goo.UrdfSourcePath ??= sourcePath;
    var home = goo.PreviewHome ?? HomePoseLookup.HomeOrZeros(goo.Value, sourcePath);
    var ctx = RobotContext.FromGoo(goo);
    var geometry = PlanningCollisionGeometry(ctx, goo.Tool);
    if (geometry is null) return [];

    if (KinematicsPreview.PreviewMeshCache.TryCreate(
            ctx.EffectiveModel, geometry, ctx.Chain, ctx.Base, ctx.Tool, goo.Tool?.Capabilities,
            tree: goo.Tree, armJointNames: goo.Value?.JointNames, toolBindings: goo.Tool?.Bindings,
            treeDriverHome: goo.TreeDriverHome) is { } cache)
    {
      using (cache)
        return cache.MeshesFor(home);
    }

    return KinematicsPreview
      .LinkMeshes(ctx.EffectiveModel, home, geometry, ctx.Chain, ctx.Base, ctx.Tool)
      .ToList();
  }

  /// <summary>
  /// URDF collision is arm links only (Robotiq visual DAE has no collision tag).
  /// Plan uses the bundled tool hull — keep that on the preview model.
  /// </summary>
  internal static RobotCollisionModel? PlanningCollisionGeometry(RobotContext ctx, ToolDefinition? tool)
  {
    var geometry = ctx.EffectiveModel.CollisionModel;
    if (geometry?.ToolGeometry is not null || tool?.Geometry is null)
      return geometry;
    return new RobotCollisionModel(
        geometry?.Links ?? [],
        tool.Geometry,
        tool.GeometryInFlangeFrame,
        tool.GeometryAttachOffset);
  }

  public static BoundingBox ComputeBounds(IReadOnlyList<Mesh> meshes, IReadOnlyList<Line> wires)
  {
    var bb = BoundingBox.Empty;
    foreach (var mesh in meshes)
      bb.Union(mesh.GetBoundingBox(false));
    if (meshes.Count == 0)
    {
      foreach (var line in wires)
        bb.Union(line.BoundingBox);
    }
    return bb.IsValid ? bb : BoundingBox.Unset;
  }
}

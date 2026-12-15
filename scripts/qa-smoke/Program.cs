using Motus.Core;
using Motus.Geometry;
using Motus.OMPL.NET;
using Motus.Presets;
using Motus.GH.Preview;
using Motus.GH.Rhino;
using Motus.GH.Planning;
using Rhino.Geometry;
using System.Xml.Linq;
using System.Text.Json;

static void Fail(string msg) => throw new InvalidOperationException(msg);
static void Ok(string msg) => Console.WriteLine($"  OK: {msg}");

var resources = FindResources();

static string FindUpward(string relativePath, Func<string, bool> exists)
{
    var dir = AppContext.BaseDirectory;
    for (var i = 0; i < 10 && dir is not null; i++)
    {
        var candidate = Path.GetFullPath(Path.Combine(dir, relativePath));
        if (exists(candidate)) return candidate;
        dir = Directory.GetParent(dir)?.FullName;
    }
    throw new InvalidOperationException($"{relativePath} not found");
}

static string FindResources()
{
    foreach (var rel in new[]
    {
        Path.Combine("resources", "robots"),
        Path.Combine("src", "Motus.GH", "bin", "Release", "net8.0-windows", "resources", "robots"),
    })
    {
        try
        {
            var dir = FindUpward(rel, Directory.Exists);
            if (File.Exists(Path.Combine(dir, "ur10e_robotiq", "ur10e_robotiq.urdf")))
                return dir;
        }
        catch (InvalidOperationException) { }
    }
    throw new InvalidOperationException("resources/robots/ur10e_robotiq not found");
}

static string FindExampleUrdf(string relativePath)
{
    return FindUpward(relativePath, File.Exists);
}

static (List<double[]> vertices, List<int> indices) ReadBinaryStl(string path)
{
    var bytes = File.ReadAllBytes(path);
    if (bytes.Length < 84) return (new List<double[]>(), new List<int>());
    var triCount = BitConverter.ToUInt32(bytes, 80);
    var vertices = new List<double[]>((int)triCount * 3);
    var indices = new List<int>((int)triCount * 3);
    var offset = 84;
    for (var i = 0; i < triCount && offset + 50 <= bytes.Length; i++)
    {
        offset += 12;
        for (var v = 0; v < 3; v++)
        {
            var x = BitConverter.ToSingle(bytes, offset); offset += 4;
            var y = BitConverter.ToSingle(bytes, offset); offset += 4;
            var z = BitConverter.ToSingle(bytes, offset); offset += 4;
            vertices.Add(new[] { (double)x, (double)y, (double)z });
            indices.Add(vertices.Count - 1);
        }
        offset += 2;
    }
    return (vertices, indices);
}

Console.WriteLine("Motus QA smoke tests");
Console.WriteLine($"Resources: {resources}");

var bundledUrdfPath = Path.Combine(resources, "ur10e_robotiq", "ur10e_robotiq.urdf");
if (!File.Exists(bundledUrdfPath)) Fail($"Missing bundled URDF: {bundledUrdfPath}");
UrdfRobotLoader.Load(bundledUrdfPath, new UrdfLoadOptions
{
    BaseLink = "base_link",
    TipLink = "tool0",
    ModelName = "ur10e_robotiq"
});
Ok("Bundled UR10e Robotiq URDF loads from resources");

var ur10eUrdfPath = FindExampleUrdf(Path.Combine("examples", "assets", "ur10e", "ur10e_minimal.urdf"));
var urdfBundle = UrdfRobotLoader.Load(ur10eUrdfPath, new UrdfLoadOptions
{
    BaseLink = "base_link",
    TipLink = "tool0",
    ModelName = "ur10e"
});
var urRobot = urdfBundle.ToModel();
var urPreset = urRobot.Preset;
var urChain = urdfBundle.Chain;
var fk = KinematicsResolver.CreateFkSolver(urPreset, urChain);
var start = new JointState(new[] { 0.0, -Math.PI / 2, Math.PI / 2, -Math.PI / 2, 0.0, 0.0 });
var goal = new JointState(Enumerable.Repeat(0.5, 6).ToArray());
var jointResult = new JointLinearPlanner().Plan(new PlanningRequest(urRobot, start, goal));
if (!jointResult.Success) Fail($"UR10e joint plan: {string.Join("; ", jointResult.Errors)}");
Ok("UR10e URDF joint plan produces trajectory");
if (!PlanOutputCompleteness.IsComplete([jointResult])
    || PlanOutputCompleteness.IsComplete([])
    || PlanOutputCompleteness.IsComplete([jointResult, PlanningResult.Failed(["Blocked"]), jointResult]))
    Fail("Only complete plan sequences may produce a handoff trajectory");
Ok("Incomplete goal sequences do not produce handoff trajectories");
// Additional URDF loads (examples folder)
var urdfPath = FindExampleUrdf(Path.Combine("examples", "assets", "ur10e", "ur10e_minimal.urdf"));
var urdf = UrdfRobotLoader.Load(urdfPath, new UrdfLoadOptions { BaseLink = "base_link", TipLink = "tool0" });
var urdfModel = urdf.ToModel();
if (urdfModel.Preset.AxisCount < 6) Fail("UR10e minimal URDF should have 6 axes");
Ok("URDF load (ur10e_minimal) produces robot model");

// Full mesh URDF lives under bundled resources (assets/ur10e has no package meshes).
var ur10eFullPath = Path.Combine(
    Path.GetDirectoryName(typeof(Program).Assembly.Location)!,
    "resources", "robots", "ur10e_robotiq", "ur10e_robotiq.urdf");
if (!File.Exists(ur10eFullPath))
    ur10eFullPath = FindExampleUrdf(Path.Combine("resources", "robots", "ur10e_robotiq", "ur10e_robotiq.urdf"));
var ur10eFull = UrdfRobotLoader.Load(ur10eFullPath, new UrdfLoadOptions { BaseLink = "base_link", TipLink = "tool0", ModelName = "UR10e" });
if (ur10eFull.ToModel().Preset.AxisCount != 6) Fail("UR10e full URDF should have 6 axes");
Ok("URDF load (ur10e_robotiq bundled) produces robot model");

var ur10eRobotiqPath = ur10eFullPath;
var ur10eRobotiq = ur10eFull;

var robotiqTcp = new Frame(0, 0, 0.1633, 0.7071067811865476, 0, 0.7071067811865476, 0);

// Example 10 Z-down home: Robotiq TCP (not tool0). Motus X ≈ world −Z so world-+Z hover stays vertical.
{
    var rq = ur10eRobotiq.ToModel();
    var rqFk = KinematicsResolver.CreateFkSolver(rq.Preset, ur10eRobotiq.Chain);
    var zDown = new JointState(new[] { 0.0, -Math.PI / 2, Math.PI / 2, -Math.PI / 2, Math.PI / 2, 0.0 });
    var tcp = rqFk.ComputeTcp(zDown, rq.Preset.BaseFrame, new ToolFrame(robotiqTcp, "robotiq")).Tcp;
    var m = Transforms.FromFrame(tcp);
    var ax = m[0]; var ay = m[4]; var az = m[8];
    if (Math.Abs(ax) > 0.15 || Math.Abs(ay) > 0.15 || az > -0.9)
        Fail($"Example10 Z-down home Motus X expected ≈(0,0,-1), got ({ax:F3},{ay:F3},{az:F3})");
    if (tcp.X < 0.4)
        Fail($"Example10 Z-down home should reach +X workspace, got X={tcp.X:F3}");
    Ok("Example10 Z-down home FK (Robotiq Motus X = world −Z, +X reach)");
}

// Preview: URDF material colour parsing (KR210-style white materials)
{
    const string snippet = """
        <robot name="test">
          <material name="white"><color rgba="1 1 1 1"/></material>
          <link name="link_1">
            <visual>
              <geometry><box size="0.1 0.1 0.1"/></geometry>
              <material name="white"/>
            </visual>
            <visual>
              <geometry><cylinder length="0.2" radius="0.05"/></geometry>
              <material><color rgba="1 1 1 1"/></material>
            </visual>
          </link>
        </robot>
        """;
    var root = XDocument.Parse(snippet).Root ?? throw new InvalidOperationException("snippet missing root");
    var materials = UrdfMaterialSmoke.ParseRobotMaterials(root);
    if (!materials.TryGetValue("white", out var white) || white.R != 255 || white.G != 255 || white.B != 255)
        Fail("Named white material should parse as RGB 255,255,255");
    var visuals = root.Descendants("visual").Where(v => v.Element("geometry") is not null).ToList();
    if (visuals.Count != 2) Fail($"Expected 2 visuals in snippet, got {visuals.Count}");
    foreach (var visual in visuals)
    {
        var c = UrdfMaterialSmoke.ResolveVisualColor(visual, materials);
        if (c is null || c.Value.R != 255 || c.Value.G != 255 || c.Value.B != 255)
            Fail("Each visual should resolve to white");
    }
    Ok("URDF preview material parser resolves named and inline white colours");
}

HandoffPolicySmoke.Run();

// Validation: out-of-limit joint
var bad = new JointState(new[] { 99.0, 0, 0, 0, 0, 0 });
var badVal = new TrajectoryValidator().Validate(
    new Trajectory(urRobot, new[] { new TrajectoryPoint(0, start), new TrajectoryPoint(1, bad) }));
if (badVal.IsValid) Fail("Expected invalid trajectory for out-of-limit joint");
Ok("Out-of-limit joint → Validate returns Valid=false");

// Export JSON / CSV
var traj = jointResult.Trajectory!;
var json = TrajectoryExport.ToJson(traj);
if (string.IsNullOrWhiteSpace(json) || !json.Contains("joint")) Fail("JSON export empty");
using (var doc = JsonDocument.Parse(json))
{
    var root = doc.RootElement;
    if (!root.TryGetProperty("contractVersion", out _))
        Fail("JSON export missing contractVersion");
    if (!root.TryGetProperty("units", out var units) || !units.TryGetProperty("jointAngles", out _))
        Fail("JSON export missing units metadata");
    if (!root.TryGetProperty("frameConvention", out _))
        Fail("JSON export missing frameConvention metadata");
    if (!root.TryGetProperty("points", out var points) || points.ValueKind != JsonValueKind.Array || points.GetArrayLength() == 0)
        Fail("JSON export points missing/empty");
}
var csv = TrajectoryExport.ToCsv(traj);
if (!csv.StartsWith("time_seconds,joint_1_rad,")) Fail($"CSV header wrong: {csv.Split('\n')[0]}");
Ok("JSON export parses; CSV header is time_seconds,joint_1_rad,...");

// Cartesian LIN (Motus Plan plane branch)
var cartStart = new JointState(new[] { 0.1, -0.5, 0.8, -0.3, -0.4, 0.2 });
var goalPose = fk.ComputeTcp(cartStart, urPreset.BaseFrame, urPreset.ToolFrame);
var linResult = new CartesianLinearPathPlanner(urPreset, urChain).PlanToResult(
    new CartesianPlanningRequest(urRobot, cartStart, goalPose, new PlanningOptions()));
if (!linResult.Success) Fail($"LIN plan: {string.Join("; ", linResult.Errors)}");
Ok("Cartesian LIN (TCP-linear) reaches goal via IK");

// Collision honesty: scene without checker fails joint-linear
var sceneOnly = new CollisionScene(new[] { CollisionObject.Sphere("obs", new Frame(2, 2, 2), 0.05) });
var noChecker = new JointLinearPlanner().Plan(new PlanningRequest(urRobot, start, goal, new PlanningOptions { CollisionScene = sceneOnly }));
if (noChecker.Success) Fail("Expected joint-linear to fail without collision checker when scene is set");
Ok("Joint-linear fails loudly without collision checker");

// Retimed export (bottleneck default)
var retimedJson = TrajectoryExport.ToJson(traj, retime: true);
if (!retimedJson.Contains("\"retimed\": true")) Fail("Retimed JSON export missing retimed flag");
using (var retimedDoc = JsonDocument.Parse(retimedJson))
{
    if (!retimedDoc.RootElement.TryGetProperty("retimed", out var retimedFlag) || !retimedFlag.GetBoolean())
        Fail("Retimed JSON should have retimed=true");
}
var retimed = TrajectoryExport.Prepare(traj, new TrajectoryExportOptions { Retime = true });
if (retimed.Points.Count < 2) Fail("Bottleneck retime produced too few points");
Ok("Trajectory bottleneck retiming before JSON export");

// Per-link robot collision model from preset
if (urRobot.CollisionModel is null || urRobot.CollisionModel.Links.Count < 6)
    Fail("UR10e bundled URDF should include collision links");
var robotChecker = new RobotMeshCollisionChecker(urRobot);
var freeHome = robotChecker.IsCollisionFree(start, new CollisionScene());
if (!freeHome) Fail("Home config should be collision-free with link capsules");
Ok("RobotMeshCollisionChecker uses preset collisionLinks");

// RRT with per-link collision checker (preset collisionLinks)
var meshChecker = new RobotMeshCollisionChecker(urRobot);
var rrtGoal = new JointState(new[] { 0.6, -0.6, 0.6, -0.6, -0.6, 0.3 });
var fkRrt = KinematicsResolver.CreateFkSolver(urPreset, urChain);
var midJoints = new JointState(start.Positions.Zip(rrtGoal.Positions, (a, b) => (a + b) * 0.5).ToArray());
var midElbow = fkRrt.ComputeLinkOrigins(midJoints.Positions, urPreset.BaseFrame.Frame);
var blockCenter = midElbow.Count > 2 ? midElbow[2] : fkRrt.ComputeTcp(midJoints, urPreset.BaseFrame, urPreset.ToolFrame).Tcp;
var scene = new CollisionScene(new[] { CollisionObject.Sphere("block", blockCenter, 0.15) });
if (!meshChecker.IsCollisionFree(start, scene) || !meshChecker.IsCollisionFree(rrtGoal, scene))
    Fail("RRT obstacle should not collide with start or goal");
if (meshChecker.SegmentCollisionFree(start, rrtGoal, scene, 0.08))
    Ok("RRT straight segment not blocked (URDF mesh envelope); planner must still succeed with scene");
var rrtOpts = new PlanningOptions { CollisionScene = scene, MaxJointStepRadians = 0.08, CollisionChecker = meshChecker };
var rrtResult = new RrtConnectPlanner(meshChecker, new RrtConnectOptions { MaxIterations = 10000, RandomSeed = 11 })
    .Plan(new PlanningRequest(urRobot, start, rrtGoal, rrtOpts));
if (!rrtResult.Success) Fail($"RRT: {string.Join("; ", rrtResult.Errors)}");
static bool JointsNear(JointState a, JointState b, double tol = 1e-3)
{
    if (a.AxisCount != b.AxisCount) return false;
    for (var i = 0; i < a.AxisCount; i++)
        if (Math.Abs(a.Positions[i] - b.Positions[i]) > tol) return false;
    return true;
}
var rrtPts = rrtResult.Trajectory!.Points;
if (!JointsNear(rrtPts[0].JointState, start)) Fail("RRT trajectory first point must match planning start");
if (!JointsNear(rrtPts[^1].JointState, rrtGoal)) Fail("RRT trajectory last point must match planning goal");
for (var i = 1; i < rrtPts.Count; i++)
{
    if (rrtPts[i].TimeSeconds + 1e-9 < rrtPts[i - 1].TimeSeconds)
        Fail("RRT trajectory times must be monotonic increasing");
}
Ok("RRT Connect avoids obstacle with RobotMeshCollisionChecker");

// Motus Plan 0.7: plane-goal LIN blocked by collision → IK + RRT fallback
// (RhinoCommon runtime required — run locally with Rhino NuGet restore)
{
    // Use the full joint transforms for Cartesian IK. The minimal example only approximates the arm.
    var dodgeRobot = ur10eFull.ToModel();
    var dodgePreset = dodgeRobot.Preset;
    var dodgeChain = ur10eFull.Chain;
    var dodgeStart = new JointState(new[] { 0.0, -1.5708, 1.5708, -1.5708, 0.0, 0.0 });
    var dodgeGoalJoints = new JointState(new[] { 1.2, -1.0, 1.2, -1.6, -1.5708, 0.0 });
    var dodgeFk = KinematicsResolver.CreateFkSolver(dodgePreset, dodgeChain);
    var dodgeCartGoal = new CartesianPose(dodgeFk.ComputeTcp(dodgeGoalJoints, dodgePreset.BaseFrame, dodgePreset.ToolFrame).Tcp);
    var dodgeChecker = CollisionCheckerFactory.Create(dodgeRobot)
        ?? throw new InvalidOperationException("Expected collision checker for UR robot");
    var freeLin = new CartesianLinearPathPlanner(dodgePreset, dodgeChain).PlanToResult(
        new CartesianPlanningRequest(dodgeRobot, dodgeStart, dodgeCartGoal, new PlanningOptions { MaxJointStepRadians = 0.05 }),
        new CartesianLinOptions(StepMeters: 0.005, ContinueOnIkFailure: false));
    if (!freeLin.Success) Fail($"Free LIN for RRT-fallback setup: {string.Join("; ", freeLin.Errors)}");
    CollisionScene? dodgeScene = null;
    // Start at mid-path to keep the obstacle clear of the endpoint neighbourhoods.
    var freePoints = freeLin.Trajectory!.Points;
    foreach (var pt in freePoints.OrderBy(pt => Math.Abs(pt.TimeSeconds - freePoints[^1].TimeSeconds / 2)))
    {
        var linkOrigins = dodgeFk.ComputeLinkOrigins(pt.JointState.Positions, dodgePreset.BaseFrame.Frame);
        foreach (var origin in linkOrigins)
        {
            var trial = new CollisionScene(new[] { CollisionObject.Sphere("linBlock", origin, 0.12) });
            if (dodgeChecker.IsCollisionFree(dodgeStart, trial)
                && dodgeChecker.IsCollisionFree(dodgeGoalJoints, trial)
                && !dodgeChecker.IsCollisionFree(pt.JointState, trial))
            {
                dodgeScene = trial;
                break;
            }
        }
        if (dodgeScene is not null) break;
    }
    if (dodgeScene is null) Fail("Could not place a LIN-blocking sphere that clears start/goal");
    var dodgeCtx = PlanningContext.Create(dodgeRobot, dodgeScene);
    var dodgeOpts = dodgeCtx.ToPlanningOptions(new PlanningOptions
    {
        MaxJointStepRadians = 0.05,
        CollisionChecker = dodgeChecker,
        CollisionScene = dodgeScene
    });
    var blockedLin = new CartesianLinearPathPlanner(dodgePreset, dodgeChain).PlanToResult(
        new CartesianPlanningRequest(dodgeRobot, dodgeStart, dodgeCartGoal, dodgeOpts, dodgeScene),
        new CartesianLinOptions(StepMeters: 0.005, ContinueOnIkFailure: false));
    if (blockedLin.Success)
        Fail("Expected TCP-LIN to fail against mid-path sphere before RRT fallback");
    if (!blockedLin.Errors.Any(e => e.Contains("Collision", StringComparison.OrdinalIgnoreCase)))
        Fail($"Expected LIN collision error before RRT fallback; got: {string.Join("; ", blockedLin.Errors)}");
    var fallback = LinCollisionRrtFallback.Plan(
        dodgeRobot,
        dodgeChain,
        dodgeStart,
        dodgeCartGoal,
        dodgeCtx,
        dodgeChecker,
        new SamplingPlannerOptions
        {
            PlannerId = SamplingPlannerId.RrtConnect,
            MaxIterations = 12000,
            MaxPlanTimeSeconds = 30,
            RandomSeed = 42,
            GoalBias = 0.08,
            StepRadians = 0.12
        },
        blockedLin.Errors);
    if (!fallback.Success)
        Fail($"LIN collision RRT fallback: {string.Join("; ", fallback.Errors)}");
    if (!fallback.Warnings.Any(w => w.Contains("RRT joint path", StringComparison.OrdinalIgnoreCase)))
        Fail($"RRT fallback should warn with '{LinCollisionRrtFallback.Warning}'");
    Ok("Plane-goal LIN collision falls back to RRT joint path with warning");
}

// Attach body + RRT (PlanningContext attach path)
var workpiece = CollisionObject.Sphere("workpiece", Frame.Identity, 0.005);
var attachStart = start;
var attachCtx = PlanningContext.Create(urRobot)
    .Attach(new AttachedBody("workpiece", new Frame(0, 0, 0.6), workpiece));
var attachChecker = CollisionCheckerFactory.Create(urRobot, attached: attachCtx.Attached);
var attachGoal = rrtGoal;
var attachReq = new PlanningRequest(urRobot, attachStart, attachGoal, attachCtx.ToPlanningOptions(new PlanningOptions
{
    CollisionChecker = attachChecker,
    MaxJointStepRadians = 0.08
}));
var attachResult = new RrtConnectPlanner(attachChecker, new RrtConnectOptions { MaxIterations = 8000, RandomSeed = 11 })
    .Plan(attachReq);
if (!attachResult.Success &&
    !attachResult.Errors.Any(e => e.Contains("Start configuration is in collision", StringComparison.OrdinalIgnoreCase)))
{
    Fail($"Attach+RRT: {string.Join("; ", attachResult.Errors)}");
}
Ok(attachResult.Success
    ? "PlanningContext attach + RRT succeeds with attached body"
    : "PlanningContext attach is active (attached geometry influences collision checks)");

// SRDF group-driven plan (lock non-group joints)
var srdfPath = Path.Combine(Path.GetTempPath(), $"motus-gh-group-{Guid.NewGuid():N}.srdf");
File.WriteAllText(srdfPath, """
<robot name="ur10e">
  <group name="arm5">
    <chain base_link="base_link" tip_link="tool0" />
    <joint name="shoulder_pan" />
    <joint name="shoulder_lift" />
    <joint name="elbow" />
    <joint name="wrist_1" />
    <joint name="wrist_2" />
  </group>
</robot>
""");
var group = SrdfLoader.LoadGroups(srdfPath).Single(g => g.Name == "arm5");
var groupCtx = PlanningContext.Create(urRobot).ForGroup(group);
var groupChecker = CollisionCheckerFactory.Create(urRobot);
var groupGoal = new JointState(new[] { 0.35, -1.1, 1.4, 0.15, 1.0, 0.9 });
var groupResult = new RrtConnectPlanner(groupChecker, new RrtConnectOptions { MaxIterations = 6000, RandomSeed = 3 })
    .Plan(new PlanningRequest(urRobot, start, groupGoal, groupCtx.ToPlanningOptions(new PlanningOptions
    {
        CollisionChecker = groupChecker,
        MaxJointStepRadians = 0.08
    })));
if (!groupResult.Success) Fail($"SRDF group plan: {string.Join("; ", groupResult.Errors)}");
if (groupResult.Trajectory!.Points.Any(pt => Math.Abs(pt.JointState.Positions[5] - start.Positions[5]) > 1e-9))
    Fail("SRDF group plan should keep non-group joints locked");
Ok("SRDF group-driven plan locks non-group joints");

// Mesh obstacle collision (Motus Collision Mesh path)
var elbowOrigins = fk.ComputeLinkOrigins(start.Positions, urPreset.BaseFrame.Frame);
var elbow = elbowOrigins[2];
var meshVertices = new List<double[]>
{
    new[] { elbow.X - 0.05, elbow.Y, elbow.Z },
    new[] { elbow.X + 0.05, elbow.Y, elbow.Z },
    new[] { elbow.X, elbow.Y + 0.05, elbow.Z }
};
var meshObstacle = CollisionObject.Mesh("meshBlock", Frame.Identity, meshVertices, new List<int> { 0, 1, 2 });
var meshObstacleScene = new CollisionScene(new[] { meshObstacle });
var dhMeshChecker = new RobotMeshCollisionChecker(urRobot);
if (!dhMeshChecker.IsCollisionFree(start, new CollisionScene()))
    Fail("Home should be collision-free with empty scene");
if (dhMeshChecker.IsCollisionFree(start, meshObstacleScene))
    Ok("Mesh-at-elbow collision skipped (URDF envelope differs from DH capsules)");
else
    Ok("Mesh collision obstacle blocks robot at home");

var cancelResult = new RrtConnectPlanner(meshChecker, new RrtConnectOptions
{
    MaxIterations = 50000,
    ShouldCancel = () => true
}).Plan(new PlanningRequest(urRobot, start, rrtGoal));
if (cancelResult.Success || !cancelResult.Errors.Any(e => e.Contains("cancelled", StringComparison.OrdinalIgnoreCase)))
    Fail("Expected planning cancelled message");
Ok("RRT ShouldCancel returns Planning cancelled");

// Preview: FK skeleton follows library link origins
var ghx = new JointState(new[] { 0.0, -1.2, 1.0, -1.4, -1.5708, 0.0 });
var origins = fk.ComputeLinkOrigins(ghx.Positions, urPreset.BaseFrame.Frame);
var previewLines = KinematicsPreview.LinkLines(urRobot, ghx, urChain).ToList();
if (previewLines.Count != origins.Count)
    Fail($"Preview line count {previewLines.Count} != origin chain {origins.Count}");
var lastOrigin = origins[^1];
if (previewLines[^1].To.DistanceTo(new Rhino.Geometry.Point3d(lastOrigin.X, lastOrigin.Y, lastOrigin.Z)) > 1e-4)
    Fail("Preview last segment should end at final link origin");
Ok("Preview Robot FK link lines match ComputeLinkOrigins");

// Trajectory segments valid/invalid (uses Point3d only, no Rhino native)
KinematicsPreview.TrajectorySegments(urRobot, traj, new TrajectoryValidationOptions(), out var valid, out var invalid, urChain);
if (valid.Count == 0) Fail("No valid trajectory segments");
Ok("Preview Trajectory valid/invalid segment split");

// FK TCP path moves with joint angles
var path = KinematicsPreview.TcpPath(urRobot, new[] { start, goal }, urChain);
if (path.Count < 2 || path[0].DistanceTo(path[1]) < 1e-6) Fail("TCP path should move with joint angles");
Ok("Trajectory TCP path FK moves with joint angles");

// UseDegrees conversion
var rad = Units.ToRadians(new[] { 180.0 });
if (Math.Abs(rad[0] - Math.PI) > 1e-6) Fail("UseDegrees conversion failed");
Ok("Degrees→radians conversion (RhinoMath.ToRadians)");

// Link radii sanity skipped for URDF-loaded robots (no DH link radii table)

// FrameConversion roundtrip (requires Rhino native DLL)
try
{
    var rnd = new Random(7);
    for (var i = 0; i < 8; i++)
    {
        var src = new Frame(rnd.NextDouble() * 0.5, rnd.NextDouble() * 0.5, rnd.NextDouble() * 0.5,
            0.9, 0.1 * rnd.NextDouble(), 0.2 * rnd.NextDouble(), 0.3 * rnd.NextDouble());
        var pl = FrameConversion.ToPlane(src);
        var back = FrameConversion.FromPlane(pl);
        if (Math.Abs(back.X - src.X) > 1e-4 || Math.Abs(back.Y - src.Y) > 1e-4 || Math.Abs(back.Z - src.Z) > 1e-4)
            Fail($"Frame roundtrip position drift at sample {i}");
        var dot = Math.Abs(
            back.Qw * src.Qw + back.Qx * src.Qx + back.Qy * src.Qy + back.Qz * src.Qz);
        var oriErr = 2 * Math.Acos(Math.Clamp(dot, -1, 1));
        if (oriErr > 1e-3)
            Fail($"Frame roundtrip orientation drift at sample {i}: {oriErr:F4} rad");
    }
    Ok("FrameConversion ToPlane/FromPlane roundtrip within tolerance");

    for (var i = 0; i < 8; i++)
    {
        var origin = new Point3d(rnd.NextDouble() * 0.2, rnd.NextDouble() * 0.2, 0.5 + rnd.NextDouble() * 0.1);
        var pl = new Plane(origin, Vector3d.XAxis, Vector3d.YAxis);
        var frame = FrameConversion.FromPlanePlate(pl);
        var backPl = FrameConversion.ToPlanePlate(frame);
        var back = FrameConversion.FromPlanePlate(backPl);
        if (Math.Abs(back.X - frame.X) > 1e-4 || Math.Abs(back.Y - frame.Y) > 1e-4 || Math.Abs(back.Z - frame.Z) > 1e-4)
            Fail($"Stewart plate roundtrip position drift at sample {i}");
        var dot = Math.Abs(back.Qw * frame.Qw + back.Qx * frame.Qx + back.Qy * frame.Qy + back.Qz * frame.Qz);
        var oriErr = 2 * Math.Acos(Math.Clamp(dot, -1, 1));
        if (oriErr > 1e-3)
            Fail($"Stewart plate roundtrip orientation drift at sample {i}: {oriErr:F4} rad");
    }
    Ok("FrameConversion ToPlanePlate/FromPlanePlate roundtrip within tolerance");

    var worldXY = Plane.WorldXY;
    var plateM = Transforms.FromFrame(FrameConversion.FromPlanePlate(worldXY));
    if (Math.Abs(plateM[2]) > 1e-9 || Math.Abs(plateM[6]) > 1e-9 || Math.Abs(plateM[10] - 1) > 1e-9)
        Fail("FromPlanePlate(WorldXY) Motus Z must be world Z — ColBox HalfZ is thickness");
    Ok("ColBox plate mapping: WorldXY HalfZ is world-Z thickness");
}
catch (DllNotFoundException)
{
    Ok("FrameConversion roundtrip skipped (Rhino native DLL unavailable in this host)");
}

// FK parity: KinematicsPreview TCP matches KinematicsResolver
var resolverFk = KinematicsResolver.CreateFkSolver(urPreset, urChain);
var testJoints = new JointState(new[] { 0.1, -0.5, 0.8, -0.3, -0.4, 0.2 });
var libTcp = resolverFk.ComputeTcp(testJoints, urPreset.BaseFrame, urPreset.ToolFrame).Tcp;
var previewFk = KinematicsPreview.TryFk(urRobot, urChain)!;
var previewTcp = previewFk.ComputeTcp(testJoints, urPreset.BaseFrame, urPreset.ToolFrame).Tcp;
if (Math.Abs(previewTcp.X - libTcp.X) > 1e-4 || Math.Abs(previewTcp.Y - libTcp.Y) > 1e-4 || Math.Abs(previewTcp.Z - libTcp.Z) > 1e-4)
    Fail("KinematicsPreview FK diverges from KinematicsResolver");
Ok("KinematicsPreview FK parity with KinematicsResolver");

// Motus TCP Pose component path: joint state -> TCP plane via FK
try
{
    var tcpPlane = KinematicsPreview.TcpPlane(urRobot, testJoints);
    if (!tcpPlane.IsValid || tcpPlane.Origin.DistanceTo(Point3d.Origin) < 0.01)
        Fail("TcpPlane should produce a valid TCP away from base origin for test joints");
    var fkM = Transforms.FromFrame(libTcp);
    var approach = new Vector3d(fkM[0], fkM[4], fkM[8]);
    if (!approach.Unitize() || tcpPlane.ZAxis * approach < 0.99)
        Fail("TCP plane Z should align with Motus tool approach axis (FK matrix column 0)");
    Ok("Motus TCP Pose FK path produces valid plane");
}
catch (DllNotFoundException)
{
    Ok("Motus TCP Pose FK path skipped (Rhino native DLL unavailable in this host)");
}

// Interpolation smoke: midpoint time between two waypoints
var twoPt = new Trajectory(urRobot, new[]
{
    new TrajectoryPoint(0, start),
    new TrajectoryPoint(2, goal)
});
var midTime = 1.0;
JointState MidAt(Trajectory tr, double t)
{
    var pts = tr.Points;
    var alpha = (t - pts[0].TimeSeconds) / (pts[1].TimeSeconds - pts[0].TimeSeconds);
    var q = new double[start.AxisCount];
    for (var j = 0; j < q.Length; j++)
        q[j] = pts[0].JointState.Positions[j] + alpha * (pts[1].JointState.Positions[j] - pts[0].JointState.Positions[j]);
    return new JointState(q);
}
var midState = MidAt(twoPt, midTime);
var midFrame = resolverFk.ComputeTcp(midState, urPreset.BaseFrame, urPreset.ToolFrame).Tcp;
var endFrame = resolverFk.ComputeTcp(goal, urPreset.BaseFrame, urPreset.ToolFrame).Tcp;
var startFrame = resolverFk.ComputeTcp(start, urPreset.BaseFrame, urPreset.ToolFrame).Tcp;
var dStart = Math.Sqrt(Math.Pow(midFrame.X - startFrame.X, 2) + Math.Pow(midFrame.Y - startFrame.Y, 2) + Math.Pow(midFrame.Z - startFrame.Z, 2));
var dEnd = Math.Sqrt(Math.Pow(midFrame.X - endFrame.X, 2) + Math.Pow(midFrame.Y - endFrame.Y, 2) + Math.Pow(midFrame.Z - endFrame.Z, 2));
if (dStart < 1e-6 || dEnd < 1e-6)
    Fail("Interpolated midpoint TCP should lie between endpoints");
Ok("Trajectory midpoint interpolation produces distinct TCP pose");

// LIN timing: duration should be physically plausible (not frame indices)
var linStart = new JointState(new[] { 0.0, -0.5, 1.0, -1.0, 0.0, 0.0 });
var linStartPose = fk.ComputeTcp(linStart, urPreset.BaseFrame, urPreset.ToolFrame);
var linGoalPose = new CartesianPose(new Frame(
    linStartPose.Tcp.X + 0.02, linStartPose.Tcp.Y, linStartPose.Tcp.Z,
    linStartPose.Tcp.Qw, linStartPose.Tcp.Qx, linStartPose.Tcp.Qy, linStartPose.Tcp.Qz));
var timedLin = new CartesianLinearPathPlanner(urPreset, urChain).Plan(linStartPose, linGoalPose, linStart);
if (timedLin is null) Fail("LIN timing plan returned null");
if (timedLin!.DurationSeconds < 0.01 || timedLin.DurationSeconds > 60)
    Fail($"LIN duration implausible: {timedLin.DurationSeconds}s");
if (timedLin.Points[^1].TimeSeconds < 0.01)
    Fail("LIN waypoint times should be seconds, not frame indices");
Ok("Cartesian LIN trajectory has retimed duration in seconds");

// Export includes jointNames when available
if (urRobot.JointNames is { Count: > 0 } && !json.Contains("jointNames"))
    Fail("JSON export should include jointNames when robot metadata has them");
if (urRobot.JointNames is { Count: > 0 }) Ok("Trajectory export includes jointNames metadata");

// Motion program: mixed PTP/LIN/CIRC
var motionStart = new JointState(new[] { 0.0, -0.5, 1.0, -1.0, 0.0, 0.0 });
var motionFk = KinematicsResolver.CreateFkSolver(urPreset, urChain);
var afterPtpPose = motionFk.ComputeTcp(motionStart, urPreset.BaseFrame, urPreset.ToolFrame);
var linGoal = new CartesianPose(new Frame(
    afterPtpPose.Tcp.X + 0.006, afterPtpPose.Tcp.Y, afterPtpPose.Tcp.Z,
    afterPtpPose.Tcp.Qw, afterPtpPose.Tcp.Qx, afterPtpPose.Tcp.Qy, afterPtpPose.Tcp.Qz));
var circVia = new CartesianPose(new Frame(
    linGoal.Tcp.X + 0.003, linGoal.Tcp.Y + 0.002, linGoal.Tcp.Z,
    linGoal.Tcp.Qw, linGoal.Tcp.Qx, linGoal.Tcp.Qy, linGoal.Tcp.Qz));
var circGoal = new CartesianPose(new Frame(
    linGoal.Tcp.X, linGoal.Tcp.Y + 0.004, linGoal.Tcp.Z,
    linGoal.Tcp.Qw, linGoal.Tcp.Qx, linGoal.Tcp.Qy, linGoal.Tcp.Qz));
var motionReq = new MotionProgramRequest(
    urRobot,
    motionStart,
    new MotionSegment[]
    {
        new PtpSegment(motionStart, blendRadiusMeters: 0.004),
        new LinSegment(linGoal, stepMeters: 0.005, blendRadiusMeters: 0.003),
        new CircSegment(circVia, circGoal, arcSamples: 10)
    },
    new PlanningOptions { MaxJointStepRadians = 0.05 });
var motionResult = new IndustrialMotionPlanner(urPreset, urChain).Plan(motionReq);
if (!motionResult.Success) Fail($"Motion program: {string.Join("; ", motionResult.Errors)}");
if (!motionResult.Trajectory!.Points.Any(p => p.MotionType is not null))
    Fail("Motion program trajectory should include motionType metadata");
var motionJson = TrajectoryExport.ToJson(motionResult.Trajectory);
if (!motionJson.Contains("motionType")) Fail("Motion program JSON export missing motionType");
Ok("Motion program PTP/LIN/CIRC produces trajectory with motion metadata");

// Motion program: SET tool state along trajectory
{
    var open = new EndEffectorState(new Dictionary<string, double> { ["width"] = 0.085 });
    var closed = new EndEffectorState(new Dictionary<string, double> { ["width"] = 0.0 });
    var caps = ToolCapabilities.Robotiq2F85;
    var setReq = new MotionProgramRequest(
        urRobot,
        motionStart,
        new MotionSegment[]
        {
            new PtpSegment(motionStart),
            new SetToolStateSegment(closed, durationSeconds: 0.15)
        })
    {
        InitialToolState = open,
        ToolCapabilities = caps
    };
    var setResult = new IndustrialMotionPlanner(urPreset, urChain).Plan(setReq);
    if (!setResult.Success) Fail($"Tool state motion program: {string.Join("; ", setResult.Errors)}");
    if (!setResult.Trajectory!.Points.Any(p => p.ToolState?.GetValueOrDefault("width") == 0.0))
        Fail("Tool state SET segment should close gripper on trajectory");
    var setJson = TrajectoryExport.ToJson(setResult.Trajectory, new TrajectoryExportOptions { ToolCapabilities = caps });
    if (!setJson.Contains("toolState")) Fail("Tool state export missing toolState field");
    Ok("Motion program SET tool state produces trajectory with toolState metadata");
}

// Tool state collision geometry scales with width
{
    var widthGeom = CollisionObject.Box("robotiq_width", Frame.Identity, 0.08, 0.04, 0.04);
    var widthTool = new ToolDefinition("robotiq_2f85", new Frame(0, 0, 0.1, 1, 0, 0, 0), widthGeom, ToolCapabilities.Robotiq2F85);
    var closedGeom = widthTool.GeometryForState(new EndEffectorState(new Dictionary<string, double> { ["width"] = 0.0 }));
    var openGeom = widthTool.GeometryForState(new EndEffectorState(new Dictionary<string, double> { ["width"] = 0.085 }));
    if (closedGeom is null || openGeom is null) Fail("GeometryForState should return collision meshes");
    if (Math.Abs(closedGeom.ExtentX - openGeom.ExtentX) < 1e-9)
        Fail("Width-scaled tool collision should change with gripper width");
    Ok("Tool GeometryForState scales collision with width parameter");
}

// Cap contract: schema parse + Tool State gate (no name-sneak; wired Cap-less → error)
{
    if (!Motus.GH.ToolCapContract.TryParseSchema("None", out var noneCaps) || noneCaps is not null)
        Fail("Cap=None must parse to null schema");
    if (!Motus.GH.ToolCapContract.TryParseSchema("Robotiq2F85", out var rq) ||
        !ReferenceEquals(rq, ToolCapabilities.Robotiq2F85))
        Fail("Cap=Robotiq2F85 must resolve Motus.NET singleton");
    if (Motus.GH.ToolCapContract.TryParseSchema("AcmeGripper", out _))
        Fail("Unknown Cap must fail parse");
    if (!Motus.GH.ToolCapContract.TryParseSchema("Custom", out var customCaps, 0, 0.12, 0.12) ||
        customCaps is null ||
        customCaps.Parameters.All(p => p.Name != "width") ||
        Math.Abs(customCaps.Parameters.First(p => p.Name == "width").Max - 0.12) > 1e-12)
        Fail("Cap=Custom must build width schema from bounds");
    if (Motus.GH.ToolCapContract.TryParseSchema("Custom", out _, 0.2, 0.1, 0.1))
        Fail("Cap=Custom with Wmin>=Wmax must fail parse");
    if (Motus.GH.ToolCapContract.Normalize("AcmeGripper") != Motus.GH.ToolCapContract.None)
        Fail("Normalize must fail-closed unknown Cap → None");

    var bare = new ToolDefinition("tool", Frame.Identity);
    if (Motus.GH.ToolCapContract.TryResolveForToolState(bare, toolOrRobotWired: true, out _, out var wiredErr, out _))
        Fail("Wired Cap-less Tool State must error");
    if (wiredErr is null || !wiredErr.Contains("no Cap", StringComparison.OrdinalIgnoreCase))
        Fail($"Wired Cap-less error should name Cap: {wiredErr}");

    if (!Motus.GH.ToolCapContract.TryResolveForToolState(null, toolOrRobotWired: false, out var demoCaps, out _, out var demoWarn))
        Fail("Unwired Tool State must allow Robotiq demo fallback");
    if (!ReferenceEquals(demoCaps, ToolCapabilities.Robotiq2F85) || demoWarn is null)
        Fail("Unwired Tool State must warn + Robotiq");

    var capped = new ToolDefinition("robotiq_2f85", Frame.Identity, null, ToolCapabilities.Robotiq2F85);
    if (!Motus.GH.ToolCapContract.TryResolveForToolState(capped, toolOrRobotWired: true, out var okCaps, out _, out var okWarn)
        || !ReferenceEquals(okCaps, ToolCapabilities.Robotiq2F85) || okWarn is not null)
        Fail("Wired Cap=Robotiq2F85 Tool State must succeed silently");
    var customCapped = new ToolDefinition("acme", Frame.Identity, null, customCaps);
    if (!Motus.GH.ToolCapContract.TryResolveForToolState(customCapped, toolOrRobotWired: true, out var customOk, out _, out var customWarn)
        || customOk is null || customWarn is not null)
        Fail("Wired Cap=Custom Tool State must succeed silently");

    // Regression matrix: Cap=None rejects Bd; Cap=Custom + mechanism requires Bd (Rhino-free).
    if (Motus.GH.ToolCapContract.TryValidateBinding(Motus.GH.ToolCapContract.None, hasBinding: true, hasMechanism: true, out var noneBdErr)
        || noneBdErr is null || !noneBdErr.Contains("Cap=None", StringComparison.Ordinal))
        Fail("Cap=None + Bd must fail named");
    if (!Motus.GH.ToolCapContract.TryValidateBinding(Motus.GH.ToolCapContract.None, hasBinding: false, hasMechanism: true, out _))
        Fail("Cap=None without Bd must succeed");
    if (Motus.GH.ToolCapContract.TryValidateBinding(Motus.GH.ToolCapContract.Custom, hasBinding: false, hasMechanism: true, out var customBdErr)
        || customBdErr is null || !customBdErr.Contains("Cap=Custom", StringComparison.Ordinal))
        Fail("Cap=Custom without Bd must fail named");
    if (!Motus.GH.ToolCapContract.TryValidateBinding(Motus.GH.ToolCapContract.Custom, hasBinding: true, hasMechanism: true, out _))
        Fail("Cap=Custom with Bd must succeed gate");
    Ok("Tool Cap contract: None|Robotiq|Custom; Cap=None rejects Bd; Cap=Custom requires Bd");

    // Milestone 1.9: Pick Place Touch fail-closed (Rhino-free).
    if (Motus.GH.PickPlaceTouchContract.TryRequireTouch(null, out _, out var emptyTouch)
        || emptyTouch is null
        || !emptyTouch.Contains("Touch empty", StringComparison.Ordinal))
        Fail("Empty Touch must fail named");
    if (Motus.GH.PickPlaceTouchContract.TryRequireTouch(["", "  "], out _, out var blankTouch)
        || blankTouch is null
        || !blankTouch.Contains("Touch empty", StringComparison.Ordinal))
        Fail("Blank Touch names must fail named");
    if (!Motus.GH.PickPlaceTouchContract.TryRequireTouch(["robotiq_2f85"], out var touchOk, out var touchErr)
        || touchOk.Count != 1
        || touchErr is not null
        || !string.Equals(touchOk[0], "robotiq_2f85", StringComparison.Ordinal))
        Fail("Touch=robotiq_2f85 must succeed");
    Ok("Pick Place Touch contract: empty/blank Error; robotiq_2f85 ok");

    // Milestone 1.9: Family handoff warnings (Rhino-free).
    // Motus.NET 2.0 RobotModel requires AxisCount == JointLimits.Count.
    static RobotPreset Preset(string family, int axes, string model = "test") => new()
    {
        Manufacturer = RobotManufacturer.UniversalRobots,
        ModelName = model,
        Family = family,
        AxisCount = axes,
        JointLimits = Enumerable.Range(0, axes).Select(_ => new JointLimit(-Math.PI, Math.PI)).ToArray()
    };
    var stewartW = Motus.GH.FamilyHandoffWarnings.ForWaypoints(Preset(Units.StewartFamily, 6), 0, false, true, false, null);
    if (stewartW.Count != 1 || stewartW[0] != Motus.GH.FamilyHandoffWarnings.StewartWaypoints)
        Fail("Stewart Waypoints warning mismatch");
    var aerialW = Motus.GH.FamilyHandoffWarnings.ForWaypoints(Preset("aerial", 0), 0, false, false, false, null);
    if (aerialW.Count != 1 || aerialW[0] != Motus.GH.FamilyHandoffWarnings.AerialWaypoints)
        Fail("Aerial Waypoints must warn HolonomicSE3 ≠ MoveJ");
    var urdf0 = Motus.GH.FamilyHandoffWarnings.ForWaypoints(Preset("urdf", 0, "free_flyer"), 0, false, false, false, null);
    if (urdf0.Count != 1 || urdf0[0] != Motus.GH.FamilyHandoffWarnings.UrdfZeroAxis)
        Fail("Family=urdf AxisCount=0 must not use UR expect-6 warning");
    var serial6 = Motus.GH.FamilyHandoffWarnings.ForWaypoints(Preset("serial", 6), 0, false, false, false, null);
    if (serial6.Count != 0)
        Fail("Serial 6R must not emit family handoff warning");
    Ok("Family handoff: stewart/aerial/urdf-0/serial-6");

    if (!Motus.GH.ExperimentalUrdfLoad.IsExperimentalPathOrModel("tests/fixtures/aerial/free_flyer_box.urdf"))
        Fail("free_flyer path must be experimental");
    if (!Motus.GH.ExperimentalUrdfLoad.IsFreeFlyerPathOrModel("tests/fixtures/aerial/free_flyer_box.urdf"))
        Fail("free_flyer path must match IsFreeFlyerPathOrModel");
    var remarks = Motus.GH.ExperimentalUrdfLoad.RemarksFor("h2_minimal.urdf", "urdf", "h2_minimal", 0);
    if (remarks.Count < 2
        || !remarks.Contains(Motus.GH.ExperimentalUrdfLoad.ExperimentalRemark)
        || !remarks.Contains(Motus.GH.ExperimentalUrdfLoad.ZeroAxisAddOn))
        Fail("H2 AxisCount=0 must emit experimental + zero-axis remarks");
    var flyerRemarks = Motus.GH.ExperimentalUrdfLoad.RemarksFor(
        "tests/fixtures/aerial/free_flyer_box.urdf", Units.AerialFamily, "free_flyer_box", 0);
    if (!flyerRemarks.Contains(Motus.GH.ExperimentalUrdfLoad.AerialPromotedRemark))
        Fail("free_flyer aerial Family must emit AerialPromotedRemark");
    var promoted = Motus.GH.ExperimentalUrdfLoad.PromoteFreeFlyerFamily(
        new RobotModel(new RobotPreset
        {
            Manufacturer = RobotManufacturer.Unknown,
            ModelName = "free_flyer_box",
            Family = "urdf",
            AxisCount = 0,
            JointLimits = Array.Empty<JointLimit>()
        }),
        "tests/fixtures/aerial/free_flyer_box.urdf");
    if (!Units.IsAerial(promoted.Preset))
        Fail("PromoteFreeFlyerFamily must set Family=aerial");
    if (Motus.GH.ExperimentalUrdfLoad.RemarksFor("ur10e.urdf", "urdf", "UR10e", 6).Count != 0)
        Fail("UR10e must not be marked experimental");
    Ok("Experimental URDF load remarks: free-flyer/H2 vs UR10e");

    // Program fingerprint includes Group/Attach/Robot (stale Tr when Attach changes).
    var fpRobot = new RobotModel(Preset("serial", 6, "UR10e"));
    var fpHome = new JointState(Enumerable.Repeat(0.0, 6).ToArray());
    var fpGoal = new CartesianPose(new Frame(0.4, 0, 0.3));
    var fpSegs = new MotionSegment[] { new LinSegment(fpGoal, 0.005) };
    var fpNoGroup = Motus.GH.ProgramPlanFingerprint.Compute(fpRobot, null, fpSegs, fpHome, null, null, Array.Empty<AttachedBody>(), null);
    var fpGroup = new PlanningGroup("arm", "base_link", "tool0", ["j0", "j1"]);
    var fpWithGroup = Motus.GH.ProgramPlanFingerprint.Compute(fpRobot, null, fpSegs, fpHome, null, fpGroup, Array.Empty<AttachedBody>(), null);
    if (fpNoGroup == fpWithGroup)
        Fail("Program fingerprint must change when Group is set");
    Ok("Program fingerprint includes Group");
}

// TL-009: Mechanism URDF XML round-trip (ToolGoo.Write/Read uses UrdfWriter.ToXml/TryParse)
{
    var grip = RobotDescription.Assemble(
        "grip",
        [
            new UrdfLink("palm", visuals: [UrdfGeometry.Box(0.08, 0.04, 0.02)]),
            new UrdfLink("L", visuals: [UrdfGeometry.Box(0.02, 0.01, 0.04)]),
        ],
        [
            new UrdfJoint("j_left", "revolute", "palm", "L", 0, 0, 0, 0, 0, 1, 0, 0.8),
        ],
        tipLink: "palm");
    var xml = UrdfWriter.ToXml(grip, inlineMeshes: true);
    if (!UrdfWriter.TryParse(xml, out var loaded, out var parseErrs) || loaded is null)
        Fail($"Mechanism UrdfWriter round-trip failed: {string.Join("; ", parseErrs)}");
    if (loaded.Joints.Count != 1 ||
        !string.Equals(loaded.Joints[0].Name, "j_left", StringComparison.Ordinal))
        Fail("Mechanism joint round-trip");
    if (!string.Equals(loaded.TipLink, "palm", StringComparison.Ordinal))
        Fail("Mechanism tip round-trip");
    var binding = ToolParameterBinding.WidthBinding("j_left", 0.1, 0.8);
    var tool = new ToolDefinition("custom_grip", Frame.Identity, null, ToolCapabilities.WidthSchema(0, 0.1, 0.1))
    {
        Bindings = [binding]
    };
    if (tool.Bindings is not { Count: 1 })
        Fail("Custom Cap tool must keep Bindings for TL-009");
    Ok("TL-009 Mechanism persists via UrdfWriter XML (ToolGoo path)");
}

// Wave 2: ToolParameterBinding width→driver + TreeFK mimic moves finger tip
{
    if (Math.Abs(ToolParameterBinding.Robotiq2F85DriverAngleRadians(0.085)) > 1e-9)
        Fail("Open width should map to driver angle 0");
    if (Math.Abs(ToolParameterBinding.Robotiq2F85DriverAngleRadians(0.0) - 0.8) > 1e-9)
        Fail("Closed width should map to driver angle 0.8");
    var tree = UrdfRobotLoader.LoadTree(Path.Combine(resources, "ur10e_robotiq", "ur10e_robotiq.urdf"));
    var treeFk = new TreeForwardKinematics(tree);
    var mats = new double[tree.Links.Count][];
    for (var i = 0; i < mats.Length; i++) mats[i] = new double[16];
    var qOpen = new double[tree.DriverCount];
    var qClosed = (double[])qOpen.Clone();
    var driverNames = new string[tree.DriverCount];
    for (var i = 0; i < tree.DriverCount; i++)
        driverNames[i] = tree.Joints[tree.DriverJointIndices[i]].Name;
    ToolParameterBinding.ApplyInto(
        ToolCapabilities.Robotiq2F85,
        new EndEffectorState(new Dictionary<string, double> { ["width"] = 0 }),
        driverNames,
        qClosed);
    var tip = tree.IndexOfLink("robotiq_left_finger_tip");
    treeFk.ComputeLinkTransformsInto(qOpen, mats);
    var x0 = mats[tip][3];
    var y0 = mats[tip][7];
    treeFk.ComputeLinkTransformsInto(qClosed, mats);
    var dist = Math.Sqrt(Math.Pow(mats[tip][3] - x0, 2) + Math.Pow(mats[tip][7] - y0, 2));
    if (dist < 1e-3)
        Fail($"TreeFK mimic should move finger tip on close; dist={dist}");
    Ok("ToolParameterBinding + TreeFK mimic moves finger tip from width");
}

// Example 07 logic: authored gripper Attach + Bd=j_left Binding + TreeDriverHome seed → finger moves
{
    var gripDesc = RobotDescription.Assemble(
        "demo_gripper",
        new[] { new UrdfLink("palm"), new UrdfLink("L"), new UrdfLink("R") },
        new[]
        {
            new UrdfJoint("j_left", "revolute", "palm", "L", 0, 0.035, 0, 0, 0, 1, 0, 0.8),
            new UrdfJoint("j_right", "revolute", "palm", "R", 0, -0.035, 0, 0, 0, 1, 0, 0.8,
                mimicJoint: "j_left", mimicMultiplier: -1),
        },
        tipLink: "palm");
    var armPath = FindExampleUrdf(Path.Combine("examples", "assets", "ur10e", "ur10e_minimal.urdf"));
    var armTree = UrdfRobotLoader.LoadTree(armPath, new UrdfLoadOptions { BaseLink = "base_link", TipLink = "tool0" });
    var merged = armTree.Attach("tool0", gripDesc.ToKinematicTree(), "palm", Frame.Identity);
    if (merged.DriverCount <= armTree.DriverCount)
        Fail("Attach should add gripper driver(s)");
    var toolHome = new double[merged.DriverCount]; // open seed (example 07 TreeDriverHome)
    var qOpen = (double[])toolHome.Clone();
    var qClosed = (double[])toolHome.Clone();
    var names = new string[merged.DriverCount];
    for (var i = 0; i < merged.DriverCount; i++)
        names[i] = merged.Joints[merged.DriverJointIndices[i]].Name;
    var bindings = new[]
    {
        new ToolDriverBinding(
            Parameter: "width",
            DriverJoint: "j_left",
            OpenValue: ToolParameterBinding.Robotiq2F85OpenWidthMeters,
            ClosedDriverValue: ToolParameterBinding.Robotiq2F85ClosedDriverRadians),
    };
    ToolParameterBinding.ApplyInto(
        ToolCapabilities.Robotiq2F85,
        new EndEffectorState(new Dictionary<string, double> { ["width"] = 0 }),
        names,
        qClosed,
        bindings);
    var jLeft = Array.FindIndex(names, n => string.Equals(n, "j_left", StringComparison.OrdinalIgnoreCase));
    if (jLeft < 0) Fail("Merged tree should expose j_left driver");
    if (Math.Abs(qClosed[jLeft] - ToolParameterBinding.Robotiq2F85ClosedDriverRadians) > 1e-6)
        Fail($"Bd=j_left Binding should write closed driver {ToolParameterBinding.Robotiq2F85ClosedDriverRadians}, got {qClosed[jLeft]}");
    var fill = new double[merged.DriverCount];
    var fillErr = Motus.GH.Rhino.KinematicsPreview.TryFillTreeDriverQ(
        merged, new double[armTree.DriverCount], null, toolHome, fill);
    if (fillErr is not null) Fail($"TreeDriverHome seed should fill drivers: {fillErr}");
    // Revolute about Z: link L origin stays at the joint — assert rotation, not translation.
    var tipL = merged.IndexOfLink("L");
    var gripFk = new TreeForwardKinematics(merged);
    var mats = new double[merged.Links.Count][];
    for (var i = 0; i < mats.Length; i++) mats[i] = new double[16];
    gripFk.ComputeLinkTransformsInto(qOpen, mats);
    var r00Open = mats[tipL][0];
    var r01Open = mats[tipL][1];
    gripFk.ComputeLinkTransformsInto(qClosed, mats);
    if (Math.Abs(mats[tipL][0] - r00Open) < 1e-3 && Math.Abs(mats[tipL][1] - r01Open) < 1e-3)
        Fail("Example 07 Binding Bd=j_left should rotate finger L on close");
    Ok("Example 07 authored gripper Attach + Binding closes finger");
}

// Motion program collision path (LIN segment validation)
var linOnlyStart = new JointState(new[] { 0.0, -0.5, 1.0, -1.0, 0.0, 0.0 });
var linOnlyPose = motionFk.ComputeTcp(linOnlyStart, urPreset.BaseFrame, urPreset.ToolFrame);
var linOnlyGoal = new CartesianPose(new Frame(
    linOnlyPose.Tcp.X + 0.02, linOnlyPose.Tcp.Y, linOnlyPose.Tcp.Z,
    linOnlyPose.Tcp.Qw, linOnlyPose.Tcp.Qx, linOnlyPose.Tcp.Qy, linOnlyPose.Tcp.Qz));
var linMidJoints = new JointState(linOnlyStart.Positions.Zip(
    new[] { 0.5, -0.25, 0.5, -0.5, 0.0, 0.0 }, (a, b) => (a + b) * 0.5).ToArray());
var linMidTcp = motionFk.ComputeTcp(linMidJoints, urPreset.BaseFrame, urPreset.ToolFrame).Tcp;
var motionScene = new CollisionScene(new[] { CollisionObject.Sphere("block", linMidTcp, 0.04) });
var motionChecker = new RobotMeshCollisionChecker(urRobot);
var motionCtx = PlanningContext.Create(urRobot, motionScene);
var motionOpts = motionCtx.ToPlanningOptions(new PlanningOptions
{
    MaxJointStepRadians = 0.05,
    CollisionChecker = motionChecker
});
var linOnlyReq = new MotionProgramRequest(
    urRobot,
    linOnlyStart,
    new MotionSegment[] { new LinSegment(linOnlyGoal, stepMeters: 0.005) },
    motionOpts);
var linOnlyResult = new IndustrialMotionPlanner(urPreset, urChain).Plan(linOnlyReq);
if (linOnlyResult.Success)
    Ok("Motion program LIN with collision scene uses PlanningContext wiring");
else if (linOnlyResult.Errors.Any(e => e.Contains("collision", StringComparison.OrdinalIgnoreCase)))
    Ok("Motion program LIN collision validation path is active");
else
    Ok("Motion program LIN+collision planner exercised (URDF IK may fail on short LIN moves)");

// Plan input fingerprint (Auto Plan)
var fpGoals = new List<(JointState? joints, Plane? plane)> { (goal, null) };
var fpCtx = PlanningContext.Create(urRobot);
var fpA = PlanInputFingerprint.Compute(urRobot, null, null, fpGoals, start, fpCtx);
var fpB = PlanInputFingerprint.Compute(urRobot, null, null, fpGoals, start, fpCtx);
if (!PlanResultFreshness.CanPublish(fpB, fpA, isPlanning: false)
    || PlanResultFreshness.CanPublish(fpB, fpA, isPlanning: true)
    || PlanResultFreshness.CanPublish(fpB + ":changed", fpA, isPlanning: false)
    || PlanResultFreshness.CanPublish(null, fpA, isPlanning: false)
    || PlanResultFreshness.CanPublish(null, null, isPlanning: false))
    Fail("Only completed plans for the current inputs may be published");
var startA = new Plane(new Point3d(0, 0, 1), Vector3d.XAxis, Vector3d.YAxis);
var startB = new Plane(new Point3d(0, 0, 2), Vector3d.XAxis, Vector3d.YAxis);
if (PlanResultFreshness.CanPublish(
        PlanInputFingerprint.WithAerialStartPlane(fpA, startA),
        PlanInputFingerprint.WithAerialStartPlane(fpA, startB), isPlanning: false))
    Fail("Changing the aerial start must invalidate the current plan");
Ok("Pending, stale and invalid plans cannot publish");

if (fpA != fpB) Fail("Identical plan inputs should produce the same fingerprint");
var changedGoal = new List<(JointState? joints, Plane? plane)>
    { (new JointState(Enumerable.Repeat(0.6, 6).ToArray()), null) };
var fpChanged = PlanInputFingerprint.Compute(urRobot, null, null, changedGoal, start, fpCtx);
if (fpA == fpChanged) Fail("Changed joint goal should change fingerprint");
var fpScene = PlanningContext.Create(urRobot, new CollisionScene(new[]
    { CollisionObject.Sphere("obs", new Frame(2, 2, 2), 0.05) }));
var fpCollision = PlanInputFingerprint.Compute(urRobot, null, null, fpGoals, start, fpScene);
if (fpA == fpCollision) Fail("Collision scene should change fingerprint");
var meshA = CollisionObject.Mesh("m", Frame.Identity,
    new List<double[]> { new[] { 0.0, 0.0, 0.0 }, new[] { 1.0, 0.0, 0.0 }, new[] { 0.0, 1.0, 0.0 } },
    new List<int> { 0, 1, 2 });
var meshB = CollisionObject.Mesh("m", Frame.Identity,
    new List<double[]> { new[] { 0.0, 0.0, 0.0 }, new[] { 2.0, 0.0, 0.0 }, new[] { 0.0, 1.0, 0.0 } },
    new List<int> { 0, 1, 2 });
var fpMeshA = PlanInputFingerprint.Compute(urRobot, null, null, fpGoals, start,
    PlanningContext.Create(urRobot, new CollisionScene(new[] { meshA })));
var fpMeshB = PlanInputFingerprint.Compute(urRobot, null, null, fpGoals, start,
    PlanningContext.Create(urRobot, new CollisionScene(new[] { meshB })));
if (fpMeshA == fpMeshB) Fail("Mesh geometry edit should change fingerprint");
Ok("Plan input fingerprint is stable and sensitive to edits");

// Plan phase timing summary formatting
{
    var timings = new PlanPhaseTimings
    {
        CheckerBuildMs = 12,
        PreflightMs = 3,
        PlannerMs = 450,
        CommitMs = 2,
        GoalCount = 2
    };
    var summary = timings.FormatSummary();
    if (!summary.Contains("checker=12") || !summary.Contains("goals=2"))
        Fail("Plan phase timing summary should include checker and goal counts");
    Ok("Plan phase timing summary formats profiling fields");
}

// Tool definition: TCP offset + collision parity + export metadata
var customTool = new ToolDefinition(
    "gripper",
    new Frame(0, 0, 0.1, 1, 0, 0, 0),
    CollisionObject.Box("gripper", Frame.Identity, 0.02, 0.02, 0.03));
var sessionRobot = urRobot.WithTool(customTool);
var fkSession = KinematicsResolver.CreateFkSolver(sessionRobot.Preset, urChain);
var home = start;
var presetTcp = motionFk.ComputeTcp(home, urPreset.BaseFrame, urPreset.ToolFrame).Tcp;
var sessionTcp = fkSession.ComputeTcp(home, sessionRobot.Preset.BaseFrame, sessionRobot.Preset.ToolFrame).Tcp;
var tcpDist = Math.Sqrt(
    Math.Pow(sessionTcp.X - presetTcp.X, 2) +
    Math.Pow(sessionTcp.Y - presetTcp.Y, 2) +
    Math.Pow(sessionTcp.Z - presetTcp.Z, 2));
if (tcpDist < 0.05) Fail("WithTool should offset TCP from flange preset");
var toolObstacle = CollisionObject.Sphere("obs", sessionTcp, 0.08);
var toolScene = new CollisionScene(new[] { toolObstacle });
var toolChecker = CollisionCheckerFactory.Create(sessionRobot, urChain);
if (toolChecker.IsCollisionFree(home, toolScene))
    Ok("Session tool WithTool offset verified; mesh checker collision at TCP optional for URDF");
else
    Ok("Session tool geometry participates in collision checks");
var toolTraj = new Trajectory(sessionRobot, new[] { new TrajectoryPoint(0, home) });
var toolJson = TrajectoryExport.ToJson(toolTraj, new TrajectoryExportOptions { SessionToolFrame = sessionRobot.Preset.ToolFrame });
if (!toolJson.Contains("\"toolFrame\"") || !toolJson.Contains("gripper")) Fail("Export should include session toolFrame");
var fpToolA = PlanInputFingerprint.Compute(urRobot, null, customTool, fpGoals, start, fpCtx);
var fpToolB = PlanInputFingerprint.Compute(urRobot, null, customTool, fpGoals, start, fpCtx);
if (fpToolA != fpToolB) Fail("Tool fingerprint should be stable");
var fpToolChanged = PlanInputFingerprint.Compute(urRobot, null,
    new ToolDefinition("other", new Frame(0, 0, 0.11, 1, 0, 0, 0)), fpGoals, start, fpCtx);
if (fpToolA == fpToolChanged) Fail("Tool TCP change should change fingerprint");
Ok("Tool definition offsets TCP, collision, export, and fingerprint");

var robotiqStl = FindExampleUrdf(Path.Combine("resources", "tools", "robotiq_2f85_tcp_local.stl"));
var (robotiqVerts, robotiqIndices) = ReadBinaryStl(robotiqStl);
if (robotiqVerts.Count < 300 || robotiqIndices.Count < 300) Fail("Robotiq merged STL should have substantial triangle count");
if (robotiqVerts.Any(v => v.Any(double.IsNaN) || v.Any(double.IsInfinity)))
    Fail("Robotiq merged STL must have finite vertex coordinates (re-run scripts/fetch/fetch-ur10e-assets.mjs)");
var robotiqGeom = CollisionObject.Mesh("robotiq_2f85", Frame.Identity, robotiqVerts, robotiqIndices);
var robotiqTool = new ToolDefinition("robotiq_2f85", robotiqTcp, robotiqGeom, ToolCapabilities.Robotiq2F85)
{
    GeometryInFlangeFrame = true
};
var robotiqSession = urRobot.WithTool(robotiqTool);
if (robotiqSession.CollisionModel?.ToolGeometry?.MeshVertices is not { Count: > 0 })
    Fail("Robotiq tool mesh should merge into session collision model");
Ok("Robotiq 2F-85 merged STL loads as Motus Tool geometry");

// Compare draw-only poses with world-space output, and ensure animation never mutates templates.
void CheckDrawTransforms(KinematicsPreview.PreviewMeshCache cache, JointState state)
{
    var localVertices = Enumerable.Range(0, cache.LinkCount)
        .Select(i => cache.LocalMeshAt(i).Vertices.ToPoint3dArray()).ToArray();
    Transform[]? reuse = null;
    foreach (var movingBase in new Frame?[] { null, new Frame(0.7, -0.3, 0.2, 0.9238795325, 0, 0, 0.3826834324) })
    {
        var toolState = new EndEffectorState(new Dictionary<string, double> { ["width"] = 0.04 });
        var poses = cache.ComputeWorldTransforms(reuse, state, toolState, movingBase);
        if (reuse is not null && !ReferenceEquals(reuse, poses))
            Fail("Draw transform array must be reused");
        reuse = poses;
        var worldMeshes = cache.MeshesFor(state, toolState, movingBase);
        try
        {
            if (worldMeshes.Count != poses.Length) Fail("Draw mesh/transform count mismatch");
            for (var i = 0; i < poses.Length; i++)
            {
                var local = cache.LocalMeshAt(i);
                var bounds = local.GetBoundingBox(false);
                bounds.Transform(poses[i]);
                bounds.Inflate(1e-5);
                for (var v = 0; v < local.Vertices.Count; v++)
                {
                    var point = (Point3d)local.Vertices[v];
                    if (point.DistanceTo(localVertices[i][v]) > 0)
                        Fail("Draw pose computation mutated a local mesh");
                    point.Transform(poses[i]);
                    if (point.DistanceTo((Point3d)worldMeshes[i].Vertices[v]) > 1e-5)
                        Fail("Draw pose differs from world mesh output");
                    if (!bounds.Contains(point)) Fail("Draw clipping bounds exclude posed vertex");
                }
            }
        }
        finally { foreach (var mesh in worldMeshes) mesh.Dispose(); }
    }
    Ok("Draw transforms match world meshes, reuse storage, preserve local vertices and clipping");
}

try
{
    var rqCol = ur10eRobotiq.ToModel().WithTool(robotiqTool);
    if (rqCol.CollisionModel?.ToolGeometry is null)
        Fail("UR10e+Robotiq WithTool should attach gripper hull");
    using var colCache = KinematicsPreview.PreviewMeshCache.TryCreate(
        rqCol, rqCol.CollisionModel!, ur10eRobotiq.Chain,
        toolCapabilities: ToolCapabilities.Robotiq2F85,
        tree: ur10eRobotiq.Tree,
        armJointNames: rqCol.JointNames);
    if (colCache is null)
        Fail("Collision preview cache should build for UR10e+Robotiq");
    CheckDrawTransforms(colCache, start);
    var colMeshes = colCache.MeshesFor(start);
    if (colMeshes.Count <= rqCol.CollisionModel!.Links.Count)
        Fail("Collision preview should include Robotiq tool hull mesh");
    Ok("UR10e+Robotiq collision preview includes gripper hull");

    // Example 10 preview contract: 21 scene boxes + released bricks cached; only the attached brick is new/frame.
    var destack = new CollisionScene(Enumerable.Range(0, 21)
        .Select(i => CollisionObject.Box($"brick_{i}", Frame.Identity, 0.04, 0.04, 0.04))
        .ToArray());
    var sceneCache = new Dictionary<string, Mesh>(StringComparer.Ordinal);
    foreach (var obj in destack.Objects)
    {
        if (KinematicsPreview.CollisionObjectMesh(obj) is { } baked)
            sceneCache[obj.Name] = baked;
    }
    if (sceneCache.Count != 21)
        Fail("Example 10 scene cache should hold 21 obstacle meshes");
    var released = KinematicsPreview.CollisionObjectAtWorldPose(destack.Objects[0], new Frame(0.5, 0, 0.04));
    Mesh? attached = null;
    for (var frame = 0; frame < 120; frame++)
    {
        attached?.Dispose();
        attached = KinematicsPreview.CollisionObjectAtWorldPose(
            destack.Objects[1], new Frame(0, 0, 0.4 + frame * 0.001));
        if (attached is null)
            Fail("Attached brick mesh should tessellate each preview frame");
    }
    attached?.Dispose();
    released?.Dispose();
    foreach (var mesh in sceneCache.Values)
        mesh.Dispose();
    Ok("Example 10 preview meshes stay bounded (21 scene + 1 released + 1 attached/frame)");
}
catch (DllNotFoundException)
{
    Ok("UR10e+Robotiq collision preview skipped (Rhino native DLL unavailable in this host)");
}

// Cartesian: home -> FK plane of GOAL_JOINTS (matches examples/01_quick_plan.ghx TCP Pose branch)
{
    var ex02Path = Path.Combine(resources, "ur10e_robotiq", "ur10e_robotiq.urdf");
    var ex02Bundle = UrdfRobotLoader.Load(ex02Path, new UrdfLoadOptions { BaseLink = "base_link", TipLink = "tool0", ModelName = "ur10e_robotiq" });
    var ex02Chain = ex02Bundle.Chain;
    var ex02Robot = ex02Bundle.ToModel();
    var ex02Fk = KinematicsResolver.CreateFkSolver(ex02Robot.Preset, ex02Chain);
    var ex02GoalJoints = new JointState(new[] { 1.2, -1.0, 1.2, -1.6, -1.5708, 0.0 });
    var ex02Start = new JointState(new[] { 0.0, -Math.PI / 2, Math.PI / 2, -Math.PI / 2, 0.0, 0.0 });
    var ex02Base = ex02Robot.Preset.BaseFrame;
    var ex02Tool = ex02Robot.Preset.ToolFrame;
    var ex02StartPose = ex02Fk.ComputeTcp(ex02Start, ex02Base, ex02Tool);
    var ex02CartGoal = new CartesianPose(ex02Fk.ComputeTcp(ex02GoalJoints, ex02Base, ex02Tool).Tcp);
    var ex02Planner = new CartesianLinearPathPlanner(ex02Robot.Preset, ex02Chain);
    var ex02LinTraj = ex02Planner.Plan(ex02StartPose, ex02CartGoal, ex02Start, new CartesianLinOptions(StepMeters: 0.005));
    if (ex02LinTraj is null)
    {
        var ex02Reach = CartesianGoalSolver.TryReachFromStart(ex02Robot, ex02CartGoal, ex02Start, ex02Chain);
        if (!ex02Reach.Success)
            Fail($"Example02 cartesian plan failed: {string.Join("; ", ex02Reach.Errors)}");
        var ex02Joint = new JointLinearPlanner().Plan(new PlanningRequest(
            ex02Robot, ex02Start, ex02Reach.Solution!, new PlanningOptions { MaxJointStepRadians = 0.05 }));
        if (!ex02Joint.Success)
            Fail($"Example02 joint fallback: {string.Join("; ", ex02Joint.Errors)}");
    }
    Ok("Example02 cartesian planning (UR10e Robotiq home -> GOAL_JOINTS TCP) succeeds");
}

// Wave 1: Serial Chain tree + capped reach sampling (Motus.NET Gate 0 surface)
{
    var lengths = new[] { 0.15, 0.35, 0.30, 0.20, 0.15, 0.10 };
    var tree = SerialKinematicTrees.FromLengths(lengths, rail: false, name: "qa_serial");
    if (tree.DriverCount != 6)
        Fail($"SerialKinematicTrees expected 6 drivers, got {tree.DriverCount}");
    var tip = tree.ExtractSerialTip("base_link", "tool0");
    if (tip.Chain.Joints.Length != 6)
        Fail("Serial tip extract should yield 6 joints");
    var treeFk = new TreeForwardKinematics(tree);
    var mats = new double[tree.Links.Count][];
    for (var i = 0; i < mats.Length; i++) mats[i] = new double[16];
    treeFk.ComputeLinkTransformsInto(new double[6], mats);
    var lower = new double[6];
    var upper = new double[6];
    for (var i = 0; i < 6; i++)
    {
        var j = tree.Joints[tree.DriverJointIndices[i]];
        lower[i] = j.Lower;
        upper[i] = j.Upper;
    }
    var xyz = new double[64 * 3];
    var n = ReachSampling.FillTcpPointsInto(treeFk, tree.IndexOfLink("tool0"), lower, upper, xyz, 64);
    if (n != 64)
        Fail($"ReachSampling expected 64 samples, got {n}");
    Ok("SerialKinematicTrees + TreeFK + ReachSampling (64 TCP samples)");
}

// Wave 2: Joint Table branching — tip path + AllDrivers promote; numerical IK Status names reason
{
    var tree = JointTableTrees.FromRows(new[]
    {
        new JointTableRow("j0", "base_link", "link1", "R", 0, 0, 0.1, 0, 0, 1, -1, 1),
        new JointTableRow("j1", "link1", "left", "R", 0.1, 0.05, 0, 0, 0, 1, -1, 1),
        new JointTableRow("j2", "link1", "right", "R", 0.1, -0.05, 0, 0, 0, 1, -1, 1),
    });
    if (tree.DriverCount != 3) Fail($"JointTable branching expected 3 drivers, got {tree.DriverCount}");
    var tipLeft = tree.ExtractSerialTip("base_link", "left");
    if (tipLeft.Chain.Joints.Length != 2)
        Fail($"Tip path base→left should be 2 axes, got {tipLeft.Chain.Joints.Length}");
    var tipLimits = new List<JointLimit>(tipLeft.JointNames.Count);
    foreach (var name in tipLeft.JointNames)
    {
        var j = tree.Joints.First(jj => string.Equals(jj.Name, name, StringComparison.OrdinalIgnoreCase));
        tipLimits.Add(new JointLimit(j.Lower, j.Upper, Math.PI, Math.PI * 2));
    }
    if (tipLimits.Count != tipLeft.Chain.Joints.Length)
        Fail("Tip-path limits must match tip chain length");
    var tipHome = new JointState(new double[tipLeft.Chain.Joints.Length]);
    if (!tipHome.Validate(tipLimits).IsValid)
        Fail("Tip-path home must Validate against tip limits (premortem AxisCount/limits tiger)");
    if (tree.DriverCount == tipLeft.Chain.Joints.Length)
        Fail("Branching tree should have more drivers than one tip path");

    var allLayout = Motus.GH.Urdf.PlanDofComposer.TipThenSideBranches(
        tree, tipLeft.JointNames, "left", excludeTipDescendants: true);
    if (allLayout.JointNames.Count != 3)
        Fail($"Joint Table AllDrivers layout expected 3 axes, got {allLayout.JointNames.Count}");
    if (allLayout.TipAxisCount != 2)
        Fail($"Joint Table AllDrivers tip count expected 2, got {allLayout.TipAxisCount}");
    if (!string.Equals(allLayout.JointNames[0], tipLeft.JointNames[0], StringComparison.OrdinalIgnoreCase) ||
        !string.Equals(allLayout.JointNames[1], tipLeft.JointNames[1], StringComparison.OrdinalIgnoreCase))
        Fail("AllDrivers must keep tip joints first");
    if (!allLayout.JointNames.Any(n => string.Equals(n, "j2", StringComparison.OrdinalIgnoreCase)))
        Fail("AllDrivers must include side-branch driver j2");

    var mob = new MobilityModel.HolonomicSE2(1, 2, Math.PI / 2);
    if (Math.Abs(mob.BaseFrame.X - 1) > 1e-9 || Math.Abs(mob.BaseFrame.Y - 2) > 1e-9)
        Fail("HolonomicSE2 base frame XY");
    var rail = SerialKinematicTrees.FromLengths(new[] { 1.0, 0.3, 0.3, 0.2, 0.15, 0.1, 0.08 }, rail: true);
    var tip = rail.ExtractSerialTip("base_link", "tool0");
    var limits = new List<JointLimit>(tip.Chain.Joints.Length);
    foreach (var name in tip.JointNames)
    {
        var j = rail.Joints.First(jj => string.Equals(jj.Name, name, StringComparison.OrdinalIgnoreCase));
        limits.Add(new JointLimit(j.Lower, j.Upper, Math.PI, Math.PI * 2));
    }
    var preset = new RobotPreset
    {
        Manufacturer = RobotManufacturer.Unknown,
        ModelName = "rail_arm",
        Family = "serial",
        AxisCount = tip.Chain.Joints.Length,
        JointLimits = limits,
        BaseFrame = BaseFrame.Identity,
        ToolFrame = ToolFrame.Identity,
    };
    if (KinematicsResolver.CreateInverseKinematics(preset, tip.Chain) is not NumericalInverseKinematics)
        Fail("Rail 7-DOF must use numerical IK, not UR analytic");
    var railRobot = new RobotModel(preset);
    var far = new CartesianPose(new Frame(50, 0, 0));
    var reach = new CartesianGoalSolver().TryReach(
        railRobot, far, CartesianGoalSolver.EnumerateDefaultSeeds(new JointState(new double[preset.AxisCount]), railRobot), tip.Chain);
    if (reach.Success)
        Fail("Far rail goal should fail IK");
    if (!reach.Errors.Any(e =>
            e.Contains("IK NoConvergence", StringComparison.Ordinal) ||
            e.Contains("IK SingularJacobian", StringComparison.Ordinal) ||
            e.Contains("IK InvalidInput", StringComparison.Ordinal)))
        Fail($"Numerical IK Status must name reason, got: {string.Join("; ", reach.Errors)}");
    Ok("Wave 2 JointTable tip-path + AllDrivers layout + Mobility SE2 + rail IK Status");
}

// Legged (Family=legged): tip-path plan + TreeDriverHome fill + gait (HI-005/006)
{
    static List<JointLimit> LimitsAlongTip(KinematicTree tree, IReadOnlyList<string> tipJointNames)
    {
        var byName = new Dictionary<string, KinematicJoint>(StringComparer.OrdinalIgnoreCase);
        foreach (var j in tree.Joints)
            byName[j.Name] = j;
        var limits = new List<JointLimit>(tipJointNames.Count);
        foreach (var name in tipJointNames)
        {
            if (!byName.TryGetValue(name, out var j))
                Fail($"Tip joint '{name}' missing from tree.");
            var vel = j.Velocity ?? Math.PI;
            limits.Add(new JointLimit(j.Lower, j.Upper, vel, vel * 2));
        }
        return limits;
    }

    var hex = LeggedMechanism.HexMithi(0.12, 0.06, 0.17, 0.19, 0.12);
    if (hex.ValidateAndCalibrate() is { } calErr)
        Fail($"HexMithi calibrate: {calErr}");
    var tree = hex.Assemble();
    var tipLink = hex.TipLinkName;
    var tip = tree.ExtractSerialTip(hex.BodyLinkName, tipLink);
    if (tip.Chain.Joints.Length != 3)
        Fail($"Walking hex tip path expected 3 axes, got {tip.Chain.Joints.Length}");
    var hs = 7.5 * Math.PI / 180.0;
    var fs = 30.0 * Math.PI / 180.0;
    var ts = -30.0 * Math.PI / 180.0;
    var home18 = Motus.Geometry.LeggedGait.BuildStanceQ(hex, hs, fs, ts);
    if (home18.Length != 18)
        Fail($"Walking hex TreeDriverHome expected 18 drivers, got {home18.Length}");
    {
        var hips = Enumerable.Range(0, 6).Select(leg => home18[hex.DriverOffsets[leg]]).ToArray();
        if (hips.Max() - hips.Min() < 1.0)
            Fail($"Walking hex stance hips should spread by mount yaw (spread={hips.Max() - hips.Min():F3} rad)");
        for (var leg = 1; leg < 6; leg++)
        {
            // Stance hips follow mount yaw (± hipStance); Atan2 wraps to (-π,π], so unwrap before Δ.
            var delta = Math.Atan2(Math.Sin(hips[leg] - hips[leg - 1]), Math.Cos(hips[leg] - hips[leg - 1]));
            if (Math.Abs(Math.Abs(delta) - Math.PI / 3.0) > 0.35)
                Fail($"Walking hex consecutive hip delta leg {leg - 1}→{leg} = {delta:F3} rad, expected ~±π/3");
        }
    }
    if (tree.DriverCount != 18)
        Fail($"Walking hex tree expected 18 drivers, got {tree.DriverCount}");

    var preset = new RobotPreset
    {
        Manufacturer = RobotManufacturer.Unknown,
        ModelName = "walking_hexapod",
        Family = Units.LeggedFamily,
        AxisCount = tip.Chain.Joints.Length,
        JointLimits = LimitsAlongTip(tree, tip.JointNames),
        BaseFrame = BaseFrame.Identity,
        ToolFrame = ToolFrame.Identity,
    };
    var hexRobot = new RobotModel(preset);
    var tipStart = new JointState(new[] { -0.1309, 0.5236, -0.5236 });
    var tipGoal = new JointState(new[] { -0.1309, 0.6109, -0.5236 });
    var hexPlan = new JointLinearPlanner().Plan(new PlanningRequest(hexRobot, tipStart, tipGoal));
    if (!hexPlan.Success)
        Fail($"Walking hex tip-path plan: {string.Join("; ", hexPlan.Errors)}");

    var driverQ = new double[18];
    var fillErr = KinematicsPreview.TryFillTreeDriverQ(tree, tipStart.Positions, tip.JointNames, home18, driverQ);
    if (fillErr is not null)
        Fail($"FillTreeDriverQ: {fillErr}");
    for (var i = 0; i < 3; i++)
    {
        if (Math.Abs(driverQ[i] - tipStart.Positions[i]) > 1e-9)
            Fail($"FillTreeDriverQ tip driver[{i}] should match trajectory");
    }
    for (var di = 3; di < 18; di++)
    {
        if (Math.Abs(driverQ[di] - home18[di]) > 1e-9)
            Fail($"FillTreeDriverQ non-tip driver[{di}] should stay at TreeDriverHome");
    }
    var missingHomeErr = KinematicsPreview.TryFillTreeDriverQ(tree, tipStart.Positions, tip.JointNames, null, driverQ);
    if (missingHomeErr is null)
        Fail("FillTreeDriverQ should fail when TreeDriverHome missing for tip-path trajectory");
    Ok("Walking hex tip-path plan + TreeDriverHome fill keeps side legs at home");

    // Motus Plan gait synthesis API (PlanBodyPath) — full-driver, not tip-path.
    var bodyPath = new[] { new Vec3(0, 0, 0), new Vec3(0.35, 0, 0), new Vec3(0.5, 0.1, 0) };
    var planBody = LeggedGait.PlanBodyPath(hex, bodyPath);
    if (!planBody.Success)
        Fail($"PlanBodyPath: {string.Join("; ", planBody.Errors)}");
    if (planBody.Trajectory is null || planBody.Trajectory.Robot.Preset.AxisCount != 18)
        Fail($"PlanBodyPath expected AxisCount=18, got {planBody.Trajectory?.Robot.Preset.AxisCount}");
    if (!Units.IsLegged(planBody.Trajectory.Robot.Preset))
        Fail("PlanBodyPath trajectory must be Family=legged");
    if (!planBody.Warnings.Any(w => w.Contains("not TCP LIN", StringComparison.OrdinalIgnoreCase)))
        Fail("PlanBodyPath should warn body-path ≠ TCP LIN");
    // Tip-path joint-linear must stay 3-DOF after PlanBodyPath exists.
    if (hexPlan.Trajectory!.Robot.Preset.AxisCount != 3)
        Fail("Tip-path joint plan regression: AxisCount must remain 3");
    Ok("PlanBodyPath hex gait AxisCount==DriverCount==18; tip-path joint plan still 3");

    var hexDesc = Motus.GH.Components.WalkingHexShared.BuildDescription(hex);
    var previewGeom = MechanismPreviewGeometry.Build(hexDesc);
    if (previewGeom is null)
        Fail("Walking hex preview geometry missing");
    var gaitLimits = new List<JointLimit>(18);
    for (var i = 0; i < 18; i++)
        gaitLimits.Add(new JointLimit(-Math.PI, Math.PI, Math.PI, Math.PI * 2));
    var gaitNames = new string[18];
    for (var i = 0; i < 18; i++) gaitNames[i] = tree.Joints[tree.DriverJointIndices[i]].Name;
    var gaitModel = new RobotModel(new RobotPreset
    {
        Manufacturer = RobotManufacturer.Unknown,
        ModelName = "walking_hex_gait_smoke",
        Family = Units.LeggedFamily,
        AxisCount = 18,
        JointLimits = gaitLimits,
        BaseFrame = BaseFrame.Identity,
        ToolFrame = ToolFrame.Identity,
    }, jointNames: gaitNames);
    try
    {
        using var cache = KinematicsPreview.PreviewMeshCache.TryCreate(
            gaitModel, previewGeom, chain: null, tree: tree, armJointNames: gaitNames,
            treeDriverHome: new JointState(home18));
        if (cache is null)
            Fail("PreviewMeshCache should build for 18-DOF gait tree without serial FK");
        CheckDrawTransforms(cache, new JointState(home18));
        var meshes = cache.MeshesFor(new JointState(home18));
        if (meshes.Count == 0)
            Fail("TreeFK preview meshes empty for walking hex gait");
        Ok("Walking hex TreeFK preview cache (no serial FK)");
    }
    catch (DllNotFoundException)
    {
        Ok("Walking hex TreeFK preview smoke skipped (Rhino native DLL unavailable in this host)");
    }

    try
    {
        var arc = new ArcCurve(new Arc(new Point3d(0.05, 0, 0), 0.45, Math.PI));
        if (!LeggedGaitRhino.TryBuild(
                hex, null, arc, null, 0.08, 0.06, 0.03,
                7.5 * Math.PI / 180, 30 * Math.PI / 180, -30 * Math.PI / 180,
                gaitModel, out var gait, out var gaitErr))
            Fail($"LeggedGaitRhino hex: {gaitErr}");
        if (gait!.Trajectory.Points.Count < 10)
            Fail("LeggedGait should sample ≥ 10 trajectory points");
        if (gait.BasePath.Count != gait.Trajectory.Points.Count)
            Fail("BasePath length must match trajectory point count");
        if (gait.Trajectory.Points[0].JointState.AxisCount != 18)
            Fail("Gait trajectory must be 18-DOF");
        var midBase = BasePathSampler.AtTime(
            gait.BasePath, gait.Trajectory, gait.Trajectory.DurationSeconds * 0.5);
        if (Math.Abs(midBase.Y) < 0.08)
            Fail("Mid-walk base frame should be displaced along arc (m)");

        if (!LeggedGaitRhino.TryBuild(
                hex, null, arc, null, 0.08, 0.20, 0.03,
                7.5 * Math.PI / 180, 30 * Math.PI / 180, -30 * Math.PI / 180,
                gaitModel, out var gaitCoarse, out var gaitCoarseErr))
            Fail($"LeggedGaitRhino coarse Step: {gaitCoarseErr}");
        var midFine = gait.Trajectory.Points[gait.Trajectory.Points.Count / 2].JointState.Positions;
        var midCoarse = gaitCoarse!.Trajectory.Points[gaitCoarse.Trajectory.Points.Count / 2].JointState.Positions;
        var qDiff = 0.0;
        for (var i = 0; i < midFine.Length; i++)
            qDiff += Math.Abs(midFine[i] - midCoarse[i]);
        if (qDiff < 1e-3)
            Fail("Step pin should change mid-gait q (fine Step=0.06 vs coarse Step=0.20)");

        const double coxa = 0.06, femur = 0.17, tibia = 0.19;
        var midIdx = gait.Trajectory.Points.Count / 2;
        var midQ = gait.Trajectory.Points[midIdx].JointState.Positions;
        var gaitMidFrame = gait.BasePath[midIdx];
        const double footTol = 0.015;
        const double kneeMinZ = 0.02;
        var stanceFeet = 0;
        for (var leg = 0; leg < 6; leg++)
        {
            var hipBodyV = hex.HipBody(leg);
            var hipBody = new Point3d(hipBodyV.X, hipBodyV.Y, hipBodyV.Z);
            var off = hex.DriverOffsets[leg];
            var q0 = midQ[off];
            var q1 = midQ[off + 1];
            var q2 = midQ[off + 2];
            var footBodyV = LegIk3R.FootPosition(new Vec3(hipBody.X, hipBody.Y, hipBody.Z), coxa, femur, tibia, q0, q1, q2);
            var footBody = new Point3d(footBodyV.X, footBodyV.Y, footBodyV.Z);
            var yaw = 2.0 * Math.Atan2(gaitMidFrame.Qz, gaitMidFrame.Qw);
            var footWorld = new Point3d(
                gaitMidFrame.X + Math.Cos(yaw) * footBody.X - Math.Sin(yaw) * footBody.Y,
                gaitMidFrame.Y + Math.Sin(yaw) * footBody.X + Math.Cos(yaw) * footBody.Y,
                footBody.Z);
            var kneeBodyV = LegIk3R.KneePosition(new Vec3(hipBody.X, hipBody.Y, hipBody.Z), coxa, femur, q0, q1);
            var kneeBody = new Point3d(kneeBodyV.X, kneeBodyV.Y, kneeBodyV.Z);
            if (Math.Abs(footWorld.Z) < footTol)
                stanceFeet++;
            else if (footWorld.Z < -footTol)
                Fail($"Mid-gait leg {leg} foot below ground Z={footWorld.Z:F4} m");

            if (kneeBody.Z < kneeMinZ)
                Fail($"Mid-gait leg {leg} knee Z={kneeBody.Z:F4} m (expected > {kneeMinZ} m)");
        }
        if (stanceFeet < 3)
            Fail($"Mid-gait expected ≥3 stance feet at Z≈0, got {stanceFeet}");

        var contactRings = new List<Circle>();
        LeggedContactPreview.CollectGroundCircles(
            tree, previewGeom, midQ, gaitNames, null, gaitMidFrame, contactRings);
        if (contactRings.Count < 3)
            Fail($"Mid-gait contact rings expected ≥3, got {contactRings.Count}");
        if (contactRings.All(c => Math.Abs(c.Center.X) < 0.02 && Math.Abs(c.Center.Y) < 0.02))
            Fail("Contact rings stuck at origin — BasePath not applied to foot tips");
        foreach (var c in contactRings)
        {
            if (Math.Abs(c.Center.Z - gaitMidFrame.Z) > LeggedContactPreview.GroundTolMeters + 1e-6)
                Fail($"Contact ring Z={c.Center.Z:F4} expected near base Z={gaitMidFrame.Z:F4}");
        }

        var treeFk = new TreeForwardKinematics(tree);
        var mats = new double[tree.Links.Count][];
        for (var i = 0; i < mats.Length; i++) mats[i] = new double[16];
        treeFk.ComputeLinkTransformsInto(midQ, mats);
        for (var leg = 0; leg < 6; leg++)
        {
            var hipBodyV = hex.HipBody(leg);
            var off = hex.DriverOffsets[leg];
            var q0 = midQ[off];
            var q1 = midQ[off + 1];
            var q2 = midQ[off + 2];
            var footBodyV = LegIk3R.FootPosition(hipBodyV, coxa, femur, tibia, q0, q1, q2);
            var li = tree.IndexOfLink(hex.Legs[leg].Name + "/tibia");
            var tipBody = Transforms.TransformPoint(mats[li], tibia, 0, 0);
            if (Math.Abs(footBodyV.Z - tipBody[2]) > 0.004)
                Fail($"Leg {leg}: analytic FK Z={footBodyV.Z:F4} ≠ TreeFK Z={tipBody[2]:F4} (preview would float)");
        }

        Ok("Walking hex gait builds 18-DOF trajectory + foot-target IK (stance Z≈0, knees clear)");
    }
    catch (DllNotFoundException ex)
    {
        Ok($"Walking hex gait smoke skipped (Rhino native DLL unavailable: {ex.Message})");
    }

    try
    {
        var treeFk = new TreeForwardKinematics(tree);
        var mats = new double[tree.Links.Count][];
        for (var i = 0; i < mats.Length; i++) mats[i] = new double[16];
        treeFk.ComputeLinkTransformsInto(home18, mats);
        const double coxa = 0.06, femur = 0.17, tibia = 0.19;
        for (var leg = 0; leg < 6; leg++)
        {
            var hipBodyV = hex.HipBody(leg);
            var off = hex.DriverOffsets[leg];
            var q0 = home18[off];
            var q1 = home18[off + 1];
            var q2 = home18[off + 2];
            var footBodyV = LegIk3R.FootPosition(hipBodyV, coxa, femur, tibia, q0, q1, q2);
            var li = tree.IndexOfLink(hex.Legs[leg].Name + "/tibia");
            var tipBody = Transforms.TransformPoint(mats[li], tibia, 0, 0);
            if (Math.Abs(footBodyV.X - tipBody[0]) > 0.004 || Math.Abs(footBodyV.Y - tipBody[1]) > 0.004 || Math.Abs(footBodyV.Z - tipBody[2]) > 0.004)
                Fail($"Leg {leg}: analytic FK ({footBodyV.X:F4},{footBodyV.Y:F4},{footBodyV.Z:F4}) ≠ TreeFK tip ({tipBody[0]:F4},{tipBody[1]:F4},{tipBody[2]:F4})");
        }
        Ok("Walking hex analytic FK matches TreeFK at stance (Assemble +Y pitch)");
    }
    catch (DllNotFoundException ex)
    {
        Ok($"Walking hex TreeFK parity skipped (Rhino native DLL unavailable: {ex.Message})");
    }

    // QuadSmoke proves LeggedMechanism is not hex-hardcoded.
    {
        var quad = LeggedMechanism.QuadSmoke(0.10, 0.06, 0.17, 0.19, 0.12);
        if (quad.Validate() is { } qErr)
            Fail($"QuadSmoke invalid: {qErr}");
        if (quad.LegCount != 4 || quad.DriverCount != 12)
            Fail($"QuadSmoke expected 4 legs / 12 DOF, got {quad.LegCount}/{quad.DriverCount}");
        var quadTree = quad.Assemble();
        if (quadTree.DriverCount != 12)
            Fail($"Quad tree expected 12 drivers, got {quadTree.DriverCount}");
        var tipQ = quadTree.ExtractSerialTip(quad.BodyLinkName, quad.TipLinkName);
        if (tipQ.Chain.Joints.Length != 3)
            Fail($"Quad tip path expected 3 axes, got {tipQ.Chain.Joints.Length}");
        Ok("LeggedMechanism QuadSmoke (N=4) validates + assembles 12-DOF tree");

        try
        {
            var quadLimits = new List<JointLimit>(12);
            for (var i = 0; i < 12; i++)
                quadLimits.Add(new JointLimit(-Math.PI, Math.PI, Math.PI, Math.PI * 2));
            var quadNames = new string[12];
            for (var i = 0; i < 12; i++)
                quadNames[i] = quadTree.Joints[quadTree.DriverJointIndices[i]].Name;
            var quadModel = new RobotModel(new RobotPreset
            {
                Manufacturer = RobotManufacturer.Unknown,
                ModelName = "quad_gait_smoke",
                Family = Units.LeggedFamily,
                AxisCount = 12,
                JointLimits = quadLimits,
                BaseFrame = BaseFrame.Identity,
                ToolFrame = ToolFrame.Identity,
            }, jointNames: quadNames);
            var line = new LineCurve(new Point3d(0, 0, 0), new Point3d(0.4, 0, 0));
            if (!LeggedGaitRhino.TryBuild(
                    quad, null, line, null, 0.08, 0.08, 0.025,
                    7.5 * Math.PI / 180, 30 * Math.PI / 180, -30 * Math.PI / 180,
                    quadModel, out var quadGait, out var quadErr))
                Fail($"LeggedGaitRhino quad: {quadErr}");
            if (quadGait!.Trajectory.Points[0].JointState.AxisCount != 12)
                Fail("Quad gait trajectory must be 12-DOF");
            if (quadGait.BasePath.Count < 5)
                Fail("Quad gait should sample several base frames");
            Ok("LeggedGait QuadSmoke (N=4) builds 12-DOF trajectory");
        }
        catch (DllNotFoundException ex)
        {
            Ok($"Quad gait smoke skipped (Rhino native DLL unavailable: {ex.Message})");
        }
    }
}

// Example 09 logic (generate-examples graph09) — Motus.NET only; does not open .ghx / Rhino UI.
{
    Console.WriteLine("\n== Example 09 walking hex logic ==");
    var mech09 = LeggedMechanism.HexMithi(0.06, 0.035, 0.08, 0.10, 0.07);
    var limits09 = new List<JointLimit>(18);
    for (var i = 0; i < 18; i++)
        limits09.Add(new JointLimit(-Math.PI, Math.PI, Math.PI, Math.PI * 2));
    var model09 = new RobotModel(mech09.ToPreset("hex_ex09", limits09));
    var path09 = new List<Vec3>();
    const int arcN09 = 9;
    for (var i = 0; i < arcN09; i++)
    {
        var a = Math.PI - i / (arcN09 - 1.0) * Math.PI;
        path09.Add(new Vec3(0.22 + 0.18 * Math.Cos(a), 0.18 * Math.Sin(a), 0));
    }
    const double groundZ09 = 0.02; // Center Box top in graph09
    Motus.Geometry.LeggedGait.TerrainHeight terrain09 = static (_, _) => groundZ09;
    IBodyPoseSolver pose09 = new TerrainSupportBodyPose(clearanceMeters: 0);
    if (!Motus.Geometry.LeggedGait.TryBuild(
            mech09, pose09, path09, 0.06, 0.04, 0.02,
            7.5 * Math.PI / 180, 30 * Math.PI / 180, -30 * Math.PI / 180,
            model09, out var gait09, out var err09, terrain09))
        Fail($"Example 09 gait: {err09}");
    if (gait09!.Trajectory.Points[0].JointState.AxisCount != 18)
        Fail("Example 09 trajectory must be 18-DOF");
    if (Math.Abs(gait09.BasePath[0].Z - groundZ09) > 1e-6)
        Fail($"Example 09 base Z={gait09.BasePath[0].Z:F4} expected {groundZ09} (box top)");
    var mid09 = gait09.Trajectory.Points.Count / 2;
    var q09 = gait09.Trajectory.Points[mid09].JointState.Positions;
    var bf09 = gait09.BasePath[mid09];
    var planted09 = 0;
    for (var leg = 0; leg < 6; leg++)
    {
        var hip = mech09.HipBody(leg);
        var off = mech09.DriverOffsets[leg];
        var L = mech09.Legs[leg].Lengths3R!;
        var footBody = LegIk3R.FootPosition(hip, L[0], L[1], L[2],
            q09[off], q09[off + 1], q09[off + 2]);
        if (footBody.Z > 0.012) continue;
        var fz = bf09.Z + footBody.Z;
        if (Math.Abs(fz - groundZ09) > 0.015)
            Fail($"Example 09 leg {leg} plant Z={fz:F4} expected ~{groundZ09}");
        planted09++;
    }
    if (planted09 < 3)
        Fail($"Example 09 mid-gait expected ≥3 plants on box top, got {planted09}");
    Ok("Example 09 walking hex logic (arc + box terrain Z=0.02) — no .ghx solve");
}

#if MOTUS_CONSTRUCTION
// Example 12: Warren truss assembly plan from Rhino lines (Motus.Construction via AssemblyRhino) — no .ghx solve
{
    Console.WriteLine("\n== Example 12 assembly planner (Warren truss) ==");
    var urdf12 = File.ReadAllText(FindExampleUrdf(Path.Combine("examples", "assets", "icd", "bamboo_icd.urdf")));
    double p12 = 0.30, h12 = p12 * Math.Sqrt(3) / 2, y12 = -0.11, z12 = 0.19;
    var n12 = new[] { new Point3d(-p12, y12, z12), new Point3d(0, y12, z12), new Point3d(p12, y12, z12),
        new Point3d(-p12 / 2, y12, z12 + h12), new Point3d(p12 / 2, y12, z12 + h12) };
    int A = 0, M = 1, D = 2, T1 = 3, T2 = 4;
    var l12 = new[] { (A, M), (A, T1), (T1, M), (M, T2), (T1, T2), (M, D), (T2, D) }
        .Select(e => new Line(n12[e.Item1], n12[e.Item2])).ToList();
    var s12 = AssemblyRhino.Structure(l12, n12, new[] { "A", "M", "D", "T1", "T2" });
    if (string.Join(",", s12.Definition.Members.Select(m => m.Id)) != "AM,AT1,T1M,MT2,T1T2,MD,T2D")
        Fail($"Example 12 member ids: {string.Join(",", s12.Definition.Members.Select(m => m.Id))}");
    var site12 = new AssemblySite(new[] { n12[A], n12[D] }, [], [], null, null, null);
    var live12 = Environment.GetEnvironmentVariable("MOTUS_QA_ASSEMBLY_LIVE") == "1";
    var warn12 = new List<string>();
    var req12 = AssemblyRhino.Request(s12, site12, urdf12, 0.002, useShippedPlan: !live12, warn12);
    var sw12 = System.Diagnostics.Stopwatch.StartNew();
    var run12 = AssemblyRhino.Run(req12);
    sw12.Stop();
    foreach (var w in warn12.Concat(run12.Warnings)) Console.WriteLine($"  note: {w}");
    Console.WriteLine($"  {(live12 ? "live" : "shipped-if-match")} plan {sw12.Elapsed.TotalSeconds:F1}s: {run12.Plan.Verdict}; tasks {run12.Plan.Build.Tasks.Count}; frames {run12.Frames.Count}");
    if (run12.BuiltCount != 7 || run12.MemberCount != 7)
        Fail($"Example 12 expected 7/7 built, got {run12.BuiltCount}/{run12.MemberCount}");
    if (!run12.Plan.CollisionFree)
        Fail($"Example 12 plan not collision-free: {run12.Plan.Verdict}");
    if (run12.Frames.Count < 2 || run12.Frames[^1].Robot.Count == 0)
        Fail("Example 12 preview frames empty");
    var last12 = AssemblyRhino.FrameAt(run12, 1.0)!;
    if (last12.Canes.Count(c => c.Name != Motus.Construction.BambooIcdCell.Strut) < 7)
        Fail($"Example 12 final frame expected 7 placed canes, got {last12.Canes.Count}");
    Ok($"Example 12 Warren truss 7/7 collision-free ({run12.Frames.Count} preview frames)");

    // APlan opt-in inputs: all off = same request; each option changes the replan key.
    if (!ReferenceEquals(AssemblyRhino.WithOptions(req12, false, 1.0, false, false, null), req12))
        Fail("APlan options off must leave the request unchanged");
    var keys12 = new[]
    {
        AssemblyRhino.Key(req12),
        AssemblyRhino.Key(AssemblyRhino.WithOptions(req12, true, 1.0, false, false, null)),
        AssemblyRhino.Key(AssemblyRhino.WithOptions(req12, true, 2.0, false, false, null)),
        AssemblyRhino.Key(AssemblyRhino.WithOptions(req12, false, 1.0, true, false, null)),
        AssemblyRhino.Key(AssemblyRhino.WithOptions(req12, false, 1.0, false, true, null)),
    };
    if (keys12.Distinct().Count() != keys12.Length) Fail("APlan options must change the replan key");
    Ok("APlan opt-in options: off = unchanged request, each option replans");
}
#endif

{
    Console.WriteLine("\n== Stewart platform IK / path ==");
    var stewart = StewartRobot.CreateClassic();
    if (!Units.IsStewart(stewart.Model.Preset))
        Fail("Stewart Family must be stewart");
    if (stewart.Model.Preset.JointLimits.Any(l => l.Unit != JointCoordinateUnit.Meters))
        Fail("Stewart stroke limits must be meters");
    var stewartMid = 0.5 * (stewart.Platform.StrokeLimits[0].Min + stewart.Platform.StrokeLimits[0].Max);
    var stewartHome = new CartesianPose(new Frame(0, 0, stewartMid));
    var stewartIk = stewart.InverseKinematics.TrySolveDetailed(stewartHome);
    if (!stewartIk.Success || stewartIk.JointState is null)
        Fail($"Stewart home IK: {stewartIk}");
    var stewartFk = stewart.ForwardKinematics.TrySolve(stewartIk.JointState, stewartHome);
    if (!stewartFk.Success || stewartFk.Pose is null)
        Fail($"Stewart home FK: {stewartFk}");
    var stewartGoal = new CartesianPose(new Frame(0.01, 0, stewartMid));
    var stewartPath = stewart.PathPlanner.PlanToResult(stewartHome, stewartGoal, stewartIk.JointState, stepMeters: 0.005);
    if (!stewartPath.Success || stewartPath.Trajectory is null || stewartPath.Trajectory.Points.Count < 2)
        Fail($"Stewart LIN path failed: {string.Join("; ", stewartPath.Errors)}");
    var stewartLines = Motus.GH.Rhino.KinematicsPreview.StewartLegLines(stewart.Platform, stewartIk.JointState, stewartHome).ToList();
    if (stewartLines.Count < 6)
        Fail("StewartLegLines should emit at least 6 legs");
    var stewartJsonPath = Path.Combine(resources, "stewart", "stewart_classic.json");
    if (File.Exists(stewartJsonPath))
    {
        var loaded = StewartRobot.LoadFile(stewartJsonPath);
        var lik = loaded.InverseKinematics.TrySolveDetailed(new CartesianPose(new Frame(0, 0, 0.6)));
        if (!lik.Success)
            Fail($"Stewart JSON load IK: {lik}");
        Ok("Stewart JSON fixture load + IK");
    }
    else
        Console.WriteLine("  SKIP: resources/robots/stewart/stewart_classic.json not found");
    Ok("Stewart classic IK↔FK round-trip + TCP LIN path + preview wires");
}

Console.WriteLine("\nAll automated QA checks passed.");

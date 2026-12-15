using System.Collections;
using System.Reflection;

using Rhino.Runtime.InProcess;

if (args.Length != 3) throw new ArgumentException("Supply Rhino 9 root, Motus GH2 directory and Bambino GH2 directory.");
var rhinoSystem = Path.Combine(args[0], "System");
var gh2Dir = Path.Combine(args[0], "Plug-ins", "Grasshopper2", "net8.0");
var motusDir = Path.GetFullPath(args[1]);
var bamDir = Path.GetFullPath(args[2]);

AppDomain.CurrentDomain.AssemblyResolve += (s, e) =>
{
    var name = new AssemblyName(e.Name);
    foreach (var dir in new[] { motusDir, bamDir, gh2Dir, rhinoSystem, Path.Combine(rhinoSystem, "netcore") })
    {
        var p = Path.Combine(dir, name.Name + ".dll");
        if (File.Exists(p)) return Assembly.LoadFrom(p);
    }
    return null;
};

Run();

void Run()
{
    using var core = new RhinoCore(new[] { "/nosplash" }, WindowStyle.NoWindow);
    Console.WriteLine("RhinoCore up: " + Rhino.RhinoApp.Version);
    var gh2 = Assembly.LoadFrom(Path.Combine(gh2Dir, "Grasshopper2.dll"));
    var server = gh2.GetType("Grasshopper2.Framework.PluginServer")!;
    server.GetMethod("ScopeStandardPlugins")!.Invoke(null, null);
    server.GetMethod("LoadAllScopedPlugins")!.Invoke(null, null);
    var rhp = Path.Combine(motusDir, "Motus.Grasshopper2.rhp");
    server.GetMethod("ScopePlugin")!.Invoke(null, new object[] { rhp });
    var argv = new object?[] { rhp, null };
    Console.WriteLine("LoadPlugin motus: " + server.GetMethods().First(m => m.Name == "LoadPlugin" && m.GetParameters().Length == 2).Invoke(null, argv));
    var bam = Path.Combine(bamDir, "Motus.Bambino.Grasshopper2.rhp");
    server.GetMethod("ScopePlugin")!.Invoke(null, new object[] { bam });
    Console.WriteLine("Bambino load " + server.GetMethods().First(m => m.Name == "LoadPlugin" && m.GetParameters().Length == 2).Invoke(null, new object?[] { bam, null }));

    var docType = gh2.GetType("Grasshopper2.Doc.Document")!;
    var doc = docType.GetMethod("NewInertDocument", BindingFlags.Public | BindingFlags.Static)!.Invoke(null, null)!;
    var objects = docType.GetProperty("Objects")!.GetValue(doc)!;
    var proxies = gh2.GetType("Grasshopper2.Framework.ObjectProxies")!;
    var iDocObj = gh2.GetType("Grasshopper2.Doc.IDocumentObject")!;

    object New(string ioId)
    {
        var m = proxies.GetMethods().First(x => x.Name == "TryEmit" && x.IsGenericMethod).MakeGenericMethod(iDocObj);
        var o = m.Invoke(null, new object[] { Guid.Parse(ioId) }) ?? throw new Exception("cannot emit " + ioId);
        objects.GetType().GetMethod("Add", new[] { iDocObj })!.Invoke(objects, new[] { o });
        return o;
    }
    object NewStd(string typeName)
    {
        var t = gh2.GetType(typeName)!;
        var ctor = t.GetConstructors().OrderBy(c => c.GetParameters().Length).First();
        var o = ctor.Invoke(ctor.GetParameters().Select(p => p.HasDefaultValue ? p.DefaultValue : p.ParameterType.IsValueType ? Activator.CreateInstance(p.ParameterType) : null).ToArray());
        objects.GetType().GetMethod("Add", new[] { iDocObj })!.Invoke(objects, new[] { o });
        return o;
    }
    IList Params(object comp, string prop) => ((System.Collections.IEnumerable)comp.GetType().GetProperty("Parameters")!.GetValue(comp)!.GetType().GetProperty(prop)!.GetValue(comp.GetType().GetProperty("Parameters")!.GetValue(comp))!).Cast<object>().ToList();
    void SetPersistent(object param, params object[] values) =>
        param.GetType().GetProperty("PersistentDataWeak")!.SetValue(param, AppDomain.CurrentDomain.GetAssemblies().First(a => a.GetName().Name == "Grasshopper2").GetType("Grasshopper2.Data.Garden")!.GetMethod("ITreeFromList")!.Invoke(null, new object?[] { values, null, null }));
    void Wire(object src, int outIdx, object dst, int inIdx)
    {
        var so = src.GetType().GetProperty("Parameters") is null ? src : Params(src, "Outputs")[outIdx]!;
        var di = dst.GetType().GetProperty("Parameters") is null ? dst : Params(dst, "Inputs")[inIdx]!;
        var conn = di.GetType().GetProperty("Inputs")!.GetValue(di)!;
        var connect = conn.GetType().GetMethods().First(m => m.Name == "Connect" && m.GetParameters().Length == 3);
        connect.Invoke(conn, new[] { so, di, null });
    }
    void Solve()
    {
        var sol = docType.GetProperty("Solution")!.GetValue(doc)!;
        sol.GetType().GetMethod("StartWait", Type.EmptyTypes)!.Invoke(sol, null);
    }
    object[] Output(object component, int index)
    {
        var state = component.GetType().GetProperty("State")!.GetValue(component)!;
        var data = state.GetType().GetProperty("Data")!.GetValue(state)
            ?? throw new InvalidOperationException($"Missing solution data for {component}");
        var pin = Params(component, "Outputs")[index]!;
        var id = pin.GetType().GetProperty("InstanceId")!.GetValue(pin)!;
        var tree = data.GetType().GetMethod("Tree", [typeof(Guid)])!.Invoke(data, [id]);
        if (tree is null) return [];
        return ((IEnumerable)tree.GetType().GetProperty("AllItems")!.GetValue(tree)!).OfType<object>().ToArray();
    }
    void Require(object component, int index, bool present)
    {
        if ((Output(component, index).Length > 0) != present)
            throw new InvalidOperationException($"Unexpected output {index} on {component.GetType().Name}");
    }

    object Num(params double[] v) { var n = NewStd("Grasshopper2.Parameters.Standard.NumberParameter"); SetPersistent(n, v.Cast<object>().ToArray()); return n; }
    object Txt(string v) { var n = NewStd("Grasshopper2.Parameters.Standard.TextParameter"); SetPersistent(n, v); return n; }

    Console.WriteLine("##### Example 01: UR10e -> Joint State start/goal -> Plan -> Preview / Waypoints / Export");
    var robot = New("dcca1008-7f08-47ad-904e-2ffbc87a87c6");
    var js0n = Num(0, -0.5, 1, -1, 0, 0);
    var js0 = New("1ece996d-1e22-4c1b-953d-5d6b44283a2b");
    Wire(js0n, 0, js0, 0);
    Wire(robot, 0, js0, 1);
    var js1n = Num(1.2, -1, 1.2, -1.6, -1.5708, 0);
    var js1 = New("1ece996d-1e22-4c1b-953d-5d6b44283a2b");
    Wire(js1n, 0, js1, 0);
    Wire(robot, 0, js1, 1);
    var plan = New("6b7d3064-30c2-4897-b67c-e7da34860249");
    Wire(robot, 0, plan, 0);
    Wire(js1, 0, plan, 1);
    Wire(js0, 0, plan, 2);
    var prev = New("0c46e70b-2c4a-4a08-af64-82be7c9cd26a");
    Wire(plan, 0, prev, 0);
    Wire(Num(0.5), 0, prev, 2);
    var wp = New("bf9bf13d-030e-474b-b14d-5a26977ccc17");
    Wire(plan, 0, wp, 0);
    var ex = New("6d125dd0-7861-49b8-b46e-fc05709dd2d3");
    Wire(plan, 0, ex, 0);
    var br = New("a040a789-836c-4575-97f9-a6fa00b8bd4a");
    var travel = New("fc5bb492-9cab-4e2a-90cd-923c8cbd806b");
    var bp = New("62a02b7c-7dc3-4c24-9826-721bf4e25753");
    var run = NewStd("Grasshopper2.Parameters.Standard.BooleanParameter");
    SetPersistent(run, true);
    Wire(br, 0, bp, 0);
    Wire(travel, 0, bp, 2);
    Wire(run, 0, bp, 3);

    var invalid = New("62a02b7c-7dc3-4c24-9826-721bf4e25753");
    Wire(br, 0, invalid, 0);
    Wire(travel, 0, invalid, 2);
    Wire(Txt("invalid"), 0, invalid, 2);
    Wire(run, 0, invalid, 3);
    var rejected = New("6b7d3064-30c2-4897-b67c-e7da34860249");
    Wire(robot, 0, rejected, 0);
    Wire(js1, 0, rejected, 1);
    Wire(Txt("invalid"), 0, rejected, 1);
    Wire(js0, 0, rejected, 2);
    var migrated = New("1ece996d-1e22-4c1b-953d-5d6b44283a2b");
    var stop = NewStd("Grasshopper2.Parameters.Standard.BooleanParameter");
    SetPersistent(stop, false);
    Wire(js1n, 0, migrated, 0);
    Wire(robot, 0, migrated, 1);
    Wire(stop, 0, migrated, 3);
    var uncheckedExport = New("6d125dd0-7861-49b8-b46e-fc05709dd2d3");
    Wire(plan, 0, uncheckedExport, 0);
    Solve();
    foreach (var output in new[] { 0, 1, 3 }) Require(ex, output, true);
    Wire(run, 0, ex, 2);
    Solve();
    Require(plan, 0, true);
    Require(prev, 0, true);
    Require(wp, 0, true);
    Require(bp, 0, true);
    Require(invalid, 0, false);
    Require(rejected, 0, false);
    Require(migrated, 0, false);
    if (!Output(invalid, 1).Single().ToString()!.Contains("Task 2")
        || Convert.ToDouble(Output(rejected, 3).Single()) != 0)
        throw new InvalidOperationException("Missing error index or nonzero duration.");
    var validation = Output(ex, 2).Single().ToString()!;
    bool valid = validation.StartsWith("Valid", StringComparison.Ordinal);
    if (!valid && !validation.Contains("blocked", StringComparison.OrdinalIgnoreCase))
        throw new InvalidOperationException(validation);
    foreach (var output in new[] { 0, 1, 3 })
    {
        Require(ex, output, valid);
        Require(uncheckedExport, output, true);
    }
    Console.WriteLine($"Both plugins passed. Checked export: {validation}");
}

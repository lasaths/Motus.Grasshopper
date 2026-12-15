namespace Motus.Gh2.Migration;

internal static class SavedPins
{
    internal const string JointState = "380f17c2-5d5f-4f77-a251-8309f25ef61e";
    internal const string Plan = "8bb0bae3-527f-4e80-a8a4-c8a88b7276de";
    internal const string Move = "7c4e9a2f-1b3d-4e8a-9f6c-2d8b5a7e9c31";

    // GH1 removes pins when the menu mode changes. GH2 keeps all of them at fixed indices.
    internal static (int Source, int Target)[] Map(string component, IEnumerable<string> names)
    {
        string[] targets = component switch
        {
            JointState => ["Joints", "Robot"],
            Plan => ["Robot", "Goal", "Start", "Step", "Collision", "Group", "Attach", "RrtSettings"],
            Move => ["Type", "Goal", "Blend", "ToolState", "Step", "Via", "Samples", "Duration"],
            _ => throw new ArgumentException("Unknown component.", nameof(component))
        };
        var used = new HashSet<int>();
        var pairs = names.Select((name, index) =>
        {
            int target = Array.FindIndex(targets, t => string.Equals(t, name, StringComparison.OrdinalIgnoreCase));
            if (target < 0 || !used.Add(target))
                throw new InvalidOperationException($"Unsupported or duplicate GH1 input {index + 1} ({name}).");
            return (index, target);
        }).ToArray();
        if (!used.Contains(0))
            throw new InvalidOperationException($"Missing GH1 input {targets[0]}.");
        return pairs;
    }
}

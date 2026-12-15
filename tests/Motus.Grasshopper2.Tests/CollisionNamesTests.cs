using Motus.Gh2.Support;

namespace Motus.Grasshopper2.Tests;

public class CollisionNamesTests
{
    private static readonly Guid Id = Guid.Parse("abcd1234-0000-0000-0000-000000000000");

    [Theory]
    [InlineData(null)]
    [InlineData("")]
    [InlineData("   ")]
    [InlineData("sphere")]
    public void MissingBlankOrDefault_GetsInstanceSuffix(string? name) =>
        Assert.Equal("sphere_abcd", CollisionNames.Resolve(name, "sphere", Id));

    [Fact]
    public void UserName_IsKept() =>
        Assert.Equal("table", CollisionNames.Resolve("table", "sphere", Id));
}

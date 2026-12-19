using Motus.Core;
using Motus.GH.Preview;

namespace Motus.Grasshopper2.Tests;

public class AttachmentPlaybackTests
{
    [Fact]
    public void RepeatedPickupAndConcurrentPayloadsAreStableWhenScrubbingBackwards()
    {
        AttachedBody Body(string id) => new(id, Frame.Identity, CollisionObject.Sphere(id, Frame.Identity, .01), id);
        var spans = new[] {
            new AttachTimeSpan(3, 5, new[] { Body("part") }, new Frame(1, 0, 0)),
            new AttachTimeSpan(1, 2, new[] { Body("part") }, Frame.Identity),
            new AttachTimeSpan(1, 6, new[] { Body("other") })
        };
        (int Span, int Body, bool Released)[] At(double t) => AttachmentPlayback.At(spans, t,
            s => s.StartSeconds, s => s.EndSeconds, s => s.ReleaseWorldPose.HasValue, s => s.Bodies).ToArray();
        Assert.Equal(2, At(5).Length);
        Assert.Contains((0, 0, true), At(5));
        Assert.Contains((2, 0, false), At(6));
        Assert.Contains((0, 0, false), At(3));
        Assert.Contains((1, 0, true), At(2));
        Assert.Equal(2, At(1).Count(s => !s.Released));
        Assert.Empty(At(0));
    }
}

using System.Numerics;
using Navex.Core.Geometry;
using Navex.Core.Plan;

namespace Navex.Tests;

public sealed class GeometryTests
{
    [Fact]
    public void AabbRoundTripsThroughBinaryStream()
    {
        var bounds = new AABB(new(-1.5f, 2f, 3.25f), new(4f, 5.5f, 6f));

        using var stream = new MemoryStream();
        using (var writer = new BinaryWriter(stream, System.Text.Encoding.UTF8, true))
            bounds.Write(writer);

        stream.Position = 0;
        using var reader   = new BinaryReader(stream, System.Text.Encoding.UTF8, true);
        var       restored = AABB.Read(reader);

        Assert.Equal(bounds.Min, restored.Min);
        Assert.Equal(bounds.Max, restored.Max);
    }

    [Fact]
    public void AngleNormalizesOutsidePrincipalRange()
    {
        var wrapped = new Angle((3f * MathF.PI) + 0.5f).Normalized();

        Assert.InRange(wrapped.Rad, -MathF.PI, MathF.PI);
        Assert.Equal(0.5f - MathF.PI, wrapped.Rad, 0.00001f);
    }

    [Fact]
    public void MatrixTransformsCoordinate()
    {
        var transform = new Matrix4x3
        (
            new(2f, 0f, 0f),
            new(0f, 3f, 0f),
            new(0f, 0f, 4f),
            new(1f, 2f, 3f)
        );

        var result = transform.TransformCoordinate(new Vector3(1f, 1f, 1f));

        Assert.Equal(new Vector3(3f, 5f, 7f), result);
        Assert.Equal(new Vector3(1f, 2f, 3f), Matrix4x3.Identity.TransformCoordinate(new Vector3(1f, 2f, 3f)));
    }

    [Fact]
    public void AirborneJumpTargetDoesNotSteerIntoFollowingJumpStep()
    {
        NavigationStep[] backToBack =
        [
            new(NavigationActionKind.Jump, new(0f, 0f, 0f), new(2f, 1f, 0f), 0f),
            new(NavigationActionKind.Jump, new(2f, 1f, 0f), new(4f, 2f, 0f), 0f)
        ];

        Assert.True(WaypointProgressionMath.TryResolveAirborneJumpTarget(backToBack, 0, new(1f, 1.2f, 0f), out var target1));
        Assert.Equal(new Vector3(2f, 1f, 0f), target1);
        Assert.False(WaypointProgressionMath.TryResolveAirborneJumpTarget(backToBack, 0, new(2.5f, 1.2f, 0f), out _));

        NavigationStep[] spaced =
        [
            new(NavigationActionKind.Jump, new(0f, 0f, 0f), new(2f, 1f, 0f), 0f),
            new(NavigationActionKind.Walk, new(2f, 1f, 0f), new(3f, 1f, 0f), 0f),
            new(NavigationActionKind.Jump, new(3f, 1f, 0f), new(5f, 2f, 0f), 0f)
        ];

        Assert.True(WaypointProgressionMath.TryResolveAirborneJumpTarget(spaced, 0, new(2.2f, 1.2f, 0f), out var target2));
        Assert.Equal(new Vector3(3f, 1f, 0f), target2);
        Assert.False(WaypointProgressionMath.TryResolveAirborneJumpTarget(spaced, 0, new(3.5f, 1.2f, 0f), out _));
    }

    [Fact]
    public void FlatJumpTakeoffZoneAcceptsApproachAndRejectsLateralOrNearEnd()
    {
        var start = new Vector3(0f, 0f, 0f);
        var end   = new Vector3(4f, 0.3f, 0f);

        Assert.True(WaypointProgressionMath.IsWithinFlatJumpTakeoffZone(new(0.5f, 0f, 0.8f), start, end));
        Assert.True(WaypointProgressionMath.IsWithinFlatJumpTakeoffZone(new(2.0f, 0f, 0.4f), start, end));
        Assert.False(WaypointProgressionMath.IsWithinFlatJumpTakeoffZone(new(2.0f, 0f, 2.0f), start, end));
        Assert.False(WaypointProgressionMath.IsWithinFlatJumpTakeoffZone(new(3.6f, 0f, 0.0f), start, end));
        Assert.False(WaypointProgressionMath.IsWithinFlatJumpTakeoffZone(new(-2.0f, 0f, 0.0f), start, end));
    }
}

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

    [Fact]
    public void JumpLaunchWindowStaysValidAcrossFootMountAndNarrowHighLedge()
    {
        // 步行 6 m/s，1.2m 高差
        Assert.True(WaypointProgressionMath.TryComputeJumpLaunchWindow(1.2f, 6f, 6f, 1.5f, out var footWin));
        Assert.True(footWin.MinDist <= footWin.PreferredLaunchMax);
        Assert.True(footWin.PreferredLaunchMax <= footWin.MaxDist);
        Assert.True(footWin.RunUpBackDist > footWin.PreferredLaunchMax);

        // 坐骑 9 m/s，1.5m 高差
        Assert.True(WaypointProgressionMath.TryComputeJumpLaunchWindow(1.5f, 9f, 9f, 1.8f, out var mountWin));
        Assert.True(mountWin.MinDist <= mountWin.PreferredLaunchMax);
        Assert.True(mountWin.PreferredLaunchMax <= mountWin.MaxDist);
        Assert.True(mountWin.RunUpBackDist > mountWin.PreferredLaunchMax);

        // 极限窄窗口：坐骑 9 m/s，1.79m 高差（窗口宽度 < 0.35m）
        Assert.True(WaypointProgressionMath.TryComputeJumpLaunchWindow(1.79f, 9f, 9f, 3.0f, out var extremeWin));
        Assert.True(extremeWin.MinDist <= extremeWin.PreferredLaunchMax);
        Assert.True(extremeWin.PreferredLaunchMax <= extremeWin.MaxDist);
        Assert.True(extremeWin.RunUpBackDist > extremeWin.PreferredLaunchMax);
    }

    [Fact]
    public void PreAdvanceIntoJumpStepTriggersEarlyOnApproachAndRejectsInvalidStates()
    {
        var walk15 = new NavigationStep(NavigationActionKind.Walk, new(-6f, 0f, 0f), new(0f, 0f, 0f), 0f);
        var jump15 = new NavigationStep(NavigationActionKind.Jump, new(0f, 0f, 0f), new(1.8f, 1.5f, 0f), 0f);

        // 9 m/s 坐骑接近 1.5m 台阶：尚未到 jump.Start 即可提前切换
        Assert.True(WaypointProgressionMath.ShouldPreAdvanceIntoJumpStep(new(-1.0f, 0f, 0f), walk15, jump15, 9f));

        // 9 m/s 坐骑接近 1.7m 高台阶（jump.Start 距 jump.End 约 2.8m，在起跳窗口附近提前切换）
        var walk17 = new NavigationStep(NavigationActionKind.Walk, new(-8f, 0f, 0f), new(0f, 0f, 0f), 0f);
        var jump17 = new NavigationStep(NavigationActionKind.Jump, new(0f, 0f, 0f), new(2.8f, 1.7f, 0f), 0f);
        Assert.True(WaypointProgressionMath.ShouldPreAdvanceIntoJumpStep(new(-0.8f, 0f, 0f), walk17, jump17, 9f));

        // 距离过远 -> 不提前切换
        Assert.False(WaypointProgressionMath.ShouldPreAdvanceIntoJumpStep(new(-5.5f, 0f, 0f), walk15, jump15, 9f));

        // 横向偏离走廊 -> 不提前切换
        Assert.False(WaypointProgressionMath.ShouldPreAdvanceIntoJumpStep(new(-1.0f, 0f, 2.0f), walk15, jump15, 9f));

        // 从侧面/反方向接近 -> 不提前切换
        Assert.False(WaypointProgressionMath.ShouldPreAdvanceIntoJumpStep(new(2.5f, 0f, 0f), walk15, jump15, 9f));

        // 上坡接近期间 deltaY 暂时超出 JUMP_HEIGHT -> 不提前切换
        Assert.False(WaypointProgressionMath.ShouldPreAdvanceIntoJumpStep(new(-1.0f, -0.5f, 0f), walk15, jump15, 9f));
    }

    [Fact]
    public void PostJumpAdvanceHandlesTriangularHillDownhillOvershootAndRejectsFalls()
    {
        NavigationStep[] hillSteps =
        [
            new(NavigationActionKind.Jump, new(0f, 0f, 0f),  new(2f, 1.5f, 0f),  0f),
            new(NavigationActionKind.Walk, new(2f, 1.5f, 0f), new(14f, -3.5f, 0f), 0f),
            new(NavigationActionKind.Walk, new(14f, -3.5f, 0f), new(24f, -3.5f, 0f), 0.25f)
        ];

        // 1. 三角小山越顶后滑到下坡中段（距山顶 7m、低于山顶 3.3m，且低于线性弦高）-> 前进到下坡 Walk 段
        Assert.True(WaypointProgressionMath.TryResolvePostJumpAdvanceIndex(hillSteps, 0, new(9f, -1.8f, 0.5f), new(8f, -1.2f, 0.4f), 0.35f, out var midSlopeIdx));
        Assert.Equal(1, midSlopeIdx);

        // 2. 越过整段下坡落到平地（距山顶 14m）-> 直接推进到下一段平地 Walk
        Assert.True(WaypointProgressionMath.TryResolvePostJumpAdvanceIndex(hillSteps, 0, new(16f, -3.5f, 0.2f), new(14f, -3.4f, 0.1f), 0.35f, out var flatIdx));
        Assert.Equal(2, flatIdx);

        // 3. 起跳侧失败（仍在 jump.End 后方且低于山顶）-> 不推进
        Assert.False(WaypointProgressionMath.TryResolvePostJumpAdvanceIndex(hillSteps, 0, new(0.8f, 0.2f, 0f), new(0.5f, 0.2f, 0f), 0.35f, out _));

        // 4. 平桥坠落（低于桥面 4.5m）-> 不推进
        NavigationStep[] bridgeSteps =
        [
            new(NavigationActionKind.Jump, new(0f, 0f, 0f),   new(2f, 1.0f, 0f),  0f),
            new(NavigationActionKind.Walk, new(2f, 1.0f, 0f), new(14f, 1.0f, 0f), 0f),
            new(NavigationActionKind.Walk, new(14f, 1.0f, 0f), new(22f, 1.0f, 0f), 0.25f)
        ];
        Assert.False(WaypointProgressionMath.TryResolvePostJumpAdvanceIndex(bridgeSteps, 0, new(7f, -3.5f, 0f), new(6f, -3.0f, 0f), 0.35f, out _));

        // 5. 不越过后续的 Jump 步骤
        NavigationStep[] chainedJumps =
        [
            new(NavigationActionKind.Jump, new(0f, 0f, 0f),  new(2f, 1.5f, 0f),  0f),
            new(NavigationActionKind.Walk, new(2f, 1.5f, 0f), new(5f, 1.5f, 0f), 0f),
            new(NavigationActionKind.Jump, new(5f, 1.5f, 0f), new(7f, 3.0f, 0f), 0f),
            new(NavigationActionKind.Walk, new(7f, 3.0f, 0f), new(12f, 3.0f, 0f), 0.25f)
        ];
        Assert.True(WaypointProgressionMath.TryResolvePostJumpAdvanceIndex(chainedJumps, 0, new(6f, 1.5f, 0f), new(5.5f, 1.5f, 0f), 0.35f, out var chainIdx));
        Assert.True(chainIdx <= 2);
    }
}

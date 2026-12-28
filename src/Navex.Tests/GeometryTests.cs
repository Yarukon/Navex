using System.Numerics;
using Navex.Core.Geometry;
using Navex.Core.Plan;
using Navex.Core.World;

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

    [Fact]
    public void JumpLaunchWindowShiftsByWindupLatencyAndScalesRunUpWithAcceleration()
    {
        const float DELTA_Y  = 1.2f;
        const float LINK_LEN = 1.5f;

        foreach (var fps in new[] { 30f, 60f, 144f })
        {
            var dt      = 1f / fps;
            var speed   = 9f;
            var latency = WorldCharacterPhysics.ComputeJumpTakeoffLatency(dt);
            Assert.True(WorldCharacterPhysics.TryComputeJumpTakeoffDistanceWindow(DELTA_Y, speed, out var airMin, out var airMax));
            Assert.True(WaypointProgressionMath.TryComputeJumpLaunchWindow(DELTA_Y, speed, speed, LINK_LEN, out var win, float.PositiveInfinity, dt, WorldCharacterPhysics.MOUNT_ACCELERATION));

            Assert.Equal(airMin + (speed * latency), win.MinDist, 4);
            Assert.Equal(airMax + (speed * latency), win.MaxDist, 4);
        }

        const float SIXTY_FPS_DT = 1f / 60f;
        Assert.True(WaypointProgressionMath.TryComputeJumpLaunchWindow(DELTA_Y, 6f,  6f,  LINK_LEN, out var footWin,  float.PositiveInfinity, SIXTY_FPS_DT, WorldCharacterPhysics.GROUND_ACCELERATION));
        Assert.True(WaypointProgressionMath.TryComputeJumpLaunchWindow(DELTA_Y, 10f, 10f, LINK_LEN, out var mountWin, float.PositiveInfinity, SIXTY_FPS_DT, WorldCharacterPhysics.MOUNT_ACCELERATION));

        var footBackMargin  = footWin.RunUpBackDist  - footWin.PreferredLaunchMax;
        var mountBackMargin = mountWin.RunUpBackDist - mountWin.PreferredLaunchMax;
        var mountAccelDist  = WorldCharacterPhysics.ComputeGroundAccelerationDistance(10f, WorldCharacterPhysics.MOUNT_ACCELERATION);

        Assert.True(mountBackMargin > footBackMargin);
        Assert.True(mountBackMargin >= mountAccelDist);
    }

    [Fact]
    public void ControlledStandingJumpLandsConsistentlyAcrossFrameRates()
    {
        const float DELTA_Y       = 0.69f;
        const float DIST_XZ       = 2.0f;
        const float LANDING_DEPTH = 0.62f;

        Assert.True(WorldCharacterPhysics.TryComputeJumpClearanceTimeWindow(DELTA_Y, out _, out var fallTime));

        foreach (var fps in new[] { 30f, 60f, 120f, 144f })
        {
            var dt = 1f / fps;
            Assert.True
            (
                WaypointProgressionMath.TryComputeControlledStandingJump
                (
                    DELTA_Y,
                    DIST_XZ,
                    LANDING_DEPTH,
                    WorldCharacterPhysics.MOVE_SPEED,
                    WorldCharacterPhysics.GROUND_ACCELERATION,
                    dt,
                    out _,
                    out var triggerSpeed,
                    out _
                )
            );

            // Simulate FFXIV acceleration (30 m/s^2) and 0.0664s windup quantized to frame dt.
            var speed         = 0f;
            var pos           = 0f;
            var triggered     = false;
            var windupElapsed = 0f;

            for (var i = 0; i < 600; ++i)
            {
                speed = MathF.Min(WorldCharacterPhysics.MOVE_SPEED, speed + (WorldCharacterPhysics.GROUND_ACCELERATION * dt));
                pos  += speed * dt;

                if (!triggered && speed >= triggerSpeed)
                {
                    triggered     = true;
                    windupElapsed = 0f;
                }
                else if (triggered)
                {
                    windupElapsed += dt;

                    if (windupElapsed >= WorldCharacterPhysics.JUMP_WINDUP_SECONDS)
                        break;
                }
            }

            Assert.True(triggered);
            var landingPos = pos + (speed * fallTime);
            Assert.InRange(landingPos, DIST_XZ - WorldCharacterPhysics.COLLISION_SPHERE_RADIUS, DIST_XZ + LANDING_DEPTH + 0.25f);
        }

        // RP-walk speed/accel cannot reach the 2.0m wall cleanly and should be rejected.
        Assert.False
        (
            WaypointProgressionMath.TryComputeControlledStandingJump
            (
                DELTA_Y,
                DIST_XZ,
                LANDING_DEPTH,
                2.4f,
                WorldCharacterPhysics.WALK_ACCELERATION,
                1f / 60f,
                out _,
                out _,
                out _
            )
        );
    }

    [Fact]
    public void NarrowLandingPullsPreferredLaunchBackToCenterOfDepth()
    {
        const float DELTA_Y       = 1.52f;
        const float SPEED         = 6.0f;
        const float LINK_LEN      = 3.0f;
        const float LANDING_DEPTH = 0.53f;

        Assert.True(WaypointProgressionMath.TryComputeJumpLaunchWindow(DELTA_Y, SPEED, SPEED, LINK_LEN, out var win, LANDING_DEPTH));
        Assert.True(WaypointProgressionMath.TryComputeJumpLaunchWindow(DELTA_Y, SPEED, SPEED, LINK_LEN, out var unaware));

        Assert.True(win.IsNarrowLanding);
        Assert.InRange(win.MaxDist - win.PreferredLaunchMax, 0f, 0.30f);
        Assert.True(unaware.MaxDist - unaware.PreferredLaunchMax > 0.50f);
    }

    [Fact]
    public void NearApexFootJumpWindowRemainsValidUpToJumpHeight()
    {
        Assert.True(WaypointProgressionMath.TryComputeJumpLaunchWindow(1.79f, 6.0f, 6.0f, 2.0f, out var nearApex));
        Assert.True(nearApex.MinDist < nearApex.MaxDist);
        Assert.False(WaypointProgressionMath.TryComputeJumpLaunchWindow(1.85f, 6.0f, 6.0f, 2.0f, out _));
    }

    [Fact]
    public void HighNarrowPegUsesControlledStandingJumpUpToClearanceSpeed()
    {
        const float DELTA_Y       = 1.74f;
        const float DIST_XZ       = 2.04f;
        const float LANDING_DEPTH = 0.52f;

        Assert.True
        (
            WaypointProgressionMath.TryComputeControlledStandingJump
            (
                DELTA_Y,
                DIST_XZ,
                LANDING_DEPTH,
                WorldCharacterPhysics.MOVE_SPEED,
                WorldCharacterPhysics.GROUND_ACCELERATION,
                1f / 60f,
                out var liftoffSpeed,
                out var triggerSpeed,
                out var expectedTravel
            )
        );
        Assert.True(liftoffSpeed > 4.0f, $"Expected liftoffSpeed > 4.0, got {liftoffSpeed}");
        Assert.True(triggerSpeed > 0.5f, $"Expected triggerSpeed > 0.5, got {triggerSpeed}");
        Assert.InRange(expectedTravel, DIST_XZ - 0.10f, DIST_XZ + LANDING_DEPTH);
    }

    [Fact]
    public void FlatAndSmallDeltaYNarrowJumpUsesControlledStandingJump()
    {
        foreach (var fps in new[] { 30f, 60f })
        {
            Assert.True
            (
                WaypointProgressionMath.TryComputeControlledStandingJump
                (
                    0.20003f,
                    2.57f,
                    0.03f,
                    WorldCharacterPhysics.MOVE_SPEED,
                    WorldCharacterPhysics.GROUND_ACCELERATION,
                    1f / fps,
                    out _,
                    out _,
                    out var expectedTravel
                )
            );
            Assert.InRange(expectedTravel, 2.35f, 2.85f);
        }

        Assert.True
        (
            WaypointProgressionMath.TryComputeControlledStandingJump
            (
                0f,
                2.50f,
                0.30f,
                WorldCharacterPhysics.MOVE_SPEED,
                WorldCharacterPhysics.GROUND_ACCELERATION,
                1f / 60f,
                out _,
                out _,
                out var flatTravel
            )
        );
        Assert.InRange(flatTravel, 2.15f, 3.05f);
    }

    [Fact]
    public void NearApexManualPegJumpUsesControlledStandingJumpAt30And60Fps()
    {
        const float DELTA_Y       = 1.799988f;
        const float DIST_XZ       = 1.79657f;
        const float LANDING_DEPTH = 0.24f;

        foreach (var fps in new[] { 30f, 60f })
        {
            Assert.True
            (
                WaypointProgressionMath.TryComputeControlledStandingJump
                (
                    DELTA_Y,
                    DIST_XZ,
                    LANDING_DEPTH,
                    WorldCharacterPhysics.MOVE_SPEED,
                    WorldCharacterPhysics.GROUND_ACCELERATION,
                    1f / fps,
                    out _,
                    out _,
                    out var expectedTravel
                )
            );
            Assert.InRange(expectedTravel, DIST_XZ - 0.15f, DIST_XZ + LANDING_DEPTH + 0.25f);
        }
    }

    [Fact]
    public void LiveStandingAccelerateLaunchesOnOptimalFrameForKuganeL1ToL2()
    {
        const float DELTA_Y       = 0.20003f;
        const float START_DIST_XZ = 2.55f;
        const float BACK_DEPTH    = 0.65f;
        const float FORWARD_DEPTH = 0.03f;

        Assert.True(WorldCharacterPhysics.TryComputeJumpLandingTimeWindow(DELTA_Y, out _, out var fallTime));

        foreach (var fps in new[] { 30f, 38f, 60f, 120f })
        {
            var dt            = 1f / fps;
            var speed         = 0f;
            var pos           = 0f;
            var triggered     = false;
            var triggerSpeed  = 0f;
            var windupElapsed = 0f;

            for (var i = 0; i < 600; ++i)
            {
                if (!triggered)
                {
                    Assert.True
                    (
                        WaypointProgressionMath.TryEvaluateStandingAccelerateFrame
                        (
                            DELTA_Y,
                            START_DIST_XZ - pos,
                            BACK_DEPTH,
                            FORWARD_DEPTH,
                            speed,
                            WorldCharacterPhysics.MOVE_SPEED,
                            WorldCharacterPhysics.GROUND_ACCELERATION,
                            dt,
                            out var decision,
                            out _
                        )
                    );
                    Assert.NotEqual(StandingAccelerateDecision.Overshot, decision);

                    if (decision == StandingAccelerateDecision.LaunchNow)
                    {
                        triggered     = true;
                        triggerSpeed  = speed;
                        windupElapsed = 0f;
                    }
                }

                speed = MathF.Min(WorldCharacterPhysics.MOVE_SPEED, speed + (WorldCharacterPhysics.GROUND_ACCELERATION * dt));
                pos  += speed * dt;

                if (triggered)
                {
                    windupElapsed += dt;

                    if (windupElapsed >= WorldCharacterPhysics.JUMP_WINDUP_SECONDS)
                        break;
                }
            }

            Assert.True(triggered);

            if (fps == 38f)
                Assert.True(triggerSpeed <= 1.5f, $"Expected triggerSpeed <= 1.5 at 38 FPS, got {triggerSpeed}");

            var landingPos = pos + (speed * fallTime);
            Assert.InRange(landingPos, START_DIST_XZ - BACK_DEPTH, START_DIST_XZ + FORWARD_DEPTH + 0.15f);
        }
    }

    [Fact]
    public void StandingAccelerateAvoids30FpsWindupBoundaryCliff()
    {
        const float DELTA_Y       = 0.20003f;
        const float BACK_DEPTH    = 0.44f;
        const float FORWARD_DEPTH = 0.03f;
        const float DT            = 1f / 30f;

        // 04:24 log scenario: at dist=2.87m and speed=2.0 m/s, 33.2ms cliff jumps 4.0 -> 5.0 m/s.
        Assert.True
        (
            WaypointProgressionMath.TryEvaluateStandingAccelerateFrame
            (
                DELTA_Y,
                2.87f,
                BACK_DEPTH,
                FORWARD_DEPTH,
                2.0f,
                WorldCharacterPhysics.MOVE_SPEED,
                WorldCharacterPhysics.GROUND_ACCELERATION,
                DT,
                out var cliffDecision,
                out _
            )
        );
        Assert.Equal(StandingAccelerateDecision.Overshot, cliffDecision);

        // One frame earlier (dist=2.937m, speed=1.0 m/s), launching keeps both 2- and 3-frame outcomes on L2.
        const float START_DIST = 2.937f;
        Assert.True
        (
            WaypointProgressionMath.TryEvaluateStandingAccelerateFrame
            (
                DELTA_Y,
                START_DIST,
                BACK_DEPTH,
                FORWARD_DEPTH,
                1.0f,
                WorldCharacterPhysics.MOVE_SPEED,
                WorldCharacterPhysics.GROUND_ACCELERATION,
                DT,
                out var safeDecision,
                out _
            )
        );
        Assert.Equal(StandingAccelerateDecision.LaunchNow, safeDecision);

        Assert.True(WorldCharacterPhysics.TryComputeJumpLandingTimeWindow(DELTA_Y, out _, out var fallTime));
        var speed         = 1.0f;
        var pos           = 0f;
        var windupElapsed = 0f;

        foreach (var frameDt in new[] { 0.03310f, 0.03310f, 0.03380f, 0.03333f })
        {
            speed = MathF.Min(WorldCharacterPhysics.MOVE_SPEED, speed + (WorldCharacterPhysics.GROUND_ACCELERATION * frameDt));
            pos  += speed * frameDt;
            windupElapsed += frameDt;

            if (windupElapsed >= WorldCharacterPhysics.JUMP_WINDUP_SECONDS)
                break;
        }

        var landingPos = pos + (speed * fallTime);
        Assert.InRange(landingPos, START_DIST - BACK_DEPTH - 0.35f, START_DIST + FORWARD_DEPTH + 0.15f);
    }

    [Fact]
    public void RunningJumpWindowAccountsForWindupAccelerationOn0522RailingCase()
    {
        const float DELTA_Y       = 1.486636f;
        const float LAUNCH_SPEED  = 5.33f;
        const float MAX_SPEED     = 6.0f;
        const float LINK_LEN      = 3.123f;
        const float LANDING_DEPTH = 0.35f;
        const float DT            = 0.0291f;
        const float ACCEL         = WorldCharacterPhysics.GROUND_ACCELERATION;

        Assert.True
        (
            WaypointProgressionMath.TryComputeJumpLaunchWindow
            (
                DELTA_Y,
                LAUNCH_SPEED,
                MAX_SPEED,
                LINK_LEN,
                out var win,
                LANDING_DEPTH,
                DT,
                ACCEL,
                MAX_SPEED
            )
        );
        Assert.True(win.RunUpMinDist > 2.64f, $"Expected RunUpMinDist > 2.64m to prevent 05:22 overshoot, got {win.RunUpMinDist:F3}");

        var predictedTravel = WaypointProgressionMath.EstimateRunningJumpTravel(DELTA_Y, LAUNCH_SPEED, DT, MAX_SPEED, ACCEL);
        Assert.InRange(predictedTravel, 3.45f, 3.70f);

        // From a 3.185m start at rest, accelerating to 70% maxSpeed consumes enough distance to drop below RunUpMinDist.
        var minNormalSpeed   = MAX_SPEED * 0.70f;
        var accelToMinNormal = (minNormalSpeed * minNormalSpeed) / (2f * ACCEL);
        Assert.True(3.185f - accelToMinNormal < win.RunUpMinDist);

        // From a 4.40m far start at rest, full-speed acceleration leaves room above RunUpMinDist.
        var accelToMax = WorldCharacterPhysics.ComputeGroundAccelerationDistance(MAX_SPEED, ACCEL);
        Assert.True(4.40f - accelToMax > win.RunUpMinDist);
    }

    [Fact]
    public void StandingAccelerateHandlesKuganeAEndRoofEaveAt30And60Fps()
    {
        const float DELTA_Y       = 1.774665f;
        const float START_DIST_XZ = 1.247f;
        const float BACK_DEPTH    = 0f;
        const float FORWARD_DEPTH = 0.45f;

        foreach (var fps in new[] { 30f, 60f })
        {
            var dt = 1f / fps;
            Assert.True
            (
                WaypointProgressionMath.TryComputeControlledStandingJump
                (
                    DELTA_Y,
                    START_DIST_XZ,
                    FORWARD_DEPTH,
                    WorldCharacterPhysics.MOVE_SPEED,
                    WorldCharacterPhysics.GROUND_ACCELERATION,
                    dt,
                    out _,
                    out _,
                    out _
                )
            );

            var speed     = 0f;
            var pos       = 0f;
            var triggered = false;

            for (var i = 0; i < 600; ++i)
            {
                Assert.True
                (
                    WaypointProgressionMath.TryEvaluateStandingAccelerateFrame
                    (
                        DELTA_Y,
                        START_DIST_XZ - pos,
                        BACK_DEPTH,
                        FORWARD_DEPTH,
                        speed,
                        WorldCharacterPhysics.MOVE_SPEED,
                        WorldCharacterPhysics.GROUND_ACCELERATION,
                        dt,
                        out var decision,
                        out _
                    )
                );
                Assert.NotEqual(StandingAccelerateDecision.Overshot, decision);

                if (decision == StandingAccelerateDecision.LaunchNow)
                {
                    triggered = true;
                    break;
                }

                speed = MathF.Min(WorldCharacterPhysics.MOVE_SPEED, speed + (WorldCharacterPhysics.GROUND_ACCELERATION * dt));
                pos  += speed * dt;
            }

            Assert.True(triggered, $"Expected LaunchNow without Overshot at {fps} FPS");
        }
    }

    [Fact]
    public void StandingAccelerateBlocks20FpsOvershootAndUsesLowFpsMoveStepCap()
    {
        const float DELTA_Y       = 0.20003f;
        const float BACK_DEPTH    = 0.45f;
        const float FORWARD_DEPTH = 0.03f;
        const float MAX_SPEED     = WorldCharacterPhysics.MOVE_SPEED;
        const float ACCEL         = WorldCharacterPhysics.GROUND_ACCELERATION;

        // 05:46 20 FPS: at dist=2.905m from rest, current frame falls short (~2.25m) while next frame already overshoots (~3.41m > 3.11m).
        Assert.True
        (
            WaypointProgressionMath.TryEvaluateStandingAccelerateFrame
            (
                DELTA_Y,
                2.905f,
                BACK_DEPTH,
                FORWARD_DEPTH,
                0f,
                MAX_SPEED,
                ACCEL,
                0.0501f,
                out var preOvershotDecision,
                out _,
                out var preDiag
            )
        );
        Assert.Equal(StandingAccelerateDecision.NoFeasibleFrame, preOvershotDecision);
        Assert.True(preDiag.TravelNow < preDiag.MinLandNow);
        Assert.True(preDiag.TravelNext > preDiag.MaxLandNow);

        Assert.True
        (
            WaypointProgressionMath.TryEvaluateStandingAccelerateFrame
            (
                DELTA_Y,
                2.83f,
                BACK_DEPTH,
                FORWARD_DEPTH,
                1.50f,
                MAX_SPEED,
                ACCEL,
                0.0501f,
                out var overshotDecision,
                out _
            )
        );
        Assert.Equal(StandingAccelerateDecision.Overshot, overshotDecision);

        // 05:43 35 FPS successful standing jump stays LaunchNow.
        Assert.True
        (
            WaypointProgressionMath.TryEvaluateStandingAccelerateFrame
            (
                DELTA_Y,
                2.75f,
                BACK_DEPTH,
                FORWARD_DEPTH,
                0.85f,
                MAX_SPEED,
                ACCEL,
                0.0286f,
                out var okDecision,
                out _
            )
        );
        Assert.Equal(StandingAccelerateDecision.LaunchNow, okDecision);

        // 06:49 10 FPS: airborne horizontal step is also capped by 0.083s plus post-windup horizontal roll.
        Assert.True
        (
            WaypointProgressionMath.TryEvaluateStandingAccelerateFrame
            (
                DELTA_Y,
                2.890f,
                BACK_DEPTH,
                FORWARD_DEPTH,
                0f,
                MAX_SPEED,
                ACCEL,
                0.100f,
                out var tenFpsNoFrame,
                out _,
                out var tenFpsDiag
            )
        );
        Assert.Equal(StandingAccelerateDecision.NoFeasibleFrame, tenFpsNoFrame);
        Assert.InRange(tenFpsDiag.TravelNow, 2.00f, 2.20f);

        Assert.True
        (
            WaypointProgressionMath.TryEvaluateStandingAccelerateFrame
            (
                DELTA_Y,
                2.62f,
                BACK_DEPTH,
                FORWARD_DEPTH,
                MAX_SPEED,
                MAX_SPEED,
                ACCEL,
                0.100f,
                out var tenFpsOvershot,
                out _
            )
        );
        Assert.Equal(StandingAccelerateDecision.Overshot, tenFpsOvershot);

        Assert.True
        (
            WaypointProgressionMath.TryEvaluateStandingAccelerateFrame
            (
                DELTA_Y,
                2.20f,
                BACK_DEPTH,
                FORWARD_DEPTH,
                0f,
                MAX_SPEED,
                ACCEL,
                0.100f,
                out var tenFpsLaunch,
                out var tenFpsTravel
            )
        );
        Assert.Equal(StandingAccelerateDecision.LaunchNow, tenFpsLaunch);
        Assert.InRange(tenFpsTravel, 2.00f, 2.20f);
    }

    [Fact]
    public void TenFpsStandingJumpFromRailingToKuganeL1LaunchesNow()
    {
        const float MAX_SPEED = WorldCharacterPhysics.MOVE_SPEED;
        const float ACCEL     = WorldCharacterPhysics.GROUND_ACCELERATION;

        // Case 1 (06:59:35 / 06:50:06): dist=1.76m, deltaY=1.70m, dt=100ms
        Assert.True
        (
            WaypointProgressionMath.TryEvaluateStandingAccelerateFrame
            (
                1.70f,
                1.76f,
                0.33f,
                0.20f,
                0f,
                MAX_SPEED,
                ACCEL,
                0.100f,
                out var decision1,
                out var travel1
            )
        );
        Assert.Equal(StandingAccelerateDecision.LaunchNow, decision1);
        Assert.InRange(travel1, 1.43f, 1.60f);

        // Case 2 (06:59:58): dist=1.71m, deltaY=1.71m, dt=99.9ms
        Assert.True
        (
            WaypointProgressionMath.TryEvaluateStandingAccelerateFrame
            (
                1.71f,
                1.71f,
                0.33f,
                0.20f,
                0f,
                MAX_SPEED,
                ACCEL,
                0.0999f,
                out var decision2,
                out var travel2
            )
        );
        Assert.Equal(StandingAccelerateDecision.LaunchNow, decision2);
        Assert.InRange(travel2, 1.38f, 1.58f);
    }

    [Fact]
    public void WalkPrepStepUnlocksLowFpsStandingJumpForKuganeL1ToL2()
    {
        const float DELTA_Y       = 0.20003f;
        const float BACK_DEPTH    = 0.45f;
        const float FORWARD_DEPTH = 0.03f;
        const float MAX_SPEED     = WorldCharacterPhysics.MOVE_SPEED;
        const float RUN_ACCEL     = WorldCharacterPhysics.GROUND_ACCELERATION;
        const float WALK_ACCEL    = WorldCharacterPhysics.WALK_ACCELERATION;
        const float WALK_SPEED    = WorldCharacterPhysics.WALK_MOVE_SPEED;

        // 10 FPS (07:08): dist=3.02m across 98/100/102ms
        foreach (var dt in new[] { 0.098f, 0.100f, 0.102f })
        {
            Assert.True
            (
                WaypointProgressionMath.TryEvaluateStandingAccelerateFrame
                (
                    DELTA_Y,
                    3.02f,
                    BACK_DEPTH,
                    FORWARD_DEPTH,
                    0f,
                    MAX_SPEED,
                    RUN_ACCEL,
                    dt,
                    out var restDecision,
                    out _
                )
            );
            Assert.Equal(StandingAccelerateDecision.NoFeasibleFrame, restDecision);

            Assert.True
            (
                WaypointProgressionMath.TryEvaluateWalkPrepStep
                (
                    DELTA_Y,
                    3.02f,
                    BACK_DEPTH,
                    FORWARD_DEPTH,
                    0f,
                    MAX_SPEED,
                    RUN_ACCEL,
                    WALK_ACCEL,
                    WALK_SPEED,
                    dt,
                    out var prepMove,
                    out var postPrepTravel
                )
            );
            Assert.InRange(prepMove, 0.09f, 0.11f);
            Assert.InRange(prepMove + postPrepTravel, 2.63f, 3.15f);
        }

        // 20 FPS (05:46): dist=2.905m, dt=50.1ms
        Assert.True
        (
            WaypointProgressionMath.TryEvaluateStandingAccelerateFrame
            (
                DELTA_Y,
                2.905f,
                BACK_DEPTH,
                FORWARD_DEPTH,
                0f,
                MAX_SPEED,
                RUN_ACCEL,
                0.0501f,
                out var twentyRest,
                out _
            )
        );
        Assert.Equal(StandingAccelerateDecision.NoFeasibleFrame, twentyRest);
        Assert.True
        (
            WaypointProgressionMath.TryEvaluateWalkPrepStep
            (
                DELTA_Y,
                2.905f,
                BACK_DEPTH,
                FORWARD_DEPTH,
                0f,
                MAX_SPEED,
                RUN_ACCEL,
                WALK_ACCEL,
                WALK_SPEED,
                0.0501f,
                out var twentyPrep,
                out var twentyPost
            )
        );
        Assert.InRange(twentyPrep, 0.025f, 0.035f);
        Assert.InRange(twentyPrep + twentyPost, 2.60f, 2.95f);

        // 12 FPS: dist=2.90m, dt=1/12s
        Assert.True
        (
            WaypointProgressionMath.TryEvaluateWalkPrepStep
            (
                DELTA_Y,
                2.90f,
                BACK_DEPTH,
                FORWARD_DEPTH,
                0f,
                MAX_SPEED,
                RUN_ACCEL,
                WALK_ACCEL,
                WALK_SPEED,
                1f / 12f,
                out var twelvePrep,
                out var twelvePost
            )
        );
        Assert.InRange(twelvePrep + twelvePost, 2.60f, 3.10f);
    }

    [Fact]
    public void JumpLandingFailureClassifierHandlesSamePlatformRetrySecondFailureAndLowerFloor()
    {
        var start = new Vector3(-30.91f, 20.91f, -39.17f);
        var end   = new Vector3(-31.85f, 22.684814f, -40.15f);

        // 07:25 AEnd: fell back onto L4 inside platform bounds, first failure -> retry same platform.
        Assert.Equal
        (
            JumpLandingFailureOutcome.RetrySamePlatform,
            WaypointProgressionMath.EvaluateJumpLandingFailure
            (
                new Vector3(-31.44f, 20.91f, -39.74f),
                start,
                end,
                nextFailCount: 1,
                maxFailures: 1
            )
        );

        // Second consecutive failure on same platform -> repath.
        Assert.Equal
        (
            JumpLandingFailureOutcome.FailedRepath,
            WaypointProgressionMath.EvaluateJumpLandingFailure
            (
                new Vector3(-31.44f, 20.91f, -39.74f),
                start,
                end,
                nextFailCount: 2,
                maxFailures: 1
            )
        );

        // Fell to lower floor (intermediate height or ground) on first failure -> immediate repath.
        Assert.Equal
        (
            JumpLandingFailureOutcome.FailedRepath,
            WaypointProgressionMath.EvaluateJumpLandingFailure
            (
                new Vector3(-31.44f, 17.41f, -39.74f),
                start,
                end,
                nextFailCount: 1,
                maxFailures: 1
            )
        );
        Assert.Equal
        (
            JumpLandingFailureOutcome.FailedRepath,
            WaypointProgressionMath.EvaluateJumpLandingFailure
            (
                new Vector3(-31.44f, 0.0f, -39.74f),
                start,
                end,
                nextFailCount: 1,
                maxFailures: 1
            )
        );

        // Overshot past target end -> immediate overshot repath.
        Assert.Equal
        (
            JumpLandingFailureOutcome.OvershotRepath,
            WaypointProgressionMath.EvaluateJumpLandingFailure
            (
                new Vector3(-32.45f, 20.91f, -40.80f),
                start,
                end,
                nextFailCount: 1,
                maxFailures: 1
            )
        );
    }

    [Fact]
    public void DirectStandingLaunchSolverFindsKuganeAEnd10FpsRetryStance()
    {
        const float DELTA_Y       = 1.774665f;
        const float BACK_DEPTH    = 0f;
        const float FORWARD_DEPTH = 0.45f;
        const float LINK_LEN      = 1.370814f;
        const float CURRENT_DIST  = 0.58f;
        const float MAX_SPEED     = WorldCharacterPhysics.MOVE_SPEED;
        const float ACCEL         = WorldCharacterPhysics.GROUND_ACCELERATION;

        // Current fallback spot at 0.58m overshoots at rest.
        Assert.True
        (
            WaypointProgressionMath.TryEvaluateStandingAccelerateFrame
            (
                DELTA_Y,
                CURRENT_DIST,
                BACK_DEPTH,
                FORWARD_DEPTH,
                0f,
                MAX_SPEED,
                ACCEL,
                0.100f,
                out var fallbackDecision,
                out _
            )
        );
        Assert.Equal(StandingAccelerateDecision.Overshot, fallbackDecision);

        // Solver finds a direct rest-launch stance around 1.20-1.30m (well back from 0.58m).
        Assert.True
        (
            WaypointProgressionMath.TrySolveDirectStandingLaunchDistance
            (
                DELTA_Y,
                BACK_DEPTH,
                FORWARD_DEPTH,
                MAX_SPEED,
                ACCEL,
                0.100f,
                minAllowedDist: 0.75f,
                maxAllowedDist: LINK_LEN,
                out var targetDistXZ,
                out var expectedTravel
            )
        );
        Assert.InRange(targetDistXZ, 1.20f, 1.30f);
        Assert.InRange(expectedTravel, 1.30f, 1.45f);

        // Solved stance launches directly from rest across 98/100/102ms jitter.
        foreach (var dt in new[] { 0.098f, 0.100f, 0.102f })
        {
            Assert.True
            (
                WaypointProgressionMath.TryEvaluateStandingAccelerateFrame
                (
                    DELTA_Y,
                    targetDistXZ,
                    BACK_DEPTH,
                    FORWARD_DEPTH,
                    0f,
                    MAX_SPEED,
                    ACCEL,
                    dt,
                    out var decision,
                    out _
                )
            );
            Assert.Equal(StandingAccelerateDecision.LaunchNow, decision);
        }
    }

    [Fact]
    public void HeightLimitedStartApproachRejectsLowerFloorFall()
    {
        var stepStart = new Vector3(-52.53f, 45.31f, -70.40f);
        var stepEnd   = new Vector3(-49.70f, 47.11f, -70.40f);

        // Slightly below takeoff surface (0.15m) and horizontally away (0.50m) -> still on takeoff platform.
        Assert.True
        (
            WaypointProgressionMath.ShouldApproachJumpStartWhenHeightLimited
            (
                new Vector3(-53.03f, 45.16f, -70.40f),
                stepStart,
                stepEnd
            )
        );

        // Fell to lower floor (08:00/08:16: Y=40.80 vs 45.31) -> must not walk toward upper takeoff start.
        Assert.False
        (
            WaypointProgressionMath.ShouldApproachJumpStartWhenHeightLimited
            (
                new Vector3(-53.03f, 40.80f, -70.40f),
                stepStart,
                stepEnd
            )
        );
    }

    [Fact]
    public void RunAndLaunchAlignmentHoldsOnNarrowPlankTurnaroundAndReleasesWhenAligned()
    {
        const float DEG_TO_RAD   = MathF.PI / 180f;
        const float NORMAL_ALIGN = 38f * DEG_TO_RAD;
        const float NARROW_ALIGN = 10f * DEG_TO_RAD;

        // L12 174° turnaround on narrow plank (dist=2.83m, depth=0.49m, runUp=2, speed=0).
        Assert.True
        (
            WaypointProgressionMath.ShouldHoldForRunAndLaunchAlignment
            (
                jumpRunUpCount: 2,
                maxJumpRunUps: 2,
                distXZ: 2.83f,
                landingDepth: 0.49f,
                currentSpeed: 0f,
                standingMaxSpeed: 0.2f,
                yawErrorRad: 174f * DEG_TO_RAD,
                normalMaxAlignRad: NORMAL_ALIGN,
                narrowMaxAlignRad: NARROW_ALIGN,
                alignElapsedSeconds: 0.05d,
                alignTimeoutSeconds: 1.0d
            )
        );

        // Still stationary and 15° off (> 10° narrow threshold) -> keep holding.
        Assert.True
        (
            WaypointProgressionMath.ShouldHoldForRunAndLaunchAlignment
            (
                jumpRunUpCount: 2,
                maxJumpRunUps: 2,
                distXZ: 2.83f,
                landingDepth: 0.49f,
                currentSpeed: 0f,
                standingMaxSpeed: 0.2f,
                yawErrorRad: 15f * DEG_TO_RAD,
                normalMaxAlignRad: NORMAL_ALIGN,
                narrowMaxAlignRad: NARROW_ALIGN,
                alignElapsedSeconds: 0.15d,
                alignTimeoutSeconds: 1.0d
            )
        );

        // Aligned to 8° (<= 10°) -> release to accelerate.
        Assert.False
        (
            WaypointProgressionMath.ShouldHoldForRunAndLaunchAlignment
            (
                jumpRunUpCount: 2,
                maxJumpRunUps: 2,
                distXZ: 2.83f,
                landingDepth: 0.49f,
                currentSpeed: 0f,
                standingMaxSpeed: 0.2f,
                yawErrorRad: 8f * DEG_TO_RAD,
                normalMaxAlignRad: NORMAL_ALIGN,
                narrowMaxAlignRad: NARROW_ALIGN,
                alignElapsedSeconds: 0.20d,
                alignTimeoutSeconds: 1.0d
            )
        );

        // Timeout exceeded (> 1.0s) -> release so we never stall forever.
        Assert.False
        (
            WaypointProgressionMath.ShouldHoldForRunAndLaunchAlignment
            (
                jumpRunUpCount: 2,
                maxJumpRunUps: 2,
                distXZ: 2.83f,
                landingDepth: 0.49f,
                currentSpeed: 0f,
                standingMaxSpeed: 0.2f,
                yawErrorRad: 174f * DEG_TO_RAD,
                normalMaxAlignRad: NORMAL_ALIGN,
                narrowMaxAlignRad: NARROW_ALIGN,
                alignElapsedSeconds: 1.05d,
                alignTimeoutSeconds: 1.0d
            )
        );

        // Open ground (infinite landing depth, dist=2.83m) -> do not hold normal run-up.
        Assert.False
        (
            WaypointProgressionMath.ShouldHoldForRunAndLaunchAlignment
            (
                jumpRunUpCount: 2,
                maxJumpRunUps: 2,
                distXZ: 2.83f,
                landingDepth: float.PositiveInfinity,
                currentSpeed: 0f,
                standingMaxSpeed: 0.2f,
                yawErrorRad: 174f * DEG_TO_RAD,
                normalMaxAlignRad: NORMAL_ALIGN,
                narrowMaxAlignRad: NARROW_ALIGN,
                alignElapsedSeconds: 0.05d,
                alignTimeoutSeconds: 1.0d
            )
        );
    }

    [Fact]
    public void RunAndLaunchSnapAlignmentHoldsStationaryOrEdgeDangerAndPreservesRunningRunUp()
    {
        const float DEG_TO_RAD   = MathF.PI / 180f;
        const float NORMAL_ALIGN = 38f * DEG_TO_RAD;
        const float NARROW_ALIGN = 10f * DEG_TO_RAD;

        // L21 stationary 178.6° turnaround on open landing: hold 1 frame for SnapAngle before accelerating toward ledge.
        Assert.True
        (
            WaypointProgressionMath.ShouldHoldRunAndLaunchForSnapAlignment
            (
                jumpRunUpCount: 1,
                maxJumpRunUps: 2,
                distXZ: 4.19f,
                predictedDistXZ: 4.14f,
                minLaunchDist: 2.60f,
                landingDepth: float.PositiveInfinity,
                currentSpeed: 0f,
                standingMaxSpeed: 0.2f,
                yawErrorRad: 178.6f * DEG_TO_RAD,
                maxAlignRad: NORMAL_ALIGN,
                narrowMaxAlignRad: NARROW_ALIGN,
                alignElapsedSeconds: 0.00d,
                alignTimeoutSeconds: 1.0d
            )
        );

        // Next frame after SnapAngle (yawErr = 0°): immediately release to accelerate and launch.
        Assert.False
        (
            WaypointProgressionMath.ShouldHoldRunAndLaunchForSnapAlignment
            (
                jumpRunUpCount: 1,
                maxJumpRunUps: 2,
                distXZ: 4.19f,
                predictedDistXZ: 4.14f,
                minLaunchDist: 2.60f,
                landingDepth: float.PositiveInfinity,
                currentSpeed: 0f,
                standingMaxSpeed: 0.2f,
                yawErrorRad: 0f,
                maxAlignRad: NORMAL_ALIGN,
                narrowMaxAlignRad: NARROW_ALIGN,
                alignElapsedSeconds: 0.016d,
                alignTimeoutSeconds: 1.0d
            )
        );

        // Coming out of PrepareRunUp at full 6 m/s with runway left: keep speed alive while DriveGroundAndFace snaps in 1 frame.
        Assert.False
        (
            WaypointProgressionMath.ShouldHoldRunAndLaunchForSnapAlignment
            (
                jumpRunUpCount: 1,
                maxJumpRunUps: 2,
                distXZ: 4.80f,
                predictedDistXZ: 4.70f,
                minLaunchDist: 2.60f,
                landingDepth: float.PositiveInfinity,
                currentSpeed: 6.0f,
                standingMaxSpeed: 0.2f,
                yawErrorRad: 179f * DEG_TO_RAD,
                maxAlignRad: NORMAL_ALIGN,
                narrowMaxAlignRad: NARROW_ALIGN,
                alignElapsedSeconds: 0.00d,
                alignTimeoutSeconds: 1.0d
            )
        );

        // Running unaligned right at the minimum launch boundary: brake instead of running off the platform unaligned.
        Assert.True
        (
            WaypointProgressionMath.ShouldHoldRunAndLaunchForSnapAlignment
            (
                jumpRunUpCount: 2,
                maxJumpRunUps: 2,
                distXZ: 2.65f,
                predictedDistXZ: 2.55f,
                minLaunchDist: 2.60f,
                landingDepth: float.PositiveInfinity,
                currentSpeed: 6.0f,
                standingMaxSpeed: 0.2f,
                yawErrorRad: 64.3f * DEG_TO_RAD,
                maxAlignRad: NORMAL_ALIGN,
                narrowMaxAlignRad: NARROW_ALIGN,
                alignElapsedSeconds: 0.28d,
                alignTimeoutSeconds: 1.0d
            )
        );
    }

    [Fact]
    public void TransferStepWaitsForUnlockAcceptsExitOvershootAndNeverDrivesBackToEntry()
    {
        var cosmoliner = new NavigationStep
        (
            NavigationActionKind.ClientPath,
            new(4.5f, 3.5f, -64.06f),
            new(4.5f, 40.7f, -377.25f),
            0f
        );
        var nextWalkEnd = new Vector3(4.5f, 40.7f, -395.0f);

        // 1) 飞线仍在锁定动画中时，即使刚好经过终点也不提前结束步骤
        Assert.False
        (
            WaypointProgressionMath.IsTransferStepReached
            (
                cosmoliner,
                new(4.5f, 40.7f, -377.3f),
                new(4.5f, 40.7f, -375.5f),
                0.25f,
                isFinalStep: false,
                isInputLocked: true,
                transferEngaged: true,
                nextWalkEnd
            )
        );

        // 2) 解锁后落在出口外 2.2m（超出旧版 1.0m 阈值）-> 中间步骤直接判定到达
        Assert.True
        (
            WaypointProgressionMath.IsTransferStepReached
            (
                cosmoliner,
                new(4.5f, 40.7f, -379.45f),
                new(4.5f, 40.7f, -379.30f),
                0.25f,
                isFinalStep: false,
                isInputLocked: false,
                transferEngaged: true,
                nextWalkEnd
            )
        );

        // 3) 解锁后落在出口沿前进方向 4.8m 处 -> 越过出口判定依然放行
        Assert.True
        (
            WaypointProgressionMath.IsTransferStepReached
            (
                cosmoliner,
                new(4.8f, 40.7f, -382.05f),
                new(4.8f, 40.7f, -381.90f),
                0.25f,
                isFinalStep: false,
                isInputLocked: false,
                transferEngaged: true,
                nextWalkEnd
            )
        );

        // 4) 若解锁后偏离出口侧面 5m（未满足到达），驱动决策必须为出口重算，绝不能往入口走
        Assert.Equal
        (
            TransferDriveAction.RepathFromExit,
            WaypointProgressionMath.ResolveTransferDriveAction(cosmoliner, new(9.5f, 40.7f, -377.25f), isFinalStep: false)
        );

        // 5) 若飞线是最后一步且解锁后距出口 2.0m，驱动决策应直接走向出口而非入口
        Assert.Equal
        (
            TransferDriveAction.MoveToExit,
            WaypointProgressionMath.ResolveTransferDriveAction(cosmoliner, new(4.5f, 40.7f, -379.25f), isFinalStep: true)
        );

        // 6) 在入口侧距离入口 > 0.35m 时正常走向入口中心
        Assert.Equal
        (
            TransferDriveAction.MoveToEntry,
            WaypointProgressionMath.ResolveTransferDriveAction(cosmoliner, new(4.5f, 3.5f, -62.25f), isFinalStep: false)
        );
    }

    [Fact]
    public void UpcomingTransferLookaheadRecoversFromEarlyTriggerDuringApproachWalk()
    {
        NavigationStep[] steps =
        [
            new(NavigationActionKind.Walk,       new(4.5f, 3.5f, -50.0f),   new(4.5f, 3.5f, -62.25f),  0f),
            new(NavigationActionKind.ClientPath, new(4.5f, 3.5f, -64.06f),  new(4.5f, 40.7f, -377.25f), 0f),
            new(NavigationActionKind.Walk,       new(4.5f, 40.7f, -377.25f), new(4.5f, 40.7f, -395.0f), 0.25f)
        ];

        // 1) 在前置 Walk 尚未到 0.25m 容差时就提前触发了飞线锁定 -> 立即切入 ClientPath 步骤
        Assert.True
        (
            WaypointProgressionMath.TryResolveUpcomingTransferAdvanceIndex
            (
                steps,
                0,
                new(4.5f, 3.5f, -62.8f),
                new(4.5f, 3.5f, -62.5f),
                isInputLocked: true,
                out var lockedIdx,
                out var enteredLock
            )
        );
        Assert.Equal(1, lockedIdx);
        Assert.True(enteredLock);

        // 2) 若整段瞬移/飞线期间停留在前置 Walk 上且已落地出口 -> 直接跳过 Walk 和 ClientPath 进入后续 Walk
        Assert.True
        (
            WaypointProgressionMath.TryResolveUpcomingTransferAdvanceIndex
            (
                steps,
                0,
                new(4.5f, 40.7f, -379.0f),
                new(4.5f, 40.7f, -378.8f),
                isInputLocked: false,
                out var arrivedIdx,
                out var arrivedLock
            )
        );
        Assert.Equal(2, arrivedIdx);
        Assert.False(arrivedLock);

        // 3) 正常走在入口前远处时绝不误触发提前推进
        Assert.False
        (
            WaypointProgressionMath.TryResolveUpcomingTransferAdvanceIndex
            (
                steps,
                0,
                new(4.5f, 3.5f, -55.0f),
                new(4.5f, 3.5f, -54.5f),
                isInputLocked: false,
                out _,
                out _
            )
        );
    }
}

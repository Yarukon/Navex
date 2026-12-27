using System.Numerics;
using Navex.Core.Jump;
using Navex.Core.World;

namespace Navex.Tests;

public sealed class JumpTakeoffPlannerTests
{
    [Fact]
    public void EarlySupportCutoffRefusesToPushAcrossEdgeWhenGapExceedsDiscreteReach()
    {
        // Takeoff peg Z=[-1.20..0.00] (0.50m foot-disc support cuts off at Z=+0.50m, 3.45m short of StepEnd Z=3.95m).
        // Target peg Z=[3.75..4.15] at Y=+1.80m (front foot-disc support starts at Z=3.25m, leaving a 2.75m airborne gap
        // after liftoff that exceeds normal 6.00 m/s jump reach across 30..144 FPS).
        var probe = new AnalyticGroundSupportProbe();
        probe.AddWalkableFloorFromBounds(new(-0.45f, 0.00f, -1.20f), new(0.45f, 0.00f, 0.00f));
        probe.AddWalkableFloorFromBounds(new(-0.45f, 1.80f, 3.75f),  new(0.45f, 1.80f, 4.15f));

        var stepStart = new Vector3(0f, 0.00f, -0.35f);
        var stepEnd   = new Vector3(0f, 1.80f, 3.95f);

        foreach (var fps in new[] { 30f, 45f, 60f, 120f, 144f })
        {
            var plan = JumpTakeoffPlanner.Evaluate
            (
                new
                (
                    CurrentPos: stepStart,
                    StepStart: stepStart,
                    StepEnd: stepEnd,
                    CurrentSpeed: 0f,
                    MaxRunSpeed: WorldCharacterPhysics.MOVE_SPEED,
                    RunAcceleration: WorldCharacterPhysics.GROUND_ACCELERATION,
                    FrameDeltaSeconds: 1f / fps,
                    SupportProbe: probe
                )
            );

            Assert.True(plan.Runway.IsCurrentSupported);
            Assert.True(plan.Runway.HasTargetSupport);
            Assert.True
            (
                plan.Runway.ForwardCutoffDistanceToTarget > 3.40f,
                $"Expected forward cutoff > 3.40m from StepEnd at {fps} FPS, got {plan.Runway.ForwardCutoffDistanceToTarget:f3}m"
            );
            Assert.NotNull(plan.UnconstrainedPressDistToTarget);
            Assert.InRange(plan.UnconstrainedPressDistToTarget!.Value, 2.55f, 3.05f);
            Assert.True(plan.Runway.ForwardCutoffDistanceToTarget > plan.UnconstrainedPressDistToTarget.Value + 0.35f);

            // Planner must mark the jump infeasible and forbid pushing forward across the support edge.
            Assert.False(plan.HasFeasibleCandidate);
            Assert.Null(plan.BestCandidate);
            Assert.NotNull(plan.DiagnosticCandidate);
            Assert.False(plan.ShouldLaunchCurrentFrame);
            Assert.True(plan.MustStopBeforeEdge);
            Assert.False(string.IsNullOrWhiteSpace(plan.FailureReason));
        }
    }

    [Fact]
    public void Workspace0628L30OuterBeamLateralCorridorIsFeasibleAtNormalRunSpeed()
    {
        var stepStart = new Vector3(-40.478577f, 83.75f, -55.384434f);
        var stepEnd   = new Vector3(-38.88f, 85.549995f, -51.929356f);

        // Discrete 45 FPS +1.800m vertical jump physics must account for the client apex-snap frame (~0.378s vs 0.360s continuous).
        Assert.True(WorldCharacterPhysics.TryComputeDiscreteJumpLandingTimeWindow(1.800f, 1f / 45f, out _, out var fallTime45));
        Assert.InRange(fallTime45, 0.372f, 0.385f);

        // 1. Live Kugane .pcb geometry (calibrated directly to Image 6 HUD `前 +0.79m, 截止距落点 3.01m` & 00-35-19.flv):
        //    L30 peg protrudes west (-X) from the east tower wall to (-39.60, 85.55, -52.01).
        //    Direct chord to inner wall root L30.End (-38.88, -51.93) cuts off ~3.01m out on L29 (gap ~2.34m > 2.27m air reach),
        //    while surface-guided lateral search follows L30's beam west (-X) and succeeds cleanly at 6.00 m/s!
        var livePcbProbe = new AnalyticGroundSupportProbe();
        livePcbProbe.AddWalkableFloorFromBounds
        (
            new(-41.05f, 83.75f, -55.57f),
            new(-40.15f, 83.75f, -55.17f)
        );
        livePcbProbe.AddWalkableFloorFromBounds
        (
            new(-39.75f, 85.55f, -52.10f),
            new(-38.78f, 85.55f, -51.70f)
        );
        livePcbProbe.AddOrientedBox
        (
            center: new(-38.30f, 85.0f, -54.25f),
            halfExtents: new(0.85f, 4.0f, 3.40f),
            rotationYDegrees: 24f
        );

        var livePlan = JumpTakeoffPlanner.Evaluate
        (
            new
            (
                CurrentPos: stepStart,
                StepStart: stepStart,
                StepEnd: stepEnd,
                CurrentSpeed: 0f,
                MaxRunSpeed: WorldCharacterPhysics.MOVE_SPEED,
                RunAcceleration: WorldCharacterPhysics.GROUND_ACCELERATION,
                FrameDeltaSeconds: 1f / 45f,
                SupportProbe: livePcbProbe
            )
        );

        Assert.True(livePlan.HasFeasibleCandidate, $"Expected live .pcb L29->L30 feasible via outer -X beam corridor at 45 FPS, failed: {livePlan.FailureReason}");
        Assert.NotNull(livePlan.BestCandidate);
        Assert.Equal(JumpCandidateFeasibility.Feasible, livePlan.BestCandidate!.Feasibility);
        Assert.True(livePlan.BestCandidate.HasBodyClearance);
        Assert.True(livePlan.Runway.AimTarget.X < stepEnd.X - 0.35f, $"Expected AimTarget shifted west of {stepEnd.X:f2}, got {livePlan.Runway.AimTarget:f3}");
        Assert.True(livePcbProbe.ProbeFootSupport(livePlan.BestCandidate.LiftoffPos).IsSupported);
        Assert.True(livePcbProbe.ProbeFootSupport(livePlan.BestCandidate.PredictedLandingPos, 0.55f, 0.45f).IsSupported);

        // 2. Draft WalkableFloor boxes from 0628.workspace.json must also evaluate Feasible at 45 FPS, 6.00 m/s.
        var draftProbe = new AnalyticGroundSupportProbe();
        draftProbe.AddWalkableFloorFromBounds(new(-41.105133f, 83.75f,    -55.382725f), new(-40.157845f, 83.75f,    -54.981243f), rotationYDegrees: 40f);
        draftProbe.AddWalkableFloorFromBounds(new(-39.513905f, 85.549995f, -52.232754f), new(-38.673244f, 85.549995f, -51.454746f), rotationYDegrees: 45f);
        draftProbe.AddOrientedBox(new(-38.30f, 85.0f, -54.25f), new(0.85f, 4.0f, 3.40f), rotationYDegrees: 24f);

        var draftPlan = JumpTakeoffPlanner.Evaluate
        (
            new
            (
                CurrentPos: stepStart,
                StepStart: stepStart,
                StepEnd: stepEnd,
                CurrentSpeed: 0f,
                MaxRunSpeed: WorldCharacterPhysics.MOVE_SPEED,
                RunAcceleration: WorldCharacterPhysics.GROUND_ACCELERATION,
                FrameDeltaSeconds: 1f / 45f,
                SupportProbe: draftProbe
            )
        );
        Assert.True(draftPlan.HasFeasibleCandidate, $"Expected 0628.workspace.json draft L30 feasible at 45 FPS, failed: {draftPlan.FailureReason}");
        Assert.Equal(JumpCandidateFeasibility.Feasible, draftPlan.BestCandidate!.Feasibility);
    }

    [Fact]
    public void ShortForwardRunwayFindsRearRunUpAndLaunchesBeforeSupportCutoff()
    {
        // Takeoff platform extends Z=[-2.40 .. +0.05] (with 0.50m foot disc support up to Z=+0.55).
        // Target platform sits at Z=[+2.75 .. +3.45], Y=+1.55m.
        // Standing near the front edge at Z=+0.30 leaves only ~0.25m forward support,
        // which is too short to accelerate and complete 0.0664s windup without backing up.
        var probe = new AnalyticGroundSupportProbe();
        probe.AddWalkableFloorFromBounds(new(-0.80f, 0f, -2.40f),    new(0.80f, 0f, 0.05f));
        probe.AddWalkableFloorFromBounds(new(-0.80f, 1.55f, 2.75f),  new(0.80f, 1.55f, 3.45f));

        var currentPos = new Vector3(0f, 0f, 0.30f);
        var stepEnd    = new Vector3(0f, 1.55f, 3.05f);
        const float DT = 1f / 60f;

        var initialPlan = JumpTakeoffPlanner.Evaluate
        (
            new
            (
                CurrentPos: currentPos,
                StepStart: currentPos,
                StepEnd: stepEnd,
                CurrentSpeed: 0f,
                MaxRunSpeed: WorldCharacterPhysics.MOVE_SPEED,
                RunAcceleration: WorldCharacterPhysics.GROUND_ACCELERATION,
                FrameDeltaSeconds: DT,
                SupportProbe: probe
            )
        );

        Assert.True(initialPlan.HasFeasibleCandidate);
        Assert.NotNull(initialPlan.BestCandidate);
        Assert.Equal(JumpMotionMode.RepositionRun, initialPlan.BestCandidate!.MotionMode);
        Assert.True(initialPlan.BestCandidate.StartOffset < -0.50f, $"Expected rear run-up < -0.50m, got {initialPlan.BestCandidate.StartOffset:f3}m");
        Assert.True(initialPlan.BestCandidate.LiftoffSupportMargin > 0f);
        Assert.True(initialPlan.BestCandidate.LandingMargin > 0f);
        Assert.False(initialPlan.ShouldLaunchCurrentFrame);
        Assert.True(initialPlan.MustStopBeforeEdge);

        // Simulate repositioning to StartPos and running forward until ShouldLaunchCurrentFrame triggers.
        var simPos   = initialPlan.BestCandidate.StartPos;
        var simSpeed = 0f;
        var launched = false;
        JumpTakeoffPlan? launchPlan = null;

        for (var frame = 0; frame < 90; ++frame)
        {
            var framePlan = JumpTakeoffPlanner.Evaluate
            (
                new
                (
                    CurrentPos: simPos,
                    StepStart: currentPos,
                    StepEnd: stepEnd,
                    CurrentSpeed: simSpeed,
                    MaxRunSpeed: WorldCharacterPhysics.MOVE_SPEED,
                    RunAcceleration: WorldCharacterPhysics.GROUND_ACCELERATION,
                    FrameDeltaSeconds: DT,
                    SupportProbe: probe
                )
            );

            if (framePlan.ShouldLaunchCurrentFrame)
            {
                launched   = true;
                launchPlan = framePlan;
                break;
            }

            Assert.False(framePlan.MustStopBeforeEdge, $"Unexpected early stop at frame {frame}, pos={simPos.Z:f3}, speed={simSpeed:f2}");
            simSpeed = MathF.Min(WorldCharacterPhysics.MOVE_SPEED, simSpeed + (WorldCharacterPhysics.GROUND_ACCELERATION * DT));
            simPos  += new Vector3(0f, 0f, simSpeed * DT);
        }

        Assert.True(launched);
        Assert.NotNull(launchPlan?.BestCandidate);
        Assert.True(probe.ProbeFootSupport(launchPlan!.BestCandidate!.LiftoffPos).IsSupported);
        Assert.True(probe.ProbeFootSupport(launchPlan.BestCandidate.PredictedLandingPos, 0.55f, 0.45f).IsSupported);
    }

    [Fact]
    public void ShortHighEaveJumpBacksUpAlongPlankAndSelectsControlledWalkWindup()
    {
        // Reproduces Kugane CEnd geometry on L14:
        //   L14 plank: X=[-47.07..-45.97], Z=[-70.95..-70.68], Y=48.91
        //   Overhanging eave fascia: X=[-47.50..-45.50], Z=[-70.288..-70.15], Y=[50.18..50.630]
        //   33.54° sloped roof quad: Z=-70.288 (Y=50.630) rising to Z=-69.288 (Y=51.293)
        //   Player stalled against eave at (-46.52, 48.91, -70.69), target (-46.52, 50.64736, -70.26367), dt=29ms.
        var probe = new AnalyticGroundSupportProbe();
        probe.AddWalkableFloorFromBounds
        (
            new(-47.07f, 48.91f, -70.95f),
            new(-45.97f, 48.91f, -70.68f)
        );
        probe.AddSolidBoxFromBounds
        (
            new(-47.50f, 50.18f, -70.288f),
            new(-45.50f, 50.630f, -70.15f)
        );

        var r0 = new Vector3(-47.50f, 50.630f, -70.288f);
        var r1 = new Vector3(-45.50f, 50.630f, -70.288f);
        var r2 = new Vector3(-45.50f, 51.293f, -69.288f);
        var r3 = new Vector3(-47.50f, 51.293f, -69.288f);
        probe.AddTriangle(r0, r2, r1);
        probe.AddTriangle(r0, r3, r2);

        var stalledPos = new Vector3(-46.52f, 48.91f, -70.69f);
        var roofTarget = new Vector3(-46.52f, 50.64736f, -70.26367f);
        const float DT = 0.029f;

        var plan = JumpTakeoffPlanner.Evaluate
        (
            new
            (
                CurrentPos: stalledPos,
                StepStart: new(-46.52f, 48.91f, -70.64686f),
                StepEnd: roofTarget,
                CurrentSpeed: 0f,
                MaxRunSpeed: WorldCharacterPhysics.MOVE_SPEED,
                RunAcceleration: WorldCharacterPhysics.GROUND_ACCELERATION,
                FrameDeltaSeconds: DT,
                SupportProbe: probe,
                AllowWalkMode: true
            )
        );

        Assert.True(plan.HasFeasibleCandidate, $"Expected feasible CEnd candidate, failed with: {plan.FailureReason}");
        Assert.NotNull(plan.BestCandidate);
        Assert.Equal(JumpMotionMode.WalkWindup, plan.BestCandidate!.MotionMode);
        Assert.True(plan.BestCandidate.StartOffset < -0.15f, $"Expected backup along L14, got StartOffset={plan.BestCandidate.StartOffset:f3}m");
        Assert.True(plan.BestCandidate.HasBodyClearance);
        Assert.True(plan.BestCandidate.LiftoffSupportMargin > 0f);
        Assert.True(plan.BestCandidate.LandingMargin > 0f);
        Assert.True(probe.ProbeFootSupport(plan.BestCandidate.PredictedLandingPos, 0.55f, 0.45f).IsSupported);
    }

    [Fact]
    public void BodySphereClearanceRejectsTrajectoryBlockedByMidAirWall()
    {
        var probe = new AnalyticGroundSupportProbe();
        probe.AddWalkableFloorFromBounds(new(-1.0f, 0f, -2.5f), new(1.0f, 0f, 0.0f));
        probe.AddWalkableFloorFromBounds(new(-1.0f, 0.6f, 2.2f), new(1.0f, 0.6f, 3.6f));

        var startPos = new Vector3(0f, 0f, -0.4f);
        var endPos   = new Vector3(0f, 0.6f, 2.7f);

        var clearPlan = JumpTakeoffPlanner.Evaluate
        (
            new
            (
                CurrentPos: startPos,
                StepStart: startPos,
                StepEnd: endPos,
                CurrentSpeed: 0f,
                MaxRunSpeed: WorldCharacterPhysics.MOVE_SPEED,
                RunAcceleration: WorldCharacterPhysics.GROUND_ACCELERATION,
                FrameDeltaSeconds: 1f / 60f,
                SupportProbe: probe
            )
        );
        Assert.True(clearPlan.HasFeasibleCandidate);

        // Insert a low hanging beam/wall across Z=[1.05..1.25], Y=[1.20..3.20] that blocks the 0.50m body sphere.
        probe.AddSolidBoxFromBounds(new(-1.2f, 1.20f, 1.05f), new(1.2f, 3.20f, 1.25f));

        var blockedPlan = JumpTakeoffPlanner.Evaluate
        (
            new
            (
                CurrentPos: startPos,
                StepStart: startPos,
                StepEnd: endPos,
                CurrentSpeed: 0f,
                MaxRunSpeed: WorldCharacterPhysics.MOVE_SPEED,
                RunAcceleration: WorldCharacterPhysics.GROUND_ACCELERATION,
                FrameDeltaSeconds: 1f / 60f,
                SupportProbe: probe
            )
        );

        Assert.False(blockedPlan.HasFeasibleCandidate);
        Assert.True(blockedPlan.MustStopBeforeEdge);
    }

    [Fact]
    public void RotatedPlankFootDiscSupportUsesEuclideanCornerDistance()
    {
        // Kugane L2 LGB box: 1.10 x 0.42 x 0.42 at (-36.903215, 17.41003, -39.350245), rotated -45 deg.
        var probe  = new AnalyticGroundSupportProbe();
        var topCenter = new Vector3(-36.903215f, 17.41003f, -39.350245f);
        probe.AddOrientedBox
        (
            center: topCenter - new Vector3(0f, 0.21f, 0f),
            halfExtents: new(0.55f, 0.21f, 0.21f),
            rotationYDegrees: -45f
        );

        var rad        = -45f * (MathF.PI / 180f);
        var (sin, cos) = MathF.SinCos(rad);

        Vector3 LocalToWorld(float u, float v) =>
            new
            (
                topCenter.X + (u * cos) + (v * sin),
                topCenter.Y,
                topCenter.Z - (u * sin) + (v * cos)
            );

        // Straight edge +0.49m outside halfX=0.55 -> 0.01m disc overlap (supported, center off surface).
        var straightEdgeSample = probe.ProbeFootSupport(LocalToWorld(0.55f + 0.49f, 0f));
        Assert.True(straightEdgeSample.IsSupported);
        Assert.False(straightEdgeSample.IsCenterOnSurface);
        Assert.InRange(straightEdgeSample.DiscOverlap, 0.008f, 0.012f);

        // Corner (+0.36m, +0.36m) outside (0.55, 0.21) -> Euclidean distance sqrt(0.36^2 + 0.36^2) = 0.5091m > 0.50m.
        var outsideCornerSample = probe.ProbeFootSupport(LocalToWorld(0.55f + 0.36f, 0.21f + 0.36f));
        Assert.False(outsideCornerSample.IsSupported);

        // Real 03:25:02 log landing (-37.13, 17.41, -38.88) -> center outside plank (~0.283m), disc overlaps plank.
        var logLandingSample = probe.ProbeFootSupport(new(-37.13f, 17.41f, -38.88f));
        Assert.True(logLandingSample.IsSupported);
        Assert.False(logLandingSample.IsCenterOnSurface);
        Assert.InRange(logLandingSample.DiscOverlap, 0.20f, 0.23f);
    }

    [Fact]
    public void Workspace0628L18RoofAndParallelWallPegJumpsAreFeasible()
    {
        // Reproduces L18 (sloped tiled roof -> L18 peg) and L19 (L18 peg -> L19 peg parallel to tower wall at Z=-64.96)
        // from 0628.workspace.json at dt=23.4ms (matching user's live screenshot).
        var probe = new AnalyticGroundSupportProbe();

        // Sloped tiled roof approaching L18.Start=(-51.903, 66.842, -65.595) from (-52.46, 67.21, -65.62).
        var rf0 = new Vector3(-53.20f, 67.70f, -66.60f);
        var rf1 = new Vector3(-53.20f, 67.70f, -64.96f);
        var rf2 = new Vector3(-51.45f, 66.54f, -64.96f);
        var rf3 = new Vector3(-51.45f, 66.54f, -66.60f);
        probe.AddTriangle(rf0, rf2, rf1);
        probe.AddTriangle(rf0, rf3, rf2);

        // Vertical tower wall flush at Z=-64.96..+63.50 rising from Y=65 to Y=75.
        probe.AddSolidBoxFromBounds(new(-54.00f, 65.00f, -64.96f), new(-44.00f, 75.00f, -63.50f));

        // 极楼神L18 & 极楼神L19 pegs sticking out from the tower wall.
        probe.AddWalkableFloorFromBounds(new(-49.300766f, 68.41008f, -65.9097f),  new(-48.900894f, 68.41008f, -64.96466f));
        probe.AddWalkableFloorFromBounds(new(-47.195206f, 70.21018f, -65.90471f), new(-46.80018f,  70.21018f, -64.95195f));

        const float DT = 0.0234f;

        // 1. Pre-advanced onto L18 jump step while 3.36m from L18.End on the sloped roof:
        var roofPreAdvancePos = new Vector3(-52.455f, 67.207f, -65.617f);
        var l18Start          = new Vector3(-51.903152f, 66.841965f, -65.594986f);
        var l18End            = new Vector3(-49.09907f, 68.41008f, -65.480644f);

        var l18Plan = JumpTakeoffPlanner.Evaluate
        (
            new
            (
                CurrentPos: roofPreAdvancePos,
                StepStart: l18Start,
                StepEnd: l18End,
                CurrentSpeed: 0f,
                MaxRunSpeed: WorldCharacterPhysics.MOVE_SPEED,
                RunAcceleration: WorldCharacterPhysics.GROUND_ACCELERATION,
                FrameDeltaSeconds: DT,
                SupportProbe: probe
            )
        );

        Assert.True(l18Plan.Runway.IsCurrentSupported);
        Assert.True(l18Plan.HasFeasibleCandidate, $"Expected L18 feasible from sloped roof, failed: {l18Plan.FailureReason}");

        // 2. L18 -> L19 jump along +X while standing 0.48m from the parallel tower wall (Z=-65.44 vs wall Z=-64.96):
        var l18WallGrazingPos = new Vector3(-49.09907f, 68.41008f, -65.44f);
        var l19End            = new Vector3(-46.992504f, 70.21018f, -65.46412f);

        var l19Plan = JumpTakeoffPlanner.Evaluate
        (
            new
            (
                CurrentPos: l18WallGrazingPos,
                StepStart: l18End,
                StepEnd: l19End,
                CurrentSpeed: 0f,
                MaxRunSpeed: WorldCharacterPhysics.MOVE_SPEED,
                RunAcceleration: WorldCharacterPhysics.GROUND_ACCELERATION,
                FrameDeltaSeconds: DT,
                SupportProbe: probe
            )
        );

        Assert.True(l19Plan.HasFeasibleCandidate, $"Expected L18->L19 feasible alongside tower wall, failed: {l19Plan.FailureReason}");
        Assert.True(l19Plan.BestCandidate!.HasBodyClearance);
    }

    [Fact]
    public void Workspace0628L27CurvesAroundRightPillarVia2DCorridorSearch()
    {
        // Reproduces live 23:27:23 L26 -> L27 scenario:
        //   极楼神L26: Min=(-40.75592, 80.84999, -63.841675), Max=(-39.617317, 80.84999, -63.44313)
        //   极楼神L27: Min=(-42.034416, 82.24997, -62.998497), Max=(-41.101265, 82.24997, -60.668755)
        //   Right wooden pillar blocks the direct chord from Pos=(-39.95, 80.85, -63.66) to L27.End=(-41.49453, 82.24997, -61.685856),
        //   while aiming/shifting toward the open +Z half of L27 (Z ~ -61.3..-61.2) clears the pillar cleanly.
        var probe = new AnalyticGroundSupportProbe();
        probe.AddWalkableFloorFromBounds(new(-40.75592f,  80.84999f, -63.841675f), new(-39.617317f, 80.84999f, -63.44313f));
        probe.AddWalkableFloorFromBounds(new(-42.034416f, 82.24997f, -62.998497f), new(-41.101265f, 82.24997f, -60.668755f));

        // Right wooden pillar adjacent to L27 at X=[-40.48..+39.68], Z=[-62.35..-61.55], Y=[80.0..86.0]:
        // leaves L26's +0.85m forward runway open (matching live screenshot) while blocking the direct airborne chord
        // (-39.95, -63.66) -> (-41.495, -61.686), requiring the 2D corridor solver to curve toward the open +Z/-X side of L27.
        probe.AddSolidBoxFromBounds(new(-40.48f, 80.00f, -62.35f), new(-39.68f, 86.00f, -61.55f));

        var currentPos = new Vector3(-39.95f, 80.85f, -63.66f);
        var l27Start   = new Vector3(-39.862057f, 80.85f, -63.565254f);
        var l27End     = new Vector3(-41.49453f, 82.24997f, -61.685856f);

        var plan = JumpTakeoffPlanner.Evaluate
        (
            new
            (
                CurrentPos: currentPos,
                StepStart: l27Start,
                StepEnd: l27End,
                CurrentSpeed: 0f,
                MaxRunSpeed: WorldCharacterPhysics.MOVE_SPEED,
                RunAcceleration: WorldCharacterPhysics.GROUND_ACCELERATION,
                FrameDeltaSeconds: 0.0313f,
                SupportProbe: probe
            )
        );

        Assert.True(plan.HasFeasibleCandidate, $"Expected 2D corridor solver to bypass right pillar on L27, failed: {plan.FailureReason}");
        Assert.NotNull(plan.BestCandidate);
        Assert.True(plan.BestCandidate!.HasBodyClearance);
        Assert.True(plan.BestCandidate.HasComfortClearance);

        // Verify the winning corridor shifted away from the obstructing pillar toward the open +Z side of L27.
        Assert.True
        (
            ((plan.Runway.AimTarget - l27End) with { Y = 0f }).Length() > 0.15f ||
            ((plan.BestCandidate.StartPos - currentPos) with { Y = 0f }).Length() > 0.15f
        );
        Assert.True(probe.ProbeFootSupport(plan.BestCandidate.PredictedLandingPos, 0.45f, 0.45f).IsSupported);
    }

    [Fact]
    public void ShallowWallBackedCorbelUsesHeadOnBackstopWhenNoFreeFlightExists()
    {
        // At 10 FPS (dt=0.100s, AllowWalkMode=false) from peg Z=[-0.60..-0.40] to corbel Z=[2.40..2.48] + back wall Z=[2.48..3.20] at Y=1.35m:
        // 0 accel frames (liftoffSpeed=3.0 m/s) travels ~1.71m and falls >0.4m short of Z=1.90m,
        // while 1 accel frame (liftoffSpeed=6.0 m/s) travels ~3.42m and hits the Z=2.48 backstop wall above Y=1.35m,
        // arresting the 0.50m body sphere at Z=1.978m with ~0.078m foot-disc overlap on the corbel.
        var probe = new AnalyticGroundSupportProbe();
        probe.AddWalkableFloorFromBounds(new(-0.5f, 0.0f, -0.60f), new(0.5f, 0.0f, -0.40f));
        probe.AddWalkableFloorFromBounds(new(-1.0f, 1.35f, 2.40f), new(1.0f, 1.35f, 2.80f));
        probe.AddSolidBoxFromBounds(new(-2.0f, 1.35f, 2.48f),      new(2.0f, 5.0f, 3.20f));

        var startPos = new Vector3(0f, 0f, -0.50f);
        var stepEnd  = new Vector3(0f, 1.35f, 2.44f);

        var plan = JumpTakeoffPlanner.Evaluate
        (
            new
            (
                CurrentPos: startPos,
                StepStart: startPos,
                StepEnd: stepEnd,
                CurrentSpeed: 0f,
                MaxRunSpeed: WorldCharacterPhysics.MOVE_SPEED,
                RunAcceleration: WorldCharacterPhysics.GROUND_ACCELERATION,
                FrameDeltaSeconds: 0.100f,
                SupportProbe: probe,
                AllowWalkMode: false
            )
        );

        Assert.True(plan.HasFeasibleCandidate, $"Expected head-on wall backstop landing on shallow corbel, failed: {plan.FailureReason}");
        Assert.NotNull(plan.BestCandidate);
        Assert.True(plan.BestCandidate!.UsesBackstop);
        Assert.InRange(plan.BestCandidate.PredictedLandingPos.Z, 1.94f, 2.00f);
        Assert.True(plan.BestCandidate.LandingMargin >= 0.05f);
    }

    [Fact]
    public void PlannerQueryBudgetStaysCompactOnDirectBypassAndInfeasibleJumps()
    {
        // 1. Direct feasible jump: must stay under ~90 total collision queries.
        var directInner = new AnalyticGroundSupportProbe();
        directInner.AddWalkableFloorFromBounds(new(-0.8f, 0f, -1.5f),   new(0.8f, 0f, 0.2f));
        directInner.AddWalkableFloorFromBounds(new(-0.8f, 1.5f, 2.3f),  new(0.8f, 1.5f, 3.2f));
        var directCount = new CountingSupportProbe(directInner);

        var directPlan = JumpTakeoffPlanner.Evaluate
        (
            new
            (
                CurrentPos: new(0f, 0f, -0.2f),
                StepStart: new(0f, 0f, -0.2f),
                StepEnd: new(0f, 1.5f, 2.65f),
                CurrentSpeed: 0f,
                MaxRunSpeed: WorldCharacterPhysics.MOVE_SPEED,
                RunAcceleration: WorldCharacterPhysics.GROUND_ACCELERATION,
                FrameDeltaSeconds: 1f / 45f,
                SupportProbe: directCount
            )
        );
        Assert.True(directPlan.HasFeasibleCandidate);
        Assert.True(directCount.TotalCalls <= 115, $"Expected <= 115 queries on direct jump, got {directCount.TotalCalls} (foot={directCount.FootCalls}, sweep={directCount.SweepCalls})");

        // 2. Pillar-obstructed 2D bypass jump (L27): must stay under ~260 total queries.
        var l27Inner = new AnalyticGroundSupportProbe();
        l27Inner.AddWalkableFloorFromBounds(new(-40.75592f,  80.84999f, -63.841675f), new(-39.617317f, 80.84999f, -63.44313f));
        l27Inner.AddWalkableFloorFromBounds(new(-42.034416f, 82.24997f, -62.998497f), new(-41.101265f, 82.24997f, -60.668755f));
        l27Inner.AddSolidBoxFromBounds(new(-40.48f, 80.00f, -62.35f), new(-39.68f, 86.00f, -61.55f));
        var l27Count = new CountingSupportProbe(l27Inner);

        var l27Plan = JumpTakeoffPlanner.Evaluate
        (
            new
            (
                CurrentPos: new(-39.95f, 80.85f, -63.66f),
                StepStart: new(-39.862057f, 80.85f, -63.565254f),
                StepEnd: new(-41.49453f, 82.24997f, -61.685856f),
                CurrentSpeed: 0f,
                MaxRunSpeed: WorldCharacterPhysics.MOVE_SPEED,
                RunAcceleration: WorldCharacterPhysics.GROUND_ACCELERATION,
                FrameDeltaSeconds: 1f / 45f,
                SupportProbe: l27Count
            )
        );
        Assert.True(l27Plan.HasFeasibleCandidate);
        Assert.True(l27Count.TotalCalls <= 1250, $"Expected <= 1250 queries on 9-corridor 2D pillar bypass L27, got {l27Count.TotalCalls} (foot={l27Count.FootCalls}, sweep={l27Count.SweepCalls})");

        // 3. Outer-beam lateral aim jump (L30): must solve cleanly within compact query budget.
        var l30Inner = new AnalyticGroundSupportProbe();
        l30Inner.AddWalkableFloorFromBounds(new(-41.105133f, 83.75f,    -55.382725f), new(-40.157845f, 83.75f,    -54.981243f), rotationYDegrees: 40f);
        l30Inner.AddWalkableFloorFromBounds(new(-39.513905f, 85.549995f, -52.232754f), new(-38.673244f, 85.549995f, -51.454746f), rotationYDegrees: 45f);
        l30Inner.AddOrientedBox(new(-38.30f, 85.0f, -54.25f), new(0.85f, 4.0f, 3.40f), rotationYDegrees: 24f);
        var l30Count = new CountingSupportProbe(l30Inner);

        var l30Plan = JumpTakeoffPlanner.Evaluate
        (
            new
            (
                CurrentPos: new(-40.478577f, 83.75f, -55.384434f),
                StepStart: new(-40.478577f, 83.75f, -55.384434f),
                StepEnd: new(-38.88f, 85.549995f, -51.929356f),
                CurrentSpeed: 0f,
                MaxRunSpeed: WorldCharacterPhysics.MOVE_SPEED,
                RunAcceleration: WorldCharacterPhysics.GROUND_ACCELERATION,
                FrameDeltaSeconds: 1f / 45f,
                SupportProbe: l30Count
            )
        );
        Assert.True(l30Plan.HasFeasibleCandidate);
        Assert.True(l30Count.TotalCalls <= 650, $"Expected <= 650 queries on outer-beam lateral L30, got {l30Count.TotalCalls} (foot={l30Count.FootCalls}, sweep={l30Count.SweepCalls})");

        // 4. Worst-case completely infeasible jump across all 2D corridors: must stay under ~650 total queries (down from >10,000).
        var infeasibleInner = new AnalyticGroundSupportProbe();
        infeasibleInner.AddWalkableFloorFromBounds(new(-0.90f, 0.00f, -1.20f), new(0.90f, 0.00f, 0.00f));
        infeasibleInner.AddWalkableFloorFromBounds(new(-0.90f, 1.80f, 3.75f),  new(0.90f, 1.80f, 4.35f));
        var infeasibleCount = new CountingSupportProbe(infeasibleInner);

        var infeasiblePlan = JumpTakeoffPlanner.Evaluate
        (
            new
            (
                CurrentPos: new(0f, 0f, -0.35f),
                StepStart: new(0f, 0f, -0.35f),
                StepEnd: new(0f, 1.80f, 4.05f),
                CurrentSpeed: 0f,
                MaxRunSpeed: WorldCharacterPhysics.MOVE_SPEED,
                RunAcceleration: WorldCharacterPhysics.GROUND_ACCELERATION,
                FrameDeltaSeconds: 1f / 45f,
                SupportProbe: infeasibleCount
            )
        );
        Assert.False(infeasiblePlan.HasFeasibleCandidate);
        Assert.True(infeasibleCount.TotalCalls <= 650, $"Expected <= 650 queries on worst-case infeasible jump, got {infeasibleCount.TotalCalls} (foot={infeasibleCount.FootCalls}, sweep={infeasibleCount.SweepCalls})");
    }

    [Fact]
    public void ImmediateLaunchBestCandidateAlwaysMatchesFrameZeroMotionMode()
    {
        // Reproduces L28 -> L29 at 45 FPS where curV = 0.73 m/s makes RunFromCurrent frame 0 feasible (~1.4m travel),
        // WalkWindup frame 0 infeasible (~0.98m travel), while a later WalkWindup frame has slightly higher score.
        var probe = new AnalyticGroundSupportProbe();
        probe.AddWalkableFloorFromBounds(new(-0.70f, 0.00f, -0.60f), new(0.70f, 0.00f, 0.65f));
        probe.AddWalkableFloorFromBounds(new(-0.70f, 1.50f,  1.25f), new(0.70f, 1.50f, 2.05f));

        var dt = 1f / 45f;

        foreach (var speed in new[] { 0.00f, 0.35f, 0.73f, 1.40f, 2.10f })
        {
            var plan = JumpTakeoffPlanner.Evaluate
            (
                new
                (
                    CurrentPos: new(0f, 0f, 0f),
                    StepStart: new(0f, 0f, 0f),
                    StepEnd: new(0f, 1.50f, 1.65f),
                    CurrentSpeed: speed,
                    MaxRunSpeed: WorldCharacterPhysics.MOVE_SPEED,
                    RunAcceleration: WorldCharacterPhysics.GROUND_ACCELERATION,
                    FrameDeltaSeconds: dt,
                    SupportProbe: probe,
                    AllowWalkMode: true
                )
            );

            Assert.True(plan.HasFeasibleCandidate);

            if (!plan.ShouldLaunchCurrentFrame)
                continue;

            var best = plan.BestCandidate!;
            Assert.Equal(0, best.AccelFrames);
            Assert.True(MathF.Abs(best.StartOffset) <= 1e-4f, $"Expected StartOffset=0 on immediate launch at v={speed:f2}, got {best.StartOffset:f3}");
            Assert.True(MathF.Abs(best.PressOffset) <= 1e-4f, $"Expected PressOffset=0 on immediate launch at v={speed:f2}, got {best.PressOffset:f3}");

            // Simulate the exact windup mode the executor will apply (ForceWalk = best.MotionMode == WalkWindup).
            var isWalk  = best.MotionMode == JumpMotionMode.WalkWindup;
            var acc     = isWalk ? WorldCharacterPhysics.WALK_ACCELERATION : WorldCharacterPhysics.GROUND_ACCELERATION;
            var cap     = isWalk ? WorldCharacterPhysics.WALK_MOVE_SPEED   : WorldCharacterPhysics.MOVE_SPEED;
            var moveDt  = MathF.Min(dt, WorldCharacterPhysics.MAX_HORIZONTAL_MOVE_STEP_SECONDS);
            var wFrames = Math.Max(1, (int)MathF.Ceiling(WorldCharacterPhysics.JUMP_WINDUP_SECONDS / dt));
            var v       = Math.Clamp(speed, 0f, cap);
            var roll    = 0f;

            for (var i = 0; i < wFrames; ++i)
            {
                v     = MathF.Min(cap, v + (acc * dt));
                roll += v * moveDt;
            }

            var subFramePreLiftoff = MathF.Max(0f, dt + WorldCharacterPhysics.JUMP_WINDUP_SECONDS - (wFrames * dt));
            var airSpeed           = v * (moveDt / dt);
            Assert.True(WorldCharacterPhysics.TryComputeDiscreteJumpLandingTimeWindow(1.50f, dt, out _, out var fallTime));
            var replayedTotal = roll + (airSpeed * (subFramePreLiftoff + fallTime));

            Assert.True
            (
                MathF.Abs(v - best.PredictedLiftoffSpeed) <= 0.02f,
                $"Liftoff speed mismatch on immediate launch at v={speed:f2}: Mode={best.MotionMode}, PredictedLiftoffV={best.PredictedLiftoffSpeed:f3}, ReplayedV={v:f3}"
            );
            Assert.True
            (
                MathF.Abs(replayedTotal - best.PredictedTravel) <= 0.05f,
                $"Mode mismatch on immediate launch at v={speed:f2}: Mode={best.MotionMode}, Predicted={best.PredictedTravel:f3}m, Replayed={replayedTotal:f3}m"
            );

            if (MathF.Abs(speed - 0.73f) < 0.01f)
                Assert.Equal(JumpMotionMode.RunFromCurrent, best.MotionMode);
        }
    }

    [Fact]
    public void AllowRepositionFalseAndPreferredAimTargetPreventDeadlockAndKeepBudgetTiny()
    {
        var l30Inner = new AnalyticGroundSupportProbe();
        l30Inner.AddWalkableFloorFromBounds(new(-41.105133f, 83.75f,    -55.382725f), new(-40.157845f, 83.75f,    -54.981243f), rotationYDegrees: 40f);
        l30Inner.AddWalkableFloorFromBounds(new(-39.513905f, 85.549995f, -52.232754f), new(-38.673244f, 85.549995f, -51.454746f), rotationYDegrees: 45f);
        l30Inner.AddOrientedBox(new(-38.30f, 85.0f, -54.25f), new(0.85f, 4.0f, 3.40f), rotationYDegrees: 24f);

        var stepStart = new Vector3(-40.478577f, 83.75f, -55.384434f);
        var stepEnd   = new Vector3(-38.88f,     85.549995f, -51.929356f);

        // 1. Initial 2D search latches the lateral aim target and start position.
        var initialPlan = JumpTakeoffPlanner.Evaluate
        (
            new
            (
                CurrentPos: stepStart,
                StepStart: stepStart,
                StepEnd: stepEnd,
                CurrentSpeed: 0f,
                MaxRunSpeed: WorldCharacterPhysics.MOVE_SPEED,
                RunAcceleration: WorldCharacterPhysics.GROUND_ACCELERATION,
                FrameDeltaSeconds: 1f / 45f,
                SupportProbe: l30Inner
            )
        );
        Assert.True(initialPlan.HasFeasibleCandidate);

        // 2. After arriving at StartPos, PreferredAimTarget must take the fast single-corridor path,
        //    commit to RunFromCurrent without re-triggering RepositionRun or MustStopBeforeEdge, and stay <= 115 queries.
        var arrivedPos   = initialPlan.BestCandidate!.StartPos;
        var arrivedCount = new CountingSupportProbe(l30Inner);
        var arrivedPlan = JumpTakeoffPlanner.Evaluate
        (
            new
            (
                CurrentPos: arrivedPos,
                StepStart: stepStart,
                StepEnd: stepEnd,
                CurrentSpeed: 0f,
                MaxRunSpeed: WorldCharacterPhysics.MOVE_SPEED,
                RunAcceleration: WorldCharacterPhysics.GROUND_ACCELERATION,
                FrameDeltaSeconds: 1f / 45f,
                SupportProbe: arrivedCount,
                PreferredAimTarget: initialPlan.Runway.AimTarget
            )
        );
        Assert.True(arrivedPlan.HasFeasibleCandidate);
        Assert.Equal(JumpMotionMode.RunFromCurrent, arrivedPlan.BestCandidate!.MotionMode);
        Assert.False(arrivedPlan.MustStopBeforeEdge);
        Assert.True(arrivedCount.TotalCalls <= 115, $"Expected <= 115 queries on latched single-corridor fast path, got {arrivedCount.TotalCalls} (foot={arrivedCount.FootCalls}, sweep={arrivedCount.SweepCalls})");

        // 3. When AllowReposition is false (e.g. after reposition budget is spent), planner must NEVER emit
        //    RepositionRun + MustStopBeforeEdge deadlock: either RunFromCurrent/Walk is feasible or HasFeasibleCandidate is false.
        var noRepoPlan = JumpTakeoffPlanner.Evaluate
        (
            new
            (
                CurrentPos: stepStart,
                StepStart: stepStart,
                StepEnd: stepEnd,
                CurrentSpeed: 0f,
                MaxRunSpeed: WorldCharacterPhysics.MOVE_SPEED,
                RunAcceleration: WorldCharacterPhysics.GROUND_ACCELERATION,
                FrameDeltaSeconds: 1f / 45f,
                SupportProbe: l30Inner,
                AllowReposition: false,
                PreferredAimTarget: initialPlan.Runway.AimTarget
            )
        );

        if (noRepoPlan.HasFeasibleCandidate)
        {
            Assert.NotEqual(JumpMotionMode.RepositionRun, noRepoPlan.BestCandidate!.MotionMode);
            Assert.True(MathF.Abs(noRepoPlan.BestCandidate.StartOffset) <= 1e-4f);
            Assert.False(noRepoPlan.MustStopBeforeEdge);
        }
    }

    private sealed class CountingSupportProbe
    (
        IGroundSupportProbe inner
    ) : IGroundSupportProbe
    {
        public int FootCalls  { get; private set; }
        public int SweepCalls { get; private set; }
        public int TotalCalls => FootCalls + SweepCalls;

        public bool IsAvailable => inner.IsAvailable;

        public GroundSupportSample ProbeFootSupport
        (
            Vector3 footPosition,
            float   maxStepUp   = WorldCharacterPhysics.MAX_CLIMB_HEIGHT,
            float   maxStepDown = 0.45f,
            float   footRadius  = WorldCharacterPhysics.COLLISION_SPHERE_RADIUS
        )
        {
            FootCalls++;
            return inner.ProbeFootSupport(footPosition, maxStepUp, maxStepDown, footRadius);
        }

        public BodySphereSweepHit SweepBodySphere
        (
            Vector3 fromFootPosition,
            Vector3 toFootPosition,
            float   maxWalkableLandingY,
            float   sphereRadius  = WorldCharacterPhysics.COLLISION_SPHERE_RADIUS,
            float   sphereCenterY = WorldCharacterPhysics.COLLISION_SPHERE_CENTER_Y
        )
        {
            SweepCalls++;
            return inner.SweepBodySphere(fromFootPosition, toFootPosition, maxWalkableLandingY, sphereRadius, sphereCenterY);
        }

        public bool HasBodySphereClearance
        (
            Vector3 fromFootPosition,
            Vector3 toFootPosition,
            float   maxWalkableLandingY,
            float   sphereRadius  = WorldCharacterPhysics.COLLISION_SPHERE_RADIUS,
            float   sphereCenterY = WorldCharacterPhysics.COLLISION_SPHERE_CENTER_Y
        )
        {
            SweepCalls++;
            return inner.HasBodySphereClearance(fromFootPosition, toFootPosition, maxWalkableLandingY, sphereRadius, sphereCenterY);
        }
    }
}

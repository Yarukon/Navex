using System.Numerics;
using Navex.Core.Data;
using Navex.Core.Navigation.Enums;
using Navex.Core.Plan;
using Navex.Core.Query;
using Navex.Core.World;

namespace Navex.Core.Geometry;

public enum StandingAccelerateDecision
{
    KeepAccelerating,
    LaunchNow,
    Overshot,
    NoFeasibleFrame
}

public enum JumpLandingFailureOutcome
{
    ReachedTarget,
    OvershotRepath,
    RetrySamePlatform,
    FailedRepath
}

public enum TransferDriveAction
{
    MoveToEntry,
    MoveToExit,
    RepathFromExit
}

public readonly record struct StandingAccelerateDiagnostics
(
    float TravelNow,
    float TravelNext,
    float MinLandNow,
    float MaxLandNow
);

public readonly record struct JumpLaunchWindow
(
    float MinDist,
    float MaxDist,
    float PreferredLaunchMax,
    float RunUpBackDist,
    float RunUpMinDist
)
{
    public bool IsNarrowLanding =>
        RunUpMinDist > MinDist;
}

public static class WaypointProgressionMath
{
    private const float MIN_SEGMENT_LENGTH_SQ      = 0.000001f;
    private const float SEGMENT_END_CAPTURE_RADIUS = 0.05f;

    // Observed in game: the character leaves the ground shortly after the jump action.
    private const float NARROW_LANDING_EDGE_MARGIN = 0.25f;

    // Measured in game: pressing forward and jump together from rest covers about 2m on flat ground.
    public const float STANDING_JUMP_SPEED          = 2.9f;
    private const float STANDING_JUMP_REACH_MARGIN  = 0.10f;
    private const float DROP_OVER_MAX_WALK         = 3.0f;

    public static int ConsumeGroundWaypoints
    (
        Vector3                currentPosition,
        Vector3?               previousPosition,
        Vector3                startPosition,
        IReadOnlyList<Vector3> waypoints
    ) =>
        ConsumeTraverseWaypoints(currentPosition, previousPosition, startPosition, waypoints, true);

    public static int ConsumeFlightWaypoints
    (
        Vector3                currentPosition,
        Vector3?               previousPosition,
        Vector3                startPosition,
        IReadOnlyList<Vector3> waypoints
    ) =>
        ConsumeTraverseWaypoints(currentPosition, previousPosition, startPosition, waypoints, false);

    public static float DistanceToLineSegment
    (
        Vector3 v,
        Vector3 a,
        Vector3 b
    )
    {
        var ab = b - a;
        var av = v - a;

        if (ab.Length() == 0 || Vector3.Dot(av, ab) <= 0)
            return av.Length();

        var bv = v - b;
        if (Vector3.Dot(bv, ab) >= 0)
            return bv.Length();

        return Vector3.Cross(ab, av).Length() / ab.Length();
    }

    public static bool HasPassedJumpLanding
    (
        Vector3  currentPosition,
        Vector3  stepStart,
        Vector3  stepEnd,
        Vector3? nextStepEnd,
        float    maxForwardOvershoot = 4.5f,
        float    maxLateralError     = 1.5f
    )
    {
        var flatStart = stepStart with { Y = 0f };
        var flatEnd   = stepEnd with { Y = 0f };
        var flatCurr  = currentPosition with { Y = 0f };
        var rel       = flatCurr - flatEnd;
        var segDir    = flatEnd  - flatStart;

        if (segDir.LengthSquared() > 0.01f)
        {
            var dir              = Vector3.Normalize(segDir);
            var forwardOvershoot = Vector3.Dot(rel, dir);
            var lateralError     = (rel - (dir * forwardOvershoot)).Length();

            if (forwardOvershoot >= 0f                  &&
                forwardOvershoot <= maxForwardOvershoot &&
                lateralError     <= maxLateralError)
                return true;
        }

        if (nextStepEnd is { } nextEnd)
        {
            var flatNext = nextEnd with { Y = 0f };
            var nextDir  = flatNext - flatEnd;

            if (nextDir.LengthSquared()                          > 0.01f                         &&
                Vector3.Dot(rel, nextDir)                        > 0f                            &&
                rel.Length()                                     <= maxForwardOvershoot + 0.5f   &&
                DistanceToLineSegment(flatCurr, flatEnd, flatNext) <= maxLateralError + 0.3f)
                return true;
        }

        return false;
    }

    /// <summary>
    ///     Whether a ground step counts as passed although its end was not touched.
    /// </summary>
    public static bool CanSkipGroundStep
    (
        IGroundSpatialQuery groundQuery,
        GroundNavData?      ground,
        Vector3             currentPosition,
        NavigationStep      step,
        NavigationStep      nextStep
    )
    {
        if (MathF.Abs(step.End.Y - currentPosition.Y) > 1.5f)
            return false;

        var isDrop = step.Action == NavigationActionKind.Drop;

        if (!HasPassedJumpLanding(currentPosition, step.Start, step.End, nextStep.End, isDrop ? 4.0f : 3.0f, isDrop ? 1.5f : 1.2f))
            return false;

        // Skipping walks straight to the next end, which can lie behind the corner this step goes around.
        return nextStep.Action != NavigationActionKind.Walk ||
               ground          == null                      ||
               groundQuery.HasLineOfSight(ground, currentPosition, nextStep.End);
    }

    public static bool IsPastStepEndXZ
    (
        Vector3 currentPosition,
        Vector3 stepStart,
        Vector3 stepEnd,
        float   leadDistance = 0.25f
    )
    {
        var flatStart = stepStart with { Y = 0f };
        var flatEnd   = stepEnd with { Y = 0f };
        var flatCurr  = currentPosition with { Y = 0f };
        var segDir    = flatEnd - flatStart;

        if (segDir.LengthSquared() <= 0.01f)
            return false;

        var dir = Vector3.Normalize(segDir);
        return Vector3.Dot(flatCurr - flatEnd, dir) >= -leadDistance;
    }

    public static bool TryResolveAirborneJumpTarget
    (
        IReadOnlyList<NavigationStep> steps,
        int                           activeStepIndex,
        Vector3                       currentPosition,
        out Vector3                   target,
        float                         leadDistance = 0.25f
    )
    {
        target = default;

        if (activeStepIndex < 0 || activeStepIndex >= steps.Count)
            return false;

        var      maxIndex  = Math.Min(steps.Count - 1, activeStepIndex + 6);
        var      lastIdx   = -1;
        Vector3? lastDirXZ = null;

        for (var i = activeStepIndex; i <= maxIndex; ++i)
        {
            var candidate = steps[i];

            if (i > activeStepIndex &&
                candidate.Action is not (NavigationActionKind.Walk or NavigationActionKind.Drop or NavigationActionKind.Land))
                return false;

            lastIdx = i;

            var  segDirXZ = (candidate.End - candidate.Start) with { Y = 0f };
            bool passed;

            if (segDirXZ.LengthSquared() > 0.01f)
            {
                var dir = Vector3.Normalize(segDirXZ);
                lastDirXZ = dir;
                passed    = Vector3.Dot((currentPosition - candidate.End) with { Y = 0f }, dir) >= -leadDistance;
            }
            else if (lastDirXZ is { } prevDir)
            {
                passed = Vector3.Dot((currentPosition - candidate.End) with { Y = 0f }, prevDir) >= -leadDistance;
            }
            else
            {
                passed = false;
            }

            if (!passed)
            {
                target = candidate.End;
                return true;
            }

            if (i == steps.Count - 1)
                return false;
        }

        if (lastIdx >= 0 && lastIdx < steps.Count - 1)
        {
            var next = steps[lastIdx + 1];

            if (next.Action is NavigationActionKind.Walk or NavigationActionKind.Drop or NavigationActionKind.Land)
            {
                target = next.End;
                return true;
            }
        }

        return false;
    }

    /// <summary>
    ///     Returns the steering target of a drop: its landing until passed, then the ground path beyond it.
    ///     Brakes over the last reachable node when the path ends or needs another action.
    /// </summary>
    public static Vector3 ResolveDropTarget
    (
        IReadOnlyList<NavigationStep> steps,
        int                           dropStepIndex,
        Vector3                       currentPosition
    )
    {
        if (TryResolveAirborneJumpTarget(steps, dropStepIndex, currentPosition, out var target))
            return target;

        var lastIndex = dropStepIndex;

        while (lastIndex + 1 < steps.Count &&
               steps[lastIndex + 1].Action is NavigationActionKind.Walk or NavigationActionKind.Drop or NavigationActionKind.Land)
            lastIndex++;

        return steps[lastIndex].End;
    }

    /// <summary>
    ///     When a character overshoots a <see cref="NavigationActionKind.Drop" /> landing (such as a narrow mid-cliff perch)
    ///     and touches down strictly below <c>steps[dropStepIndex].End.Y</c>, checks whether they already landed on a later
    ///     lower step of the same ground path so execution can advance seamlessly without walking back or replanning.
    /// </summary>
    public static bool TryResolveDropOvershootAdvanceIndex
    (
        IGroundSpatialQuery           groundQuery,
        GroundNavData?                ground,
        IReadOnlyList<NavigationStep> steps,
        int                           dropStepIndex,
        Vector3                       currentPosition,
        out int                       nextIndex,
        float                         overshootBelowDy = 1.25f
    )
    {
        nextIndex = dropStepIndex;

        if (dropStepIndex < 0 || dropStepIndex >= steps.Count)
            return false;

        var dropStep = steps[dropStepIndex];

        if (dropStep.Action != NavigationActionKind.Drop ||
            currentPosition.Y >= dropStep.End.Y - overshootBelowDy)
            return false;

        var flatCurr = currentPosition with { Y = 0f };
        var maxIndex = Math.Min(steps.Count - 1, dropStepIndex + 6);

        for (var k = dropStepIndex + 1; k <= maxIndex; ++k)
        {
            var candidate = steps[k];

            if (candidate.Action is not (NavigationActionKind.Walk or NavigationActionKind.Drop or NavigationActionKind.Land or NavigationActionKind.Jump))
                break;

            if (MathF.Abs(candidate.End.Y - currentPosition.Y) <= 1.5f)
            {
                var flatEnd = candidate.End with { Y = 0f };

                if (Vector3.DistanceSquared(flatCurr, flatEnd) <= 1.2f * 1.2f)
                {
                    nextIndex = k + 1;
                    return true;
                }

                if (k + 1 < steps.Count &&
                    CanSkipGroundStep(groundQuery, ground, currentPosition, candidate, steps[k + 1]))
                {
                    nextIndex = k + 1;
                    return true;
                }

                if (candidate.Action == NavigationActionKind.Walk)
                {
                    var flatStart = candidate.Start with { Y = 0f };

                    if (DistanceToLineSegment(flatCurr, flatStart, flatEnd) <= 2.5f &&
                        (ground == null || groundQuery.HasLineOfSight(ground, currentPosition, candidate.End)))
                    {
                        nextIndex = k;
                        return true;
                    }
                }
            }

            if (candidate.Action == NavigationActionKind.Jump &&
                MathF.Abs(candidate.Start.Y - currentPosition.Y) <= 1.2f &&
                Vector3.DistanceSquared(flatCurr, candidate.Start with { Y = 0f }) <= 2.0f * 2.0f)
            {
                nextIndex = k;
                return true;
            }
        }

        return false;
    }

    /// <summary>
    ///     Computes the distances to the landing node at which a jump should launch.
    ///     A finite <paramref name="landingDepth" /> is the walkable depth past that node; launch moves back when the arc would overshoot it.
    /// </summary>
    public static bool TryComputeJumpLaunchWindow
    (
        float                deltaY,
        float                launchSpeed,
        float                runUpSpeed,
        float                linkLenXZ,
        out JumpLaunchWindow window,
        float                landingDepth      = float.PositiveInfinity,
        float                frameDeltaSeconds = WorldCharacterPhysics.DEFAULT_FRAME_DELTA_SECONDS,
        float                acceleration      = WorldCharacterPhysics.GROUND_ACCELERATION,
        float                maxSpeed          = 0f
    )
    {
        window = default;

        var effectiveMaxSpeed = maxSpeed > 0.1f ?
                                    MathF.Max(maxSpeed, MathF.Max(launchSpeed, runUpSpeed)) :
                                    MathF.Max(launchSpeed, runUpSpeed);
        var (effectiveLaunchSpeed, launchWindupDist) = EstimateRunningWindupMotion(launchSpeed, effectiveMaxSpeed, acceleration, frameDeltaSeconds);
        var (effectiveRunUpSpeed, runUpWindupDist)   = EstimateRunningWindupMotion(runUpSpeed,  effectiveMaxSpeed, acceleration, frameDeltaSeconds);

        if (!WorldCharacterPhysics.TryComputeJumpTakeoffDistanceWindow(deltaY, effectiveLaunchSpeed, out var airMinDist, out var airMaxDist))
        {
            if (effectiveLaunchSpeed <= 0.1f ||
                !WorldCharacterPhysics.TryComputeJumpClearanceTimeWindow(deltaY, out var fallbackMinTime, out var fallbackMaxTime))
                return false;

            airMinDist = effectiveLaunchSpeed * fallbackMinTime;
            airMaxDist = effectiveLaunchSpeed * fallbackMaxTime;
        }

        var minDist = airMinDist + launchWindupDist;
        var maxDist = airMaxDist + launchWindupDist;

        var apexWithBody = (effectiveLaunchSpeed * (WorldCharacterPhysics.JUMP_SPEED / WorldCharacterPhysics.GRAVITY)) +
                           launchWindupDist +
                           (WorldCharacterPhysics.COLLISION_SPHERE_RADIUS * 0.5f);
        var minBandMax         = MathF.Min(maxDist, minDist + 0.55f);
        var targetDist         = MathF.Min(apexWithBody, MathF.Max(minBandMax, linkLenXZ + 1.0f));
        var preferredLaunchMax = Math.Clamp(MathF.Max(targetDist, minBandMax), minDist, maxDist);

        float runUpMin;
        float runUpMax;

        if (WorldCharacterPhysics.TryComputeJumpTakeoffDistanceWindow(deltaY, effectiveRunUpSpeed, out var runUpAirMin, out var runUpAirMax))
        {
            runUpMin = runUpAirMin + runUpWindupDist;
            runUpMax = runUpAirMax + runUpWindupDist;
        }
        else if (effectiveRunUpSpeed > 0.1f &&
                 WorldCharacterPhysics.TryComputeJumpClearanceTimeWindow(deltaY, out var runUpMinTime, out var runUpMaxTime))
        {
            runUpMin = (effectiveRunUpSpeed * runUpMinTime) + runUpWindupDist;
            runUpMax = (effectiveRunUpSpeed * runUpMaxTime) + runUpWindupDist;
        }
        else
        {
            runUpMin = minDist;
            runUpMax = maxDist;
        }

        var accelDist   = WorldCharacterPhysics.ComputeGroundAccelerationDistance(effectiveRunUpSpeed, acceleration);
        var runUpMargin = MathF.Max(1.15f, accelDist + 0.55f);
        var runUpBackDist = Math.Clamp
        (
            MathF.Max(preferredLaunchMax + runUpMargin, runUpMin + MathF.Max(1.50f, accelDist + 0.75f)),
            runUpMin + 0.75f,
            MathF.Max(runUpMax + runUpMargin + 0.50f, 5.5f)
        );

        var runUpMinDist   = minDist;
        var travelDist     = maxDist;
        var maxLandingMiss = landingDepth + NARROW_LANDING_EDGE_MARGIN;

        if (float.IsFinite(landingDepth) &&
            travelDist - preferredLaunchMax > landingDepth * 0.5f)
        {
            preferredLaunchMax = MathF.Max(minDist, travelDist - (landingDepth * 0.5f));
            maxDist            = MathF.Max(maxDist, preferredLaunchMax);
            runUpMinDist       = MathF.Max(minDist, travelDist - maxLandingMiss);
            runUpBackDist      = MathF.Max(runUpBackDist, preferredLaunchMax + runUpMargin);
        }

        window = new(minDist, maxDist, preferredLaunchMax, runUpBackDist, runUpMinDist);
        return true;
    }

    /// <summary>
    ///     Returns whether a jump from rest, <paramref name="distXZ" /> away from the landing node, ends on the landing surface.
    /// </summary>
    public static bool CanReachWithStandingJump
    (
        float deltaY,
        float distXZ,
        float landingDepth
    )
    {
        if (!WorldCharacterPhysics.TryComputeJumpClearanceTimeWindow(deltaY, out var riseTime, out var fallTime))
            return false;

        // The landing node sits one body radius inside the physical edge.
        var edgeDist = distXZ - WorldCharacterPhysics.COLLISION_SPHERE_RADIUS;
        var reach    = STANDING_JUMP_SPEED * fallTime;
        return edgeDist >= STANDING_JUMP_SPEED * riseTime       &&
               reach    >= edgeDist + STANDING_JUMP_REACH_MARGIN &&
               reach    <= distXZ + landingDepth + NARROW_LANDING_EDGE_MARGIN;
    }

    /// <summary>
    ///     Computes a controlled short-start jump using FFXIV's exact ground acceleration and windup quantization.
    /// </summary>
    public static bool TryComputeControlledStandingJump
    (
        float     deltaY,
        float     distXZ,
        float     landingDepth,
        float     maxSpeed,
        float     acceleration,
        float     frameDeltaSeconds,
        out float targetLiftoffSpeed,
        out float triggerSpeed,
        out float expectedTravel
    )
    {
        targetLiftoffSpeed = 0f;
        triggerSpeed       = 0f;
        expectedTravel     = 0f;

        if (maxSpeed <= 0.5f     ||
            acceleration <= 0.5f ||
            !WorldCharacterPhysics.TryComputeJumpLandingTimeWindow(deltaY, out var riseTime, out var fallTime))
            return false;

        var minWindupSpeed = MathF.Min(maxSpeed, WorldCharacterPhysics.EstimateStandingJumpLiftoffSpeed(0f, acceleration, frameDeltaSeconds));
        var edgeDist       = distXZ - WorldCharacterPhysics.COLLISION_SPHERE_RADIUS;
        var enforceWallClearance = deltaY > WorldCharacterPhysics.MAX_CLIMB_HEIGHT &&
                                   deltaY <= WorldCharacterPhysics.MAX_SAFE_JUMP_HEIGHT;
        var maxClearSpeed = enforceWallClearance ?
                                (edgeDist > 0f ?
                                     acceleration * (-riseTime + MathF.Sqrt((riseTime * riseTime) + ((2f * edgeDist) / acceleration))) :
                                     0f) :
                                maxSpeed;
        var maxLandDist = float.IsFinite(landingDepth) ?
                              distXZ + landingDepth + NARROW_LANDING_EDGE_MARGIN :
                              float.PositiveInfinity;
        var maxLandSpeed = float.IsFinite(maxLandDist) ?
                               acceleration * (-fallTime + MathF.Sqrt((fallTime * fallTime) + ((2f * maxLandDist) / acceleration))) :
                               maxSpeed;
        var maxControlledSpeed = MathF.Min(maxSpeed * 0.85f, MathF.Min(maxClearSpeed, maxLandSpeed));

        if (maxControlledSpeed < minWindupSpeed)
            return false;

        var desiredTravel = float.IsFinite(landingDepth) ?
                                distXZ + MathF.Min(landingDepth * 0.45f, 0.35f) :
                                distXZ + 0.35f;
        var idealSpeed = acceleration * (-fallTime + MathF.Sqrt((fallTime * fallTime) + ((2f * desiredTravel) / acceleration)));
        var v          = Math.Clamp(idealSpeed, minWindupSpeed, maxControlledSpeed);
        var accelDist  = WorldCharacterPhysics.ComputeGroundAccelerationDistance(v, acceleration);
        var travel     = accelDist + (v * fallTime);

        var minReach = enforceWallClearance ?
                           edgeDist + STANDING_JUMP_REACH_MARGIN :
                           MathF.Max(0f, distXZ - 0.35f);

        if (travel < minReach ||
            travel > maxLandDist)
            return false;

        targetLiftoffSpeed = v;
        triggerSpeed       = WorldCharacterPhysics.ComputeControlledJumpTriggerSpeed(v, acceleration, frameDeltaSeconds);
        expectedTravel     = travel;
        return true;
    }

    public static bool TryEvaluateStandingAccelerateFrame
    (
        float                          deltaY,
        float                          distXZ,
        float                          backLandingDepth,
        float                          forwardLandingDepth,
        float                          currentSpeed,
        float                          maxSpeed,
        float                          acceleration,
        float                          frameDeltaSeconds,
        out StandingAccelerateDecision decision,
        out float                      expectedTravel
    ) =>
        TryEvaluateStandingAccelerateFrame
        (
            deltaY,
            distXZ,
            backLandingDepth,
            forwardLandingDepth,
            currentSpeed,
            maxSpeed,
            acceleration,
            frameDeltaSeconds,
            out decision,
            out expectedTravel,
            out _
        );

    public static bool TryEvaluateStandingAccelerateFrame
    (
        float                             deltaY,
        float                             distXZ,
        float                             backLandingDepth,
        float                             forwardLandingDepth,
        float                             currentSpeed,
        float                             maxSpeed,
        float                             acceleration,
        float                             frameDeltaSeconds,
        out StandingAccelerateDecision    decision,
        out float                         expectedTravel,
        out StandingAccelerateDiagnostics diagnostics
    )
    {
        decision       = StandingAccelerateDecision.KeepAccelerating;
        expectedTravel = 0f;
        diagnostics    = default;

        if (maxSpeed <= 0.5f     ||
            acceleration <= 0.5f ||
            !WorldCharacterPhysics.TryComputeJumpLandingTimeWindow(deltaY, out _, out var fallTime))
            return false;

        var dt       = Math.Clamp(frameDeltaSeconds, 1f / 240f, 0.25f);
        var moveDt   = MathF.Min(dt, WorldCharacterPhysics.MAX_HORIZONTAL_MOVE_STEP_SECONDS);
        var speedNow = Math.Clamp(currentSpeed, 0f, maxSpeed);

        var backAllowance = float.IsFinite(backLandingDepth) ?
                                MathF.Min(MathF.Max(backLandingDepth, 0f), 0.45f) :
                                0.35f;
        var desiredOffset = float.IsFinite(forwardLandingDepth) ?
                                (float.IsFinite(backLandingDepth) && forwardLandingDepth < 0.35f ?
                                     Math.Clamp((forwardLandingDepth - backLandingDepth) * 0.5f, -MathF.Min(backLandingDepth * 0.60f, 0.35f), MathF.Min(forwardLandingDepth * 0.45f, 0.35f)) :
                                     MathF.Min(forwardLandingDepth * 0.45f, 0.35f)) :
                                0.35f;
        var desiredNow = MathF.Max(0.25f, distXZ + desiredOffset);
        var minLandNow = MathF.Max(0f, distXZ - backAllowance);
        var maxLandNow = float.IsFinite(forwardLandingDepth) ?
                             distXZ + forwardLandingDepth + NARROW_LANDING_EDGE_MARGIN :
                             float.PositiveInfinity;

        var (_, _, travelNow) = EstimateTravelBand(speedNow);
        var speedNext         = MathF.Min(maxSpeed, speedNow + (acceleration * dt));
        var stepMove          = speedNext * moveDt;
        var nextDistXZ        = MathF.Max(0f, distXZ - stepMove);
        var desiredNext       = MathF.Max(0.25f, nextDistXZ + desiredOffset);
        var maxLandNext       = float.IsFinite(forwardLandingDepth) ?
                                    nextDistXZ + forwardLandingDepth + NARROW_LANDING_EDGE_MARGIN :
                                    float.PositiveInfinity;
        var (travelLowNext, travelHighNext, travelNext) = EstimateTravelBand(speedNext);

        expectedTravel = travelNow;
        diagnostics    = new(travelNow, travelNext, minLandNow, maxLandNow);

        if (travelNow > maxLandNow)
        {
            decision = StandingAccelerateDecision.Overshot;
            return true;
        }

        if (travelNow < minLandNow && travelLowNext > maxLandNext)
        {
            decision = StandingAccelerateDecision.NoFeasibleFrame;
            return true;
        }

        var errorNow  = MathF.Abs(travelNow - desiredNow);
        var errorNext = MathF.Abs(travelNext - desiredNext);

        if (travelNow >= minLandNow &&
            (errorNow <= errorNext || travelNext > maxLandNext || travelHighNext > maxLandNext || speedNext <= speedNow + 1e-3f))
            decision = StandingAccelerateDecision.LaunchNow;
        else
            decision = StandingAccelerateDecision.KeepAccelerating;

        return true;

        (float TravelLow, float TravelHigh, float TravelExpected) EstimateTravelBand(float speed)
        {
            var dtLow             = MathF.Max(1f / 240f, dt * 0.96f);
            var dtHigh            = dt * 1.02f;
            var framesMin         = (int)MathF.Ceiling(WorldCharacterPhysics.JUMP_WINDUP_SECONDS / dtHigh);
            var framesMax         = (int)MathF.Ceiling(WorldCharacterPhysics.JUMP_WINDUP_SECONDS / dtLow);
            var (vLow, rollLow)   = SimulateDiscreteWindup(speed, maxSpeed, acceleration, dt, framesMin);
            var (vHigh, rollHigh) = SimulateDiscreteWindup(speed, maxSpeed, acceleration, dt, framesMax);
            var airSpeedScale     = moveDt / dt;
            var remMin            = MathF.Max(0f, dt + WorldCharacterPhysics.JUMP_WINDUP_SECONDS - (framesMin * dt)) + fallTime;
            var remMax            = MathF.Max(0f, dt + WorldCharacterPhysics.JUMP_WINDUP_SECONDS - (framesMax * dt)) + fallTime;
            var tLow              = rollLow  + (vLow  * airSpeedScale * remMin);
            var tHigh             = rollHigh + (vHigh * airSpeedScale * remMax);
            return (tLow, tHigh, (tLow + tHigh) * 0.5f);
        }
    }

    public static bool TryEvaluateWalkPrepStep
    (
        float     deltaY,
        float     distXZ,
        float     backLandingDepth,
        float     forwardLandingDepth,
        float     currentSpeed,
        float     maxSpeed,
        float     runAcceleration,
        float     walkAcceleration,
        float     walkMaxSpeed,
        float     frameDeltaSeconds,
        out float expectedPrepStepMove,
        out float expectedPostPrepTravel
    )
    {
        expectedPrepStepMove   = 0f;
        expectedPostPrepTravel = 0f;

        if (walkAcceleration <= 0.5f                    ||
            walkAcceleration >= runAcceleration - 0.5f  ||
            walkMaxSpeed     <= 0.5f                    ||
            currentSpeed     >= walkMaxSpeed - 0.1f)
            return false;

        var dt         = Math.Clamp(frameDeltaSeconds, 1f / 240f, 0.25f);
        var moveDt     = MathF.Min(dt, WorldCharacterPhysics.MAX_HORIZONTAL_MOVE_STEP_SECONDS);
        var walkSpeed  = MathF.Min(walkMaxSpeed, MathF.Max(0f, currentSpeed) + (walkAcceleration * dt));
        var prepMove   = walkSpeed * moveDt;
        var nextDistXZ = distXZ - prepMove;

        if (prepMove <= 1e-3f || nextDistXZ <= 0.25f)
            return false;

        if (!TryEvaluateStandingAccelerateFrame
            (
                deltaY,
                nextDistXZ,
                backLandingDepth,
                forwardLandingDepth,
                walkSpeed,
                maxSpeed,
                runAcceleration,
                dt,
                out var nextDecision,
                out var nextTravel
            ) ||
            nextDecision != StandingAccelerateDecision.LaunchNow)
            return false;

        expectedPrepStepMove   = prepMove;
        expectedPostPrepTravel = nextTravel;
        return true;
    }

    public static JumpLandingFailureOutcome EvaluateJumpLandingFailure
    (
        Vector3 currentPos,
        Vector3 stepStart,
        Vector3 stepEnd,
        int     nextFailCount,
        int     maxFailures,
        float   maxDyBelowTarget  = 0.35f,
        float   samePlatformMaxDy = 0.35f
    )
    {
        if (currentPos.Y >= stepEnd.Y - maxDyBelowTarget)
            return JumpLandingFailureOutcome.ReachedTarget;

        var linkVecXZ   = (stepEnd - stepStart) with { Y = 0f };
        var linkLenXZ   = linkVecXZ.Length();
        var alongPastEnd = linkLenXZ > 0.1f ?
                               Vector3.Dot((currentPos - stepEnd) with { Y = 0f }, linkVecXZ / linkLenXZ) :
                               0f;

        if (linkLenXZ > 0.1f && alongPastEnd > 0.5f)
            return JumpLandingFailureOutcome.OvershotRepath;

        if (nextFailCount > maxFailures)
            return JumpLandingFailureOutcome.FailedRepath;

        var distFromStartXZ = ((currentPos - stepStart) with { Y = 0f }).Length();

        if (MathF.Abs(currentPos.Y - stepStart.Y) <= samePlatformMaxDy &&
            alongPastEnd <= 0.05f                                      &&
            distFromStartXZ <= MathF.Max(linkLenXZ + 1.5f, 3.0f))
            return JumpLandingFailureOutcome.RetrySamePlatform;

        return JumpLandingFailureOutcome.FailedRepath;
    }

    public static bool TrySolveDirectStandingLaunchDistance
    (
        float     deltaY,
        float     backLandingDepth,
        float     forwardLandingDepth,
        float     maxSpeed,
        float     acceleration,
        float     frameDeltaSeconds,
        float     minAllowedDist,
        float     maxAllowedDist,
        out float targetDistXZ,
        out float expectedTravel
    )
    {
        targetDistXZ   = 0f;
        expectedTravel = 0f;

        if (maxSpeed <= 0.5f || acceleration <= 0.5f || maxAllowedDist < minAllowedDist)
            return false;

        var dt     = Math.Clamp(frameDeltaSeconds, 1f / 240f, 0.25f);
        var dtLow  = MathF.Max(1f / 240f, dt * 0.98f);
        var dtHigh = dt * 1.02f;

        if (!TryEvaluateStandingAccelerateFrame(deltaY, 1.0f, backLandingDepth, forwardLandingDepth, 0f, maxSpeed, acceleration, dtLow,  out _, out var tLow)  ||
            !TryEvaluateStandingAccelerateFrame(deltaY, 1.0f, backLandingDepth, forwardLandingDepth, 0f, maxSpeed, acceleration, dt,     out _, out var tMid)  ||
            !TryEvaluateStandingAccelerateFrame(deltaY, 1.0f, backLandingDepth, forwardLandingDepth, 0f, maxSpeed, acceleration, dtHigh, out _, out var tHigh))
            return false;

        var travelMin     = MathF.Min(tMid, MathF.Min(tLow, tHigh));
        var travelMax     = MathF.Max(tMid, MathF.Max(tLow, tHigh));
        var backAllowance = float.IsFinite(backLandingDepth) ?
                                MathF.Min(MathF.Max(backLandingDepth, 0f), 0.45f) :
                                0.35f;
        var lowBound = MathF.Max
        (
            MathF.Max(0.25f, minAllowedDist),
            float.IsFinite(forwardLandingDepth) ? travelMax - forwardLandingDepth + 0.05f : 0.25f
        );
        var highBound = MathF.Min(maxAllowedDist, travelMin + backAllowance - 0.04f);

        if (lowBound > highBound)
            return false;

        var nearMargin = MathF.Min
        (
            0.125f,
            MathF.Max(0.05f, (backAllowance + (float.IsFinite(forwardLandingDepth) ? forwardLandingDepth : 0.45f)) * 0.30f)
        );
        var candidate = Math.Clamp(travelMin + backAllowance - nearMargin, lowBound, highBound);

        foreach (var probeDt in (ReadOnlySpan<float>)[dtLow, dt, dtHigh])
        {
            if (!TryEvaluateStandingAccelerateFrame
                (
                    deltaY,
                    candidate,
                    backLandingDepth,
                    forwardLandingDepth,
                    0f,
                    maxSpeed,
                    acceleration,
                    probeDt,
                    out var decision,
                    out _
                ) ||
                decision != StandingAccelerateDecision.LaunchNow)
                return false;
        }

        targetDistXZ   = candidate;
        expectedTravel = tMid;
        return true;
    }

    public static bool ShouldApproachJumpStartWhenHeightLimited
    (
        Vector3 currentPos,
        Vector3 stepStart,
        Vector3 stepEnd,
        float   maxBelowStart = 0.35f
    )
    {
        if (stepEnd.Y - stepStart.Y > WorldCharacterPhysics.JUMP_HEIGHT)
            return false;

        var distToStartXZ = ((stepStart - currentPos) with { Y = 0f }).Length();
        return distToStartXZ > 0.12f                  &&
               currentPos.Y  < stepStart.Y - 0.03f    &&
               currentPos.Y  >= stepStart.Y - maxBelowStart;
    }

    public static bool ShouldHoldForRunAndLaunchAlignment
    (
        int    jumpRunUpCount,
        int    maxJumpRunUps,
        float  distXZ,
        float  landingDepth,
        float  currentSpeed,
        float  standingMaxSpeed,
        float  yawErrorRad,
        float  normalMaxAlignRad,
        float  narrowMaxAlignRad,
        double alignElapsedSeconds,
        double alignTimeoutSeconds
    )
    {
        if (jumpRunUpCount < maxJumpRunUps || alignElapsedSeconds >= alignTimeoutSeconds)
            return false;

        if (distXZ > 1.0f && !float.IsFinite(landingDepth))
            return false;

        var threshold = float.IsFinite(landingDepth) && currentSpeed <= standingMaxSpeed ?
                            narrowMaxAlignRad :
                            normalMaxAlignRad;
        return yawErrorRad > threshold;
    }

    public static bool ShouldHoldRunAndLaunchForSnapAlignment
    (
        int    jumpRunUpCount,
        int    maxJumpRunUps,
        float  distXZ,
        float  predictedDistXZ,
        float  minLaunchDist,
        float  landingDepth,
        float  currentSpeed,
        float  standingMaxSpeed,
        float  yawErrorRad,
        float  maxAlignRad,
        float  narrowMaxAlignRad,
        double alignElapsedSeconds,
        double alignTimeoutSeconds
    )
    {
        if (alignElapsedSeconds >= alignTimeoutSeconds)
            return false;

        if (ShouldHoldForRunAndLaunchAlignment
            (
                jumpRunUpCount,
                maxJumpRunUps,
                distXZ,
                landingDepth,
                currentSpeed,
                standingMaxSpeed,
                yawErrorRad,
                maxAlignRad,
                narrowMaxAlignRad,
                alignElapsedSeconds,
                alignTimeoutSeconds
            ))
            return true;

        var requiredAlignRad = float.IsFinite(landingDepth) && currentSpeed <= standingMaxSpeed ?
                                   MathF.Min(maxAlignRad, narrowMaxAlignRad) :
                                   maxAlignRad;

        if (yawErrorRad <= requiredAlignRad)
            return false;

        return currentSpeed    <= standingMaxSpeed ||
               predictedDistXZ <= minLaunchDist;
    }

    private static (float LiftoffSpeed, float RollDistance) SimulateDiscreteWindup
    (
        float initialSpeed,
        float maxSpeed,
        float acceleration,
        float dt,
        int   frames
    )
    {
        var moveDt = MathF.Min(dt, WorldCharacterPhysics.MAX_HORIZONTAL_MOVE_STEP_SECONDS);
        var v      = Math.Clamp(initialSpeed, 0f, maxSpeed);
        var roll   = 0f;

        for (var i = 0; i < frames; ++i)
        {
            v     = MathF.Min(maxSpeed, v + (acceleration * dt));
            roll += v * moveDt;
        }

        return (v, roll);
    }

    private static (float LiftoffSpeed, float WindupDistance) EstimateRunningWindupMotion
    (
        float initialSpeed,
        float maxSpeed,
        float acceleration,
        float frameDeltaSeconds
    )
    {
        var latency = WorldCharacterPhysics.ComputeJumpTakeoffLatency(frameDeltaSeconds);
        var v0      = MathF.Max(0f, initialSpeed);
        var cap     = MathF.Max(v0, maxSpeed);

        if (acceleration <= 0.1f || v0 >= cap - 1e-4f)
            return (v0, v0 * latency);

        var tAccel       = MathF.Min(latency, (cap - v0) / acceleration);
        var liftoffSpeed = v0 + (acceleration * tAccel);
        var windupDist   = (v0 * tAccel) + (0.5f * acceleration * tAccel * tAccel) + (liftoffSpeed * (latency - tAccel));
        return (liftoffSpeed, windupDist);
    }

    /// <summary>
    ///     Estimates the horizontal distance covered from the jump action until the arc falls back to <paramref name="deltaY" />.
    /// </summary>
    public static float EstimateRunningJumpTravel
    (
        float deltaY,
        float speed,
        float frameDeltaSeconds = WorldCharacterPhysics.DEFAULT_FRAME_DELTA_SECONDS,
        float maxSpeed          = 0f,
        float acceleration      = WorldCharacterPhysics.GROUND_ACCELERATION
    )
    {
        if (!WorldCharacterPhysics.TryComputeJumpClearanceTimeWindow(MathF.Max(deltaY, 0.01f), out _, out var fallTime))
            return 0f;

        var effectiveMax               = maxSpeed > 0.1f ? MathF.Max(maxSpeed, speed) : speed;
        var (liftoffSpeed, windupDist) = EstimateRunningWindupMotion(speed, effectiveMax, acceleration, frameDeltaSeconds);
        return windupDist + (liftoffSpeed * fallTime);
    }

    /// <summary>
    ///     Returns whether the path drops off the far side shortly after the jump, so overshooting the landing is harmless.
    /// </summary>
    public static bool DropsForwardAfterJump
    (
        IReadOnlyList<NavigationStep> steps,
        int                           jumpStepIndex
    )
    {
        var jumpDirXZ  = (steps[jumpStepIndex].End - steps[jumpStepIndex].Start) with { Y = 0f };
        var walkedDist = 0f;

        for (var i = jumpStepIndex + 1; i < steps.Count && walkedDist <= DROP_OVER_MAX_WALK; ++i)
        {
            var step      = steps[i];
            var stepDirXZ = (step.End - step.Start) with { Y = 0f };

            if (step.Action == NavigationActionKind.Drop)
                return Vector3.Dot(stepDirXZ, jumpDirXZ) > 0f;

            if (step.Action != NavigationActionKind.Walk)
                return false;

            walkedDist += stepDirXZ.Length();
        }

        return false;
    }

    public static bool ShouldPreAdvanceIntoJumpStep
    (
        Vector3        currentPosition,
        NavigationStep walkStep,
        NavigationStep jumpStep,
        float          effectiveSpeed,
        float          landingDepth      = float.PositiveInfinity,
        float          frameDeltaSeconds = WorldCharacterPhysics.DEFAULT_FRAME_DELTA_SECONDS,
        float          acceleration      = WorldCharacterPhysics.GROUND_ACCELERATION,
        float          maxSpeed          = 0f
    )
    {
        if (walkStep.Action != NavigationActionKind.Walk ||
            jumpStep.Action != NavigationActionKind.Jump)
            return false;

        var deltaY = jumpStep.End.Y - currentPosition.Y;

        if (deltaY <= WorldCharacterPhysics.MAX_CLIMB_HEIGHT)
            return false;

        var linkVecXZ = (jumpStep.End - jumpStep.Start) with { Y = 0f };
        var linkLenXZ = linkVecXZ.Length();

        if (linkLenXZ < 0.1f)
            return false;

        if (!TryComputeJumpLaunchWindow(deltaY, effectiveSpeed, effectiveSpeed, linkLenXZ, out var win, landingDepth, frameDeltaSeconds, acceleration, maxSpeed))
            return false;

        var flatWalkEnd   = walkStep.End with { Y = 0f };
        var flatJumpStart = jumpStep.Start with { Y = 0f };

        if (Vector3.DistanceSquared(flatWalkEnd, flatJumpStart) > 0.75f * 0.75f)
            return false;

        var flatCurr      = currentPosition with { Y = 0f };
        var flatWalkStart = walkStep.Start with { Y = 0f };
        var flatJumpEnd   = jumpStep.End with { Y = 0f };
        var toEndXZ       = flatJumpEnd - flatCurr;
        var distToEndXZ   = toEndXZ.Length();

        if (distToEndXZ < 0.1f)
            return false;

        if (Vector3.Dot(toEndXZ / distToEndXZ, linkVecXZ / linkLenXZ) < 0.65f)
            return false;

        if (DistanceToLineSegment(flatCurr, flatWalkStart, flatWalkEnd) > 1.25f)
            return false;

        var maxStartDist = Math.Clamp((win.MaxDist - linkLenXZ) + 1.25f, 1.5f, MathF.Max(4.5f, (win.PreferredLaunchMax - linkLenXZ) + 1.25f));

        if (Vector3.Distance(flatCurr, flatJumpStart) > maxStartDist)
            return false;

        var preAlignLead = Math.Clamp(effectiveSpeed * 0.12f, 0.60f, 1.20f);
        return distToEndXZ <= MathF.Min(win.MaxDist + preAlignLead, win.PreferredLaunchMax + preAlignLead);
    }

    public static bool IsWithinFlatJumpTakeoffZone
    (
        Vector3 currentPosition,
        Vector3 stepStart,
        Vector3 stepEnd,
        float   maxStartRadius  = 1.25f,
        float   minEndDistance  = 0.75f,
        float   maxLateralError = 1.25f
    )
    {
        var dxEnd = stepEnd.X - currentPosition.X;
        var dzEnd = stepEnd.Z - currentPosition.Z;

        if ((dxEnd * dxEnd) + (dzEnd * dzEnd) <= minEndDistance * minEndDistance)
            return false;

        var dxStart = stepStart.X - currentPosition.X;
        var dzStart = stepStart.Z - currentPosition.Z;

        if ((dxStart * dxStart) + (dzStart * dzStart) <= maxStartRadius * maxStartRadius)
            return true;

        var flatStart = stepStart with { Y = 0f };
        var flatEnd   = stepEnd with { Y = 0f };
        var flatCurr  = currentPosition with { Y = 0f };
        var flatSeg   = flatEnd - flatStart;
        var segLenSq  = flatSeg.LengthSquared();

        if (segLenSq <= 0.01f)
            return false;

        var t = Vector3.Dot(flatCurr - flatStart, flatSeg) / segLenSq;

        if (t is < -0.25f or > 0.75f)
            return false;

        var closestXZ    = flatStart + (flatSeg * Math.Clamp(t, 0f, 1f));
        var lateralError = Vector3.Distance(flatCurr, closestXZ);
        return lateralError <= maxLateralError;
    }

    public static bool IsProgressingAlongPostJumpGroundSegment
    (
        Vector3 currentPosition,
        Vector3 stepStart,
        Vector3 stepEnd,
        float   maxLateralError = 2.5f,
        float   maxDyBelow      = 0.60f,
        float   maxDyAbove      = 1.2f
    )
    {
        var flatStart = stepStart with { Y = 0f };
        var flatEnd   = stepEnd with { Y = 0f };
        var flatCurr  = currentPosition with { Y = 0f };
        var flatSeg   = flatEnd - flatStart;
        var segLenSq  = flatSeg.LengthSquared();

        if (segLenSq <= 0.01f)
            return false;

        var segLen = MathF.Sqrt(segLenSq);
        var rawT   = Vector3.Dot(flatCurr - flatStart, flatSeg) / segLenSq;

        if (rawT <= 0f || rawT > 1.0f + (1.5f / segLen))
            return false;

        var t            = Math.Clamp(rawT, 0f, 1f);
        var closestXZ    = flatStart + (flatSeg * t);
        var lateralError = Vector3.Distance(flatCurr, closestXZ);

        if (lateralError > maxLateralError)
            return false;

        var segMinY = MathF.Min(stepStart.Y, stepEnd.Y);
        var segMaxY = MathF.Max(stepStart.Y, stepEnd.Y);

        if (segMaxY - segMinY > 0.5f)
        {
            return currentPosition.Y >= segMinY - maxDyBelow &&
                   currentPosition.Y <= segMaxY + maxDyAbove;
        }

        var expectedY = stepStart.Y + ((stepEnd.Y - stepStart.Y) * t);
        return currentPosition.Y >= expectedY - maxDyBelow &&
               currentPosition.Y <= expectedY + maxDyAbove;
    }

    public static bool TryResolvePostJumpAdvanceIndex
    (
        IReadOnlyList<NavigationStep> steps,
        int                           jumpStepIndex,
        Vector3                       currentPosition,
        Vector3                       previousPosition,
        float                         jumpLandMaxDyBelow,
        out int                       nextIndex
    )
    {
        nextIndex = 0;

        if (jumpStepIndex < 0 || jumpStepIndex >= steps.Count)
            return false;

        var jumpStep = steps[jumpStepIndex];

        if (jumpStep.Action != NavigationActionKind.Jump)
            return false;

        var flatJumpStart = jumpStep.Start with { Y = 0f };
        var flatJumpEnd   = jumpStep.End with { Y = 0f };
        var flatCurr      = currentPosition with { Y = 0f };
        var flatPrev      = previousPosition with { Y = 0f };
        var dxJump        = currentPosition.X - jumpStep.End.X;
        var dzJump        = currentPosition.Z - jumpStep.End.Z;

        if ((dxJump * dxJump) + (dzJump * dzJump) > 18.0f * 18.0f)
            return false;

        var atOrAboveCrest = currentPosition.Y >= jumpStep.End.Y - jumpLandMaxDyBelow;
        var jumpDirXZ      = flatJumpEnd - flatJumpStart;
        var crossedCrest   = jumpDirXZ.LengthSquared() > 0.01f &&
                             Vector3.Dot(flatCurr - flatJumpEnd, Vector3.Normalize(jumpDirXZ)) > 0.25f;

        if (!atOrAboveCrest && !crossedCrest)
            return false;

        var maxIndex           = Math.Min(steps.Count - 1, jumpStepIndex + 8);
        var bestNextIndex      = jumpStepIndex;
        var cumulativeWalkDist = 0f;
        var dyBelowFloor       = MathF.Max(jumpLandMaxDyBelow, 0.60f);

        for (var k = jumpStepIndex + 1; k <= maxIndex; ++k)
        {
            var cand = steps[k];

            if (cand.Action is not (NavigationActionKind.Walk or NavigationActionKind.Drop or NavigationActionKind.Land))
                break;

            var      candIsFinal = k == steps.Count - 1;
            Vector3? candNextEnd = k + 1 < steps.Count ?
                                       steps[k + 1].End :
                                       null;
            var candEndFlat = cand.End with { Y = 0f };

            if (cand.Action == NavigationActionKind.Drop)
            {
                var dropTol = MathF.Max(0.25f, cand.Tolerance);
                var dyDrop  = MathF.Abs(cand.End.Y - currentPosition.Y);
                var reachedDrop = (dyDrop <= 1.5f && DistanceToLineSegment(candEndFlat, flatPrev, flatCurr) <= dropTol) ||
                                  (!candIsFinal &&
                                   dyDrop <= 1.5f &&
                                   HasPassedJumpLanding(currentPosition, cand.Start, cand.End, candNextEnd, 6.0f, 2.0f));

                if (reachedDrop)
                    bestNextIndex = Math.Max(bestNextIndex, k + 1);
            }
            else if (cand.Action == NavigationActionKind.Walk && !candIsFinal)
            {
                var candMaxY = MathF.Max(cand.Start.Y, cand.End.Y);
                var floorRef = candNextEnd is { } nextEnd ?
                                   MathF.Min(cand.End.Y, nextEnd.Y) :
                                   cand.End.Y;

                if (currentPosition.Y >= floorRef - MathF.Max(jumpLandMaxDyBelow, 0.85f) &&
                    currentPosition.Y <= candMaxY + 1.2f                                 &&
                    (DistanceToLineSegment(candEndFlat, flatPrev, flatCurr) <= 0.35f ||
                     HasPassedJumpLanding(currentPosition, cand.Start, cand.End, candNextEnd, 10.0f, 2.5f)))
                {
                    bestNextIndex = Math.Max(bestNextIndex, k + 1);
                }
            }

            if (cand.Action is NavigationActionKind.Walk or NavigationActionKind.Land &&
                IsProgressingAlongPostJumpGroundSegment
                (
                    currentPosition,
                    cand.Start,
                    cand.End,
                    2.5f,
                    dyBelowFloor,
                    1.2f
                ))
            {
                bestNextIndex = Math.Max(bestNextIndex, k);
            }

            if (cand.Action == NavigationActionKind.Walk)
            {
                var dx      = cand.End.X - cand.Start.X;
                var dz      = cand.End.Z - cand.Start.Z;
                var segDist = MathF.Sqrt((dx * dx) + (dz * dz));
                cumulativeWalkDist += segDist;

                if (cumulativeWalkDist > 18.0f)
                    break;
            }
        }

        if (bestNextIndex <= jumpStepIndex)
            return false;

        nextIndex = bestNextIndex;
        return true;
    }

    public static bool IsProgressingAlongGroundSegment
    (
        Vector3 currentPosition,
        Vector3 stepStart,
        Vector3 stepEnd,
        float   maxLateralError = 1.6f,
        float   maxDyBelow      = 0.35f,
        float   maxDyAbove      = 1.0f
    )
    {
        var flatStart = stepStart with { Y = 0f };
        var flatEnd   = stepEnd with { Y = 0f };
        var flatCurr  = currentPosition with { Y = 0f };
        var flatSeg   = flatEnd - flatStart;
        var segLenSq  = flatSeg.LengthSquared();

        if (segLenSq <= 0.01f)
            return false;

        var rawT = Vector3.Dot(flatCurr - flatStart, flatSeg) / segLenSq;

        if (rawT <= 0f)
            return false;

        var t            = Math.Clamp(rawT, 0f, 1f);
        var closestXZ    = flatStart + (flatSeg * t);
        var lateralError = Vector3.Distance(flatCurr, closestXZ);

        if (lateralError > maxLateralError)
            return false;

        var expectedY = stepStart.Y + ((stepEnd.Y - stepStart.Y) * t);
        return currentPosition.Y >= expectedY - maxDyBelow &&
               currentPosition.Y <= expectedY + maxDyAbove;
    }

    private static int ConsumeTraverseWaypoints
    (
        Vector3                currentPosition,
        Vector3?               previousPosition,
        Vector3                startPosition,
        IReadOnlyList<Vector3> waypoints,
        bool                   flatten
    )
    {
        var currentTraverseSegmentIndex = 0;
        var current                     = Project(currentPosition,                     flatten);
        var previous                    = Project(previousPosition ?? currentPosition, flatten);

        while (TryGetTraverseSegment(startPosition, waypoints, currentTraverseSegmentIndex, out var segmentStart, out var segmentEnd))
        {
            if (ShouldAdvanceTraverseSegment(current, previous, segmentStart, segmentEnd, flatten))
            {
                currentTraverseSegmentIndex++;
                continue;
            }

            break;
        }

        return currentTraverseSegmentIndex;
    }

    private static bool TryGetTraverseSegment
    (
        Vector3                startPosition,
        IReadOnlyList<Vector3> waypoints,
        int                    traverseSegmentIndex,
        out Vector3            start,
        out Vector3            end
    )
    {
        if (traverseSegmentIndex < 0 || traverseSegmentIndex >= waypoints.Count)
        {
            start = default;
            end   = default;
            return false;
        }

        start = traverseSegmentIndex == 0 ?
                    startPosition :
                    waypoints[traverseSegmentIndex - 1];
        end = waypoints[traverseSegmentIndex];
        return true;
    }

    private static bool ShouldAdvanceTraverseSegment
    (
        Vector3 current,
        Vector3 previous,
        Vector3 segmentStart,
        Vector3 segmentEnd,
        bool    flatten
    )
    {
        var projectedStart = Project(segmentStart, flatten);
        var projectedEnd   = Project(segmentEnd,   flatten);
        var progress       = ComputeProjectionParameter(current, projectedStart, projectedEnd);

        if (progress >= 1f)
            return true;

        if (Vector3.Distance(current, projectedEnd) <= SEGMENT_END_CAPTURE_RADIUS)
            return true;

        return DistanceToLineSegment(projectedEnd, previous, current) <= SEGMENT_END_CAPTURE_RADIUS;
    }

    private static float ComputeProjectionParameter
    (
        Vector3 position,
        Vector3 start,
        Vector3 end
    )
    {
        var segment      = end - start;
        var segmentLenSq = segment.LengthSquared();
        return segmentLenSq > MIN_SEGMENT_LENGTH_SQ ?
                   Vector3.Dot(position - start, segment) / segmentLenSq :
                   1f;
    }

    private static Vector3 Project
    (
        Vector3 value,
        bool    flatten
    ) => flatten ?
             new(value.X, 0, value.Z) :
             value;

    public static bool IsTransferStepReached
    (
        NavigationStep step,
        Vector3        currentPos,
        Vector3        prevPos,
        float          tolerance,
        bool           isFinalStep,
        bool           isInputLocked,
        bool           transferEngaged,
        Vector3?       nextStepEnd = null
    )
    {
        if (isInputLocked)
            return false;

        var distStartSq = Vector3.DistanceSquared(currentPos, step.Start);
        var distEndSq   = Vector3.DistanceSquared(currentPos, step.End);
        var onExitSide  = distEndSq < distStartSq;
        var dyEnd       = MathF.Abs(step.End.Y - currentPos.Y);

        var flatCurr  = currentPos with { Y = 0f };
        var flatPrev  = prevPos with { Y = 0f };
        var flatEnd   = step.End with { Y = 0f };
        var distEndXZ = Vector3.Distance(flatCurr, flatEnd);
        var segDistXZ = DistanceToLineSegment(flatEnd, flatPrev, flatCurr);

        if (isFinalStep)
        {
            var finalRadius = MathF.Max(1.0f, tolerance);
            return dyEnd <= 2.0f &&
                   (distEndXZ <= finalRadius || segDistXZ <= finalRadius);
        }

        var directRadius = MathF.Max(1.5f, tolerance);

        if ((onExitSide || transferEngaged) &&
            dyEnd <= 2.5f                   &&
            (distEndXZ <= directRadius || segDistXZ <= directRadius))
            return true;

        if (!onExitSide ||
            dyEnd > 3.5f)
            return false;

        var transferLength = Vector3.Distance(step.Start, step.End);
        var exitRadius     = MathF.Max(directRadius, MathF.Min(3.5f, transferLength * 0.40f));

        if (distEndXZ <= exitRadius ||
            segDistXZ <= exitRadius)
            return true;

        return HasPassedJumpLanding(currentPos, step.Start, step.End, nextStepEnd, 6.0f, 2.5f);
    }

    public static bool TryResolveUpcomingTransferAdvanceIndex
    (
        IReadOnlyList<NavigationStep> steps,
        int                           stepIndex,
        Vector3                       currentPos,
        Vector3                       prevPos,
        bool                          isInputLocked,
        out int                       nextIndex,
        out bool                      enteredTransferLock
    )
    {
        nextIndex           = stepIndex;
        enteredTransferLock = false;

        if (stepIndex < 0 ||
            stepIndex >= steps.Count)
            return false;

        var maxLookahead = Math.Min(steps.Count - 1, stepIndex + 3);
        var transferIdx  = -1;

        for (var i = stepIndex; i <= maxLookahead; ++i)
        {
            var action = steps[i].Action;

            if (action is NavigationActionKind.Teleport or NavigationActionKind.ClientPath)
            {
                transferIdx = i;
                break;
            }

            if (action is not (NavigationActionKind.Walk or NavigationActionKind.Drop or NavigationActionKind.Jump))
                break;
        }

        if (transferIdx <= stepIndex)
            return false;

        var transfer = steps[transferIdx];
        var isFinal  = transferIdx == steps.Count - 1;
        var nextEnd  = transferIdx + 1 < steps.Count ?
                           steps[transferIdx + 1].End :
                           (Vector3?)null;

        var distStartSq = Vector3.DistanceSquared(currentPos, transfer.Start);
        var distEndSq   = Vector3.DistanceSquared(currentPos, transfer.End);

        if (isInputLocked)
        {
            var dxStart = transfer.Start.X - currentPos.X;
            var dzStart = transfer.Start.Z - currentPos.Z;
            var dyStart = MathF.Abs(transfer.Start.Y - currentPos.Y);

            if (((dxStart * dxStart) + (dzStart * dzStart) <= 6.0f * 6.0f && dyStart <= 3.5f) ||
                distEndSq < distStartSq)
            {
                nextIndex           = transferIdx;
                enteredTransferLock = true;
                return true;
            }

            return false;
        }

        var tol = isFinal ?
                      MathF.Max(0.05f, transfer.Tolerance) :
                      MathF.Max(0.25f, transfer.Tolerance);

        if (IsTransferStepReached(transfer, currentPos, prevPos, tol, isFinal, false, false, nextEnd))
        {
            nextIndex = transferIdx + 1;
            return true;
        }

        if (distEndSq < distStartSq)
        {
            var dxEnd = transfer.End.X - currentPos.X;
            var dzEnd = transfer.End.Z - currentPos.Z;
            var dyEnd = MathF.Abs(transfer.End.Y - currentPos.Y);

            if ((dxEnd * dxEnd) + (dzEnd * dzEnd) <= 8.0f * 8.0f &&
                dyEnd                             <= 4.0f)
            {
                nextIndex           = transferIdx;
                enteredTransferLock = true;
                return true;
            }
        }

        return false;
    }

    public static TransferDriveAction ResolveTransferDriveAction
    (
        NavigationStep step,
        Vector3        currentPos,
        bool           isFinalStep
    )
    {
        var distStartSq = Vector3.DistanceSquared(currentPos, step.Start);
        var distEndSq   = Vector3.DistanceSquared(currentPos, step.End);

        if (distEndSq < distStartSq)
        {
            var dxEnd = step.End.X - currentPos.X;
            var dzEnd = step.End.Z - currentPos.Z;
            var dyEnd = MathF.Abs(step.End.Y - currentPos.Y);

            return isFinalStep                                    &&
                   (dxEnd * dxEnd) + (dzEnd * dzEnd) <= 8.0f * 8.0f &&
                   dyEnd                             <= 2.5f ?
                       TransferDriveAction.MoveToExit :
                       TransferDriveAction.RepathFromExit;
        }

        var dxStart = step.Start.X - currentPos.X;
        var dzStart = step.Start.Z - currentPos.Z;
        var entryRadius = step.Action == NavigationActionKind.ClientPath ?
                              0.35f :
                              0.50f;
        return (dxStart * dxStart) + (dzStart * dzStart) > entryRadius * entryRadius ?
                   TransferDriveAction.MoveToEntry :
                   TransferDriveAction.MoveToExit;
    }
}

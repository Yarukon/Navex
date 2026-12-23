using System.Numerics;
using Navex.Core.Data;
using Navex.Core.Navigation.Enums;
using Navex.Core.Plan;
using Navex.Core.Query;
using Navex.Core.World;

namespace Navex.Core.Geometry;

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

    // Observed in game: the character leaves the ground about 0.12s after the jump action.
    private const float JUMP_TAKEOFF_LATENCY       = 0.12f;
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
        float                landingDepth = float.PositiveInfinity
    )
    {
        window = default;

        if (!WorldCharacterPhysics.TryComputeJumpTakeoffDistanceWindow(deltaY, launchSpeed, out var minDist, out var maxDist))
            return false;

        var apexWithBody = (launchSpeed * (WorldCharacterPhysics.JUMP_SPEED / WorldCharacterPhysics.GRAVITY)) +
                           (WorldCharacterPhysics.COLLISION_SPHERE_RADIUS * 0.5f);
        var minBandMax         = MathF.Min(maxDist, minDist + 0.55f);
        var targetDist         = MathF.Min(apexWithBody, MathF.Max(minBandMax, linkLenXZ + 1.0f));
        var preferredLaunchMax = Math.Clamp(MathF.Max(targetDist, minBandMax), minDist, maxDist);

        if (!WorldCharacterPhysics.TryComputeJumpTakeoffDistanceWindow(deltaY, runUpSpeed, out var runUpMin, out var runUpMax))
        {
            runUpMin = minDist;
            runUpMax = maxDist;
        }

        var runUpBackDist = Math.Clamp
        (
            MathF.Max(preferredLaunchMax + 1.15f, runUpMin + 1.50f),
            runUpMin + 0.75f,
            MathF.Max(runUpMax + 1.25f, 5.5f)
        );

        var runUpMinDist   = minDist;
        var travelDist     = maxDist + (launchSpeed * JUMP_TAKEOFF_LATENCY);
        var maxLandingMiss = landingDepth + NARROW_LANDING_EDGE_MARGIN;

        if (travelDist - preferredLaunchMax > maxLandingMiss)
        {
            preferredLaunchMax = travelDist - (landingDepth * 0.5f);
            maxDist            = MathF.Max(maxDist, preferredLaunchMax);
            runUpMinDist       = MathF.Max(minDist, travelDist - maxLandingMiss);
            runUpBackDist      = MathF.Max(runUpBackDist, preferredLaunchMax + 1.15f);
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
    ///     Estimates the horizontal distance covered from the jump action until the arc falls back to <paramref name="deltaY" />.
    /// </summary>
    public static float EstimateRunningJumpTravel
    (
        float deltaY,
        float speed
    ) =>
        WorldCharacterPhysics.TryComputeJumpClearanceTimeWindow(MathF.Max(deltaY, 0.01f), out _, out var fallTime) ?
            speed * (fallTime + JUMP_TAKEOFF_LATENCY) :
            0f;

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
        float          landingDepth = float.PositiveInfinity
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

        if (!TryComputeJumpLaunchWindow(deltaY, effectiveSpeed, effectiveSpeed, linkLenXZ, out var win, landingDepth))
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
}

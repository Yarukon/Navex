using System.Numerics;
using Navex.Core.Plan;

namespace Navex.Core.Geometry;

public static class WaypointProgressionMath
{
    private const float MIN_SEGMENT_LENGTH_SQ      = 0.000001f;
    private const float SEGMENT_END_CAPTURE_RADIUS = 0.05f;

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

        var      maxIndex  = Math.Min(steps.Count - 1, activeStepIndex + 3);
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

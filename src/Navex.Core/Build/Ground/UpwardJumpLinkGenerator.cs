using System.Numerics;
using DotRecast.Recast;
using Navex.Core.Build.Ground.Enums;
using Navex.Core.World;

namespace Navex.Core.Build.Ground;

internal static class UpwardJumpLinkGenerator
{
    public readonly record struct UpwardJumpLink
    (
        Vector3 Start,
        Vector3 End
    );

    private readonly record struct EdgeClusterKey
    (
        int Dir,
        int StartX,
        int StartY,
        int StartZ,
        int EndX,
        int EndY,
        int EndZ
    );

    private readonly record struct TakeoffCandidate
    (
        int   X,
        int   Z,
        int   Y,
        int   TotalSteps,
        float Score
    );

    private const float MIN_JUMP_HEIGHT = 0.55f;

    private const float MAX_EDGE_TO_LAND_DIST = 2.50f;

    private const float FOOT_CLEARANCE_MARGIN = 0.05f;

    private const float TAKEOFF_SAFETY_MARGIN = 0.30f;

    private const float CLUSTER_SCALE = 1.5f;

    private const int MAX_BACK_STEPS = 12;

    public static List<UpwardJumpLink> Generate
    (
        RcHeightfield        shf,
        RcCompactHeightfield chf
    )
    {
        var results = new List<UpwardJumpLink>();

        if (chf.spanCount == 0)
            return results;

        var cs                  = chf.cs;
        var ch                  = chf.ch;
        var border              = chf.borderSize;
        var walkableClimbVoxels = (int)MathF.Floor(WorldCharacterPhysics.MAX_CLIMB_HEIGHT / ch);
        var minJumpVoxels       = Math.Max(walkableClimbVoxels + 1, (int)MathF.Ceiling(MIN_JUMP_HEIGHT / ch));
        var maxJumpVoxels       = (int)MathF.Floor(WorldCharacterPhysics.MAX_SAFE_JUMP_HEIGHT / ch);
        var clearanceVoxels     = (int)MathF.Ceiling(WorldCharacterPhysics.CHARACTER_HEIGHT   / ch);
        var footMarginVoxels    = Math.Max(1, (int)MathF.Ceiling(FOOT_CLEARANCE_MARGIN        / ch));
        var maxEdgeToLandSteps  = Math.Clamp((int)MathF.Ceiling(MAX_EDGE_TO_LAND_DIST / cs), 4, 12);

        if (maxJumpVoxels < minJumpVoxels)
            return results;

        var visited = new HashSet<EdgeClusterKey>();
        var maxX    = chf.width  - border;
        var maxZ    = chf.height - border;

        for (var z = border; z < maxZ; ++z)
        for (var x = border; x < maxX; ++x)
        {
            ref readonly var cell = ref chf.cells[(z * chf.width) + x];

            for (int i = cell.index, end = cell.index + cell.count; i < end; ++i)
            {
                var startArea = chf.areas[i];

                if (startArea is not ((int)NavmeshArea.Ground or (int)NavmeshArea.Water))
                    continue;

                var horizontalSpeed = startArea == (int)NavmeshArea.Water ?
                                          WorldCharacterPhysics.SWIM_SURFACE_MOVE_SPEED :
                                          WorldCharacterPhysics.MOVE_SPEED;

                ref readonly var span = ref chf.spans[i];

                for (var dir = 0; dir < 4; ++dir)
                {
                    var con = RcRecast.GetCon(in chf.spans[i], dir);
                    var dx  = RcRecast.GetDirOffsetX(dir);
                    var dz  = RcRecast.GetDirOffsetY(dir);

                    if (con != RcRecast.RC_NOT_CONNECTED)
                    {
                        var ni = chf.cells[((z + dz) * chf.width) + (x + dx)].index + con;

                        if (chf.areas[ni] != RcRecast.RC_NULL_AREA)
                            continue;
                    }

                    if (!TryFindLandingSpan
                        (
                            chf,
                            x,
                            z,
                            span.y,
                            dx,
                            dz,
                            maxEdgeToLandSteps,
                            walkableClimbVoxels,
                            minJumpVoxels,
                            maxJumpVoxels,
                            clearanceVoxels,
                            out var landX,
                            out var landZ,
                            out var landY
                        ))
                        continue;

                    if (!TryFindBestTakeoff
                        (
                            shf,
                            chf,
                            x,
                            z,
                            span.y,
                            startArea,
                            dx,
                            dz,
                            landX,
                            landZ,
                            landY,
                            horizontalSpeed,
                            walkableClimbVoxels,
                            clearanceVoxels,
                            footMarginVoxels,
                            out var takeoffX,
                            out var takeoffZ,
                            out var takeoffY
                        ))
                        continue;

                    var start = new Vector3
                    (
                        chf.bmin.X + ((takeoffX + 0.5f) * cs),
                        chf.bmin.Y + (takeoffY          * ch),
                        chf.bmin.Z + ((takeoffZ + 0.5f) * cs)
                    );
                    var target = new Vector3
                    (
                        chf.bmin.X + ((landX + 0.5f) * cs),
                        chf.bmin.Y + (landY          * ch),
                        chf.bmin.Z + ((landZ + 0.5f) * cs)
                    );

                    var key = new EdgeClusterKey
                    (
                        dir,
                        Quantize(start.X,  CLUSTER_SCALE),
                        Quantize(start.Y,  CLUSTER_SCALE),
                        Quantize(start.Z,  CLUSTER_SCALE),
                        Quantize(target.X, CLUSTER_SCALE),
                        Quantize(target.Y, CLUSTER_SCALE),
                        Quantize(target.Z, CLUSTER_SCALE)
                    );

                    if (!visited.Add(key))
                        continue;

                    results.Add(new(start, target));
                }
            }
        }

        return results;
    }

    private static bool TryFindLandingSpan
    (
        RcCompactHeightfield chf,
        int                  startX,
        int                  startZ,
        int                  startY,
        int                  dx,
        int                  dz,
        int                  maxEdgeToLandSteps,
        int                  walkableClimbVoxels,
        int                  minJumpVoxels,
        int                  maxJumpVoxels,
        int                  clearanceVoxels,
        out int              landX,
        out int              landZ,
        out int              landY
    )
    {
        landX = 0;
        landZ = 0;
        landY = 0;

        var border = chf.borderSize;
        var maxX   = chf.width  - border;
        var maxZ   = chf.height - border;

        for (var step = 1; step <= maxEdgeToLandSteps; ++step)
        {
            var nx = startX + (dx * step);
            var nz = startZ + (dz * step);

            if (nx < border || nx >= maxX ||
                nz < border || nz >= maxZ)
                break;

            ref readonly var neighborCell = ref chf.cells[(nz * chf.width) + nx];
            var              bestY        = int.MaxValue;

            for (int ni = neighborCell.index, nEnd = neighborCell.index + neighborCell.count; ni < nEnd; ++ni)
            {
                var nArea = chf.areas[ni];

                if (nArea == RcRecast.RC_NULL_AREA)
                    continue;

                ref readonly var nSpan = ref chf.spans[ni];
                var              dy    = nSpan.y - startY;

                if (Math.Abs(dy) <= walkableClimbVoxels)
                    return false;

                if (nArea != (int)NavmeshArea.Ground)
                    continue;

                if (dy < minJumpVoxels ||
                    dy > maxJumpVoxels)
                    continue;

                if (nSpan.h < clearanceVoxels)
                    continue;

                if (nSpan.y < bestY)
                    bestY = nSpan.y;
            }

            if (bestY != int.MaxValue)
            {
                landX = nx;
                landZ = nz;
                landY = bestY;
                return true;
            }
        }

        return false;
    }

    private static bool TryFindBestTakeoff
    (
        RcHeightfield        shf,
        RcCompactHeightfield chf,
        int                  edgeX,
        int                  edgeZ,
        int                  edgeY,
        int                  startArea,
        int                  dx,
        int                  dz,
        int                  landX,
        int                  landZ,
        int                  landY,
        float                horizontalSpeed,
        int                  walkableClimbVoxels,
        int                  clearanceVoxels,
        int                  footMarginVoxels,
        out int              takeoffX,
        out int              takeoffZ,
        out int              takeoffY
    )
    {
        takeoffX = 0;
        takeoffZ = 0;
        takeoffY = 0;

        var cs             = chf.cs;
        var ch             = chf.ch;
        var edgeToLandStep = Math.Abs(landX - edgeX) + Math.Abs(landZ - edgeZ);
        var edgeToLandDist = edgeToLandStep * cs;
        var edgeDeltaY     = (landY - edgeY) * ch;

        if (!WorldCharacterPhysics.TryComputeJumpTakeoffDistanceWindow
            (
                edgeDeltaY,
                horizontalSpeed,
                out var baseMinDist,
                out var baseMaxDist
            ))
            return false;

        if (edgeToLandDist > baseMaxDist)
            return false;

        var idealDist    = Math.Clamp(baseMinDist + TAKEOFF_SAFETY_MARGIN, baseMinDist, MathF.Max(baseMinDist, baseMaxDist - 0.15f));
        var maxBackSteps = Math.Clamp((int)MathF.Ceiling((baseMaxDist - edgeToLandDist) / cs) + 1, 0, MAX_BACK_STEPS);

        Span<TakeoffCandidate> candidates     = stackalloc TakeoffCandidate[MAX_BACK_STEPS + 1];
        var                    candidateCount = 0;

        var border = chf.borderSize;
        var maxX   = chf.width  - border;
        var maxZ   = chf.height - border;
        var curX   = edgeX;
        var curZ   = edgeZ;
        var curY   = edgeY;

        for (var backStep = 0; backStep <= maxBackSteps; ++backStep)
        {
            if (backStep > 0)
            {
                curX = edgeX - (dx * backStep);
                curZ = edgeZ - (dz * backStep);

                if (curX < border || curX >= maxX ||
                    curZ < border || curZ >= maxZ)
                    break;

                ref readonly var cell      = ref chf.cells[(curZ * chf.width) + curX];
                var              found     = false;
                var              bestY     = 0;
                var              bestDelta = int.MaxValue;

                for (int i = cell.index, end = cell.index + cell.count; i < end; ++i)
                {
                    var area = chf.areas[i];

                    if (startArea == (int)NavmeshArea.Ground)
                    {
                        if (area != (int)NavmeshArea.Ground)
                            continue;
                    }
                    else if (area is not ((int)NavmeshArea.Ground or (int)NavmeshArea.Water))
                    {
                        continue;
                    }

                    ref readonly var s = ref chf.spans[i];

                    if (s.h < clearanceVoxels)
                        continue;

                    var delta = Math.Abs(s.y - curY);

                    if (delta <= walkableClimbVoxels &&
                        delta < bestDelta)
                    {
                        bestDelta = delta;
                        bestY     = s.y;
                        found     = true;
                    }
                }

                if (!found)
                    break;

                curY = bestY;
            }

            var totalDeltaY = (landY - curY) * ch;
            var totalSteps  = edgeToLandStep + backStep;
            var totalDist   = totalSteps * cs;

            if (totalDeltaY < MIN_JUMP_HEIGHT ||
                totalDeltaY > WorldCharacterPhysics.MAX_SAFE_JUMP_HEIGHT)
                continue;

            if (!WorldCharacterPhysics.TryComputeJumpTakeoffDistanceWindow
                (
                    totalDeltaY,
                    horizontalSpeed,
                    out var actualMinDist,
                    out var actualMaxDist
                ))
                continue;

            if (totalDist < actualMinDist ||
                totalDist > actualMaxDist)
                continue;

            candidates[candidateCount++] = new(curX, curZ, curY, totalSteps, MathF.Abs(totalDist - idealDist));
        }

        if (candidateCount == 0)
            return false;

        for (var i = 1; i < candidateCount; ++i)
        {
            var key = candidates[i];
            var j   = i - 1;

            while (j >= 0 && candidates[j].Score > key.Score)
            {
                candidates[j + 1] = candidates[j];
                j--;
            }

            candidates[j + 1] = key;
        }

        for (var i = 0; i < candidateCount; ++i)
        {
            ref readonly var cand = ref candidates[i];

            if (!HasClearJumpArc
                (
                    shf,
                    chf,
                    cand.X,
                    cand.Z,
                    cand.Y,
                    dx,
                    dz,
                    cand.TotalSteps,
                    landY,
                    horizontalSpeed,
                    clearanceVoxels,
                    footMarginVoxels
                ))
                continue;

            takeoffX = cand.X;
            takeoffZ = cand.Z;
            takeoffY = cand.Y;
            return true;
        }

        return false;
    }

    private static bool HasClearJumpArc
    (
        RcHeightfield        shf,
        RcCompactHeightfield chf,
        int                  takeoffX,
        int                  takeoffZ,
        int                  takeoffY,
        int                  dx,
        int                  dz,
        int                  totalSteps,
        int                  landY,
        float                horizontalSpeed,
        int                  clearanceVoxels,
        int                  footMarginVoxels
    )
    {
        var cs     = chf.cs;
        var ch     = chf.ch;
        var border = chf.borderSize;
        var maxX   = chf.width  - border;
        var maxZ   = chf.height - border;
        var px     = -dz;
        var pz     = dx;

        for (var k = 1; k <= totalSteps; ++k)
        {
            var cx = takeoffX + (dx * k);
            var cz = takeoffZ + (dz * k);

            if (cx < border || cx >= maxX ||
                cz < border || cz >= maxZ)
                return false;

            var elapsedTime = (k * cs) / horizontalSpeed;
            var arcDeltaY   = WorldCharacterPhysics.EvaluateJumpHeight(elapsedTime);

            if (arcDeltaY < 0f)
                return false;

            var arcFootY      = takeoffY + (int)MathF.Floor(arcDeltaY / ch);
            var isLanding     = k == totalSteps;
            var allowedFloorY = (isLanding ? Math.Max(arcFootY, landY) : arcFootY) + footMarginVoxels;
            var headTopY      = Math.Max(isLanding ? landY : takeoffY, arcFootY) + clearanceVoxels;

            if (!HasOpenVerticalGap(shf, cx, cz, allowedFloorY, headTopY))
                return false;

            for (var lat = -1; lat <= 1; lat += 2)
            {
                if (!HasOpenVerticalGap(shf, cx + (px * lat), cz + (pz * lat), allowedFloorY + 2, headTopY))
                    return false;
            }
        }

        return true;
    }

    private static bool HasOpenVerticalGap
    (
        RcHeightfield shf,
        int           cx,
        int           cz,
        int           minY,
        int           maxY
    )
    {
        var spanIdx = shf.spans[cx + (cz * shf.width)];

        if (spanIdx == 0)
            return true;

        var pool = shf.spanPool;

        if (pool.Span(spanIdx).smin >= maxY)
            return true;

        while (spanIdx != 0)
        {
            ref var span   = ref pool.Span(spanIdx);
            var     gapBot = span.smax;

            if (gapBot > minY)
                break;

            var gapTop = span.next != 0 ?
                             pool.Span(span.next).smin :
                             RcRecast.RC_SPAN_MAX_HEIGHT;

            if (gapTop >= maxY)
                return true;

            spanIdx = span.next;
        }

        return false;
    }

    private static int Quantize
    (
        float value,
        float scale
    ) =>
        (int)MathF.Floor(value / scale);
}

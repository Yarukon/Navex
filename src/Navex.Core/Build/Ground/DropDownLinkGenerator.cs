using System.Numerics;
using DotRecast.Recast;
using Navex.Core.Build.Ground.Enums;
using Navex.Core.World;

namespace Navex.Core.Build.Ground;

internal static class DropDownLinkGenerator
{
    public readonly record struct DropDownLink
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

    private const float DROP_DOWN_MIN_HEIGHT = 0.55f;

    private const float DROP_DOWN_MAX_HEIGHT = 8.0f;

    private const float MIN_HORIZONTAL_SPEED = 1.0f;

    private const float IDEAL_HORIZONTAL_SPEED = 4.5f;

    private const float MAX_HORIZONTAL_SPEED = WorldCharacterPhysics.MOVE_SPEED;

    private const float MAX_LIP_WALKOUT_DIST = 1.25f;

    private const float GROUND_TOLERANCE = 0.10f;

    private const float MAX_LIP_STEP_UP = 0.20f;

    private const float MAX_LIP_TOTAL_RISE = 0.25f;

    private const float MAX_UNWALKABLE_LIP_STEP_UP = 0.10f;

    private const float CLUSTER_SCALE = 1.5f;

    public static List<DropDownLink> Generate
    (
        RcHeightfield        shf,
        RcCompactHeightfield chf
    )
    {
        var results = new List<DropDownLink>();

        if (chf.spanCount == 0)
            return results;

        var cs                         = chf.cs;
        var ch                         = chf.ch;
        var border                     = chf.borderSize;
        var walkableClimbVoxels        = (int)MathF.Floor(WorldCharacterPhysics.MAX_CLIMB_HEIGHT / ch);
        var minDropVoxels              = (int)MathF.Ceiling(DROP_DOWN_MIN_HEIGHT                 / ch);
        var maxDropVoxels              = (int)MathF.Floor(DROP_DOWN_MAX_HEIGHT                   / ch);
        var clearanceVoxels            = (int)MathF.Ceiling(WorldCharacterPhysics.CHARACTER_HEIGHT / ch);
        var groundToleranceVoxels      = (int)MathF.Ceiling(GROUND_TOLERANCE                     / ch);
        var maxLipStepUpVoxels         = Math.Max(1, (int)MathF.Floor(MAX_LIP_STEP_UP            / ch));
        var maxLipTotalRiseVoxels      = Math.Max(maxLipStepUpVoxels, (int)MathF.Floor(MAX_LIP_TOTAL_RISE / ch));
        var maxUnwalkableLipStepUpVoxels = Math.Max(1, (int)MathF.Floor(MAX_UNWALKABLE_LIP_STEP_UP / ch));
        var bodyRadiusVoxels           = Math.Max(1, (int)MathF.Floor(WorldCharacterPhysics.COLLISION_SPHERE_RADIUS / cs));
        var maxLipSteps                = Math.Clamp((int)MathF.Ceiling(MAX_LIP_WALKOUT_DIST / cs), 1, 6);
        var maxFallTime                = MathF.Sqrt((2f * DROP_DOWN_MAX_HEIGHT) / WorldCharacterPhysics.GRAVITY);
        var maxAirSteps                = Math.Max(2, (int)MathF.Ceiling((MAX_HORIZONTAL_SPEED * maxFallTime) / cs));

        if (maxDropVoxels < minDropVoxels)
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
                if (chf.areas[i] != (int)NavmeshArea.Ground)
                    continue;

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

                    if (!TryFindPhysicalCliffLip
                        (
                            shf,
                            chf,
                            x,
                            z,
                            span.y,
                            dx,
                            dz,
                            maxLipSteps,
                            walkableClimbVoxels,
                            maxLipStepUpVoxels,
                            maxLipTotalRiseVoxels,
                            maxUnwalkableLipStepUpVoxels,
                            clearanceVoxels,
                            out var lipStep,
                            out var lipY,
                            out var dropEdgeStep
                        ))
                        continue;

                    if (!TryFindLanding
                        (
                            shf,
                            chf,
                            x,
                            z,
                            dx,
                            dz,
                            lipStep,
                            lipY,
                            dropEdgeStep,
                            maxAirSteps,
                            minDropVoxels,
                            maxDropVoxels,
                            clearanceVoxels,
                            groundToleranceVoxels,
                            bodyRadiusVoxels,
                            maxLipStepUpVoxels,
                            out var landX,
                            out var landZ,
                            out var landY
                        ))
                        continue;

                    var start = new Vector3
                    (
                        chf.bmin.X + ((x + 0.5f) * cs),
                        chf.bmin.Y + (span.y     * ch),
                        chf.bmin.Z + ((z + 0.5f) * cs)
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

    private static bool TryFindPhysicalCliffLip
    (
        RcHeightfield        shf,
        RcCompactHeightfield chf,
        int                  startX,
        int                  startZ,
        int                  startY,
        int                  dx,
        int                  dz,
        int                  maxLipSteps,
        int                  walkableClimbVoxels,
        int                  maxLipStepUpVoxels,
        int                  maxLipTotalRiseVoxels,
        int                  maxUnwalkableLipStepUpVoxels,
        int                  clearanceVoxels,
        out int              lipStep,
        out int              lipY,
        out int              dropEdgeStep
    )
    {
        lipStep      = 0;
        lipY         = startY;
        dropEdgeStep = -1;

        var border = chf.borderSize;
        var maxX   = chf.width  - border;
        var maxZ   = chf.height - border;
        var px     = -dz;
        var pz     = dx;

        for (var step = 1; step <= maxLipSteps; ++step)
        {
            var cx = startX + (dx * step);
            var cz = startZ + (dz * step);

            if (cx < border || cx >= maxX ||
                cz < border || cz >= maxZ)
                return false;

            var maxFloorY           = Math.Min(lipY + maxLipStepUpVoxels, startY + maxLipTotalRiseVoxels);
            var maxUnwalkableFloorY = Math.Min(lipY + maxUnwalkableLipStepUpVoxels, maxFloorY);

            if (TryFindTraversableFloor(shf, cx, cz, lipY, maxFloorY, maxUnwalkableFloorY, clearanceVoxels, out var nextFloor))
            {
                if (nextFloor >= lipY - walkableClimbVoxels)
                {
                    if (HasWalkableCompactSpanNear(chf, cx, cz, nextFloor, walkableClimbVoxels))
                        return false;

                    if (!HasLateralOpenVerticalGap(shf, cx, cz, px, pz, nextFloor + maxLipStepUpVoxels, nextFloor + clearanceVoxels))
                        return false;

                    lipY    = nextFloor;
                    lipStep = step;
                    continue;
                }
            }

            if (!HasOpenVerticalGap(shf, cx, cz, lipY, lipY + clearanceVoxels))
                return false;

            if (!HasLateralOpenVerticalGap(shf, cx, cz, px, pz, lipY + maxLipStepUpVoxels, lipY + clearanceVoxels))
                return false;

            dropEdgeStep = step;
            return true;
        }

        return false;
    }

    private static bool TryFindTraversableFloor
    (
        RcHeightfield shf,
        int           cx,
        int           cz,
        int           currentY,
        int           maxFloorY,
        int           maxUnwalkableFloorY,
        int           clearanceVoxels,
        out int       floorY
    )
    {
        floorY = 0;
        var found   = false;
        var spanIdx = shf.spans[cx + (cz * shf.width)];
        var pool    = shf.spanPool;

        while (spanIdx != 0)
        {
            ref var span = ref pool.Span(spanIdx);

            if (span.smax > maxFloorY)
                break;

            if (span.area == RcRecast.RC_NULL_AREA &&
                span.smax > maxUnwalkableFloorY)
            {
                spanIdx = span.next;
                continue;
            }

            var ceiling = span.next != 0 ?
                              pool.Span(span.next).smin :
                              RcRecast.RC_SPAN_MAX_HEIGHT;

            if (ceiling - Math.Max(currentY, span.smax) >= clearanceVoxels)
            {
                floorY = span.smax;
                found  = true;
            }

            spanIdx = span.next;
        }

        return found;
    }

    private static bool HasLateralOpenVerticalGap
    (
        RcHeightfield shf,
        int           cx,
        int           cz,
        int           px,
        int           pz,
        int           minY,
        int           maxY
    )
    {
        for (var lat = -1; lat <= 1; lat += 2)
        {
            var lx = cx + (px * lat);
            var lz = cz + (pz * lat);

            if (lx < 0 || lx >= shf.width ||
                lz < 0 || lz >= shf.height)
                return false;

            if (!HasOpenVerticalGap(shf, lx, lz, minY, maxY))
                return false;
        }

        return true;
    }

    private static bool HasWalkableCompactSpanNear
    (
        RcCompactHeightfield chf,
        int                  cx,
        int                  cz,
        int                  targetY,
        int                  toleranceVoxels
    )
    {
        ref readonly var cell = ref chf.cells[(cz * chf.width) + cx];

        for (int i = cell.index, end = cell.index + cell.count; i < end; ++i)
        {
            if (chf.areas[i] == RcRecast.RC_NULL_AREA)
                continue;

            if (Math.Abs(chf.spans[i].y - targetY) <= toleranceVoxels)
                return true;
        }

        return false;
    }

    private static bool TryFindLanding
    (
        RcHeightfield        shf,
        RcCompactHeightfield chf,
        int                  startX,
        int                  startZ,
        int                  dx,
        int                  dz,
        int                  lipStep,
        int                  lipY,
        int                  dropEdgeStep,
        int                  maxAirSteps,
        int                  minDropVoxels,
        int                  maxDropVoxels,
        int                  clearanceVoxels,
        int                  groundToleranceVoxels,
        int                  bodyRadiusVoxels,
        int                  maxLipStepUpVoxels,
        out int              landX,
        out int              landZ,
        out int              landY
    )
    {
        landX = 0;
        landZ = 0;
        landY = 0;

        var cs        = chf.cs;
        var ch        = chf.ch;
        var border    = chf.borderSize;
        var maxX      = chf.width  - border;
        var maxZ      = chf.height - border;
        var maxStep   = lipStep + maxAirSteps;
        var bestScore = float.MaxValue;
        var found     = false;

        for (var step = dropEdgeStep; step <= maxStep; ++step)
        {
            var nx = startX + (dx * step);
            var nz = startZ + (dz * step);

            if (nx < border || nx >= maxX ||
                nz < border || nz >= maxZ)
                break;

            var              airDist = (step - lipStep) * cs;
            ref readonly var cell    = ref chf.cells[(nz * chf.width) + nx];

            for (int ni = cell.index, nEnd = cell.index + cell.count; ni < nEnd; ++ni)
            {
                if (chf.areas[ni] == RcRecast.RC_NULL_AREA)
                    continue;

                ref readonly var nSpan = ref chf.spans[ni];

                if (nSpan.h < clearanceVoxels)
                    continue;

                var dropVoxels = lipY - nSpan.y;

                if (dropVoxels < minDropVoxels ||
                    dropVoxels > maxDropVoxels)
                    continue;

                var fallTime = MathF.Sqrt((2f * (dropVoxels * ch)) / WorldCharacterPhysics.GRAVITY);
                var speed    = airDist / fallTime;

                if (speed < MIN_HORIZONTAL_SPEED ||
                    speed > MAX_HORIZONTAL_SPEED)
                    continue;

                var score = MathF.Abs(speed - IDEAL_HORIZONTAL_SPEED);

                if (score >= bestScore)
                    continue;

                if (!HasClearDropArc
                    (
                        shf,
                        startX,
                        startZ,
                        dx,
                        dz,
                        lipStep,
                        lipY,
                        dropEdgeStep,
                        step,
                        nSpan.y,
                        dropVoxels,
                        clearanceVoxels,
                        groundToleranceVoxels,
                        bodyRadiusVoxels,
                        maxLipStepUpVoxels
                    ))
                    continue;

                bestScore = score;
                landX     = nx;
                landZ     = nz;
                landY     = nSpan.y;
                found     = true;
            }
        }

        return found;
    }

    private static bool HasClearDropArc
    (
        RcHeightfield shf,
        int           startX,
        int           startZ,
        int           dx,
        int           dz,
        int           lipStep,
        int           lipY,
        int           dropEdgeStep,
        int           landStep,
        int           landY,
        int           dropVoxels,
        int           clearanceVoxels,
        int           groundToleranceVoxels,
        int           bodyRadiusVoxels,
        int           maxLipStepUpVoxels
    )
    {
        var airSpan    = landStep - lipStep;
        var invAirSpan = 1f / airSpan;
        var px         = -dz;
        var pz         = dx;

        for (var k = dropEdgeStep; k <= landStep; ++k)
        {
            var frac      = (k - lipStep) * invAirSpan;
            var arcY      = k == landStep ? landY : lipY - (int)MathF.Ceiling(dropVoxels * frac * frac);
            var enterStep = Math.Max(lipStep, k - bodyRadiusVoxels);
            var enterFrac = (enterStep - lipStep) * invAirSpan;
            var enterY    = enterStep == lipStep ? lipY : lipY - (int)MathF.Ceiling(dropVoxels * enterFrac * enterFrac);
            var headTopY  = Math.Max(arcY, enterY) + clearanceVoxels;
            var cx        = startX + (dx * k);
            var cz        = startZ + (dz * k);
            var centerFootY = Math.Min(lipY, arcY + groundToleranceVoxels);

            if (!HasOpenVerticalGap(shf, cx, cz, centerFootY, headTopY))
                return false;

            var lateralFootY = Math.Min(lipY + maxLipStepUpVoxels, arcY + maxLipStepUpVoxels);

            if (!HasLateralOpenVerticalGap(shf, cx, cz, px, pz, lateralFootY, headTopY))
                return false;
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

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
        int DirBucket,
        int StartX,
        int StartY,
        int StartZ,
        int EndX,
        int EndY,
        int EndZ
    );

    private const float DROP_DOWN_MIN_HEIGHT = 0.55f;

    // Falls of more than about 10 m deal damage.
    private const float DROP_DOWN_MAX_HEIGHT = 9.0f;

    private const float MIN_HORIZONTAL_SPEED = 1.0f;

    private const float IDEAL_HORIZONTAL_SPEED = 4.5f;

    private const float MAX_HORIZONTAL_SPEED = WorldCharacterPhysics.MOVE_SPEED;

    private const float MAX_LIP_WALKOUT_DIST = 1.25f;

    private const float GROUND_TOLERANCE = 0.10f;

    private const float MAX_LIP_STEP_UP = 0.20f;

    private const float MAX_LIP_TOTAL_RISE = 0.25f;

    private const float MAX_UNWALKABLE_LIP_STEP_UP = 0.10f;

    // Unwalkable spans (RC_NULL_AREA) may only represent a level eroded rim / beveled top edge,
    // never a >55.1° steep downward slope that would drag lipY down into a lower walkable surface.
    private const float MAX_UNWALKABLE_LIP_STEP_DOWN = 0.15f;

    private const float MAX_UNWALKABLE_LIP_TOTAL_DROP = 0.25f;

    private const float MIN_EDGE_LENGTH = 0.80f;

    // Detailed borders split into short edges; those only fill gaps the longer edges leave.
    private const float MIN_GAP_EDGE_LENGTH = 0.50f;

    private const float EDGE_SAMPLE_SPACING = 1.5f;

    private const float CLUSTER_SCALE = 0.75f;

    private static readonly float[] StartProbeOffsets = [0.5f, 1.0f, 0.25f, 1.5f];

    public static List<DropDownLink> Generate
    (
        RcHeightfield        shf,
        RcCompactHeightfield chf,
        RcPolyMesh           pmesh
    )
    {
        var results = new List<DropDownLink>();

        if (chf.spanCount == 0 || pmesh.npolys == 0)
            return results;

        var cs                           = chf.cs;
        var invCs                        = 1.0f / cs;
        var ch                           = chf.ch;
        var border                       = chf.borderSize;
        var walkableClimbVoxels          = (int)MathF.Floor(WorldCharacterPhysics.MAX_CLIMB_HEIGHT / ch);
        var minDropVoxels                = (int)MathF.Ceiling(DROP_DOWN_MIN_HEIGHT                 / ch);
        var maxDropVoxels                = (int)MathF.Floor(DROP_DOWN_MAX_HEIGHT                   / ch);
        var clearanceVoxels              = (int)MathF.Ceiling(WorldCharacterPhysics.CHARACTER_HEIGHT / ch);
        var groundToleranceVoxels        = (int)MathF.Ceiling(GROUND_TOLERANCE                     / ch);
        var maxLipStepUpVoxels           = Math.Max(1, (int)MathF.Floor(MAX_LIP_STEP_UP            / ch));
        var maxLipTotalRiseVoxels        = Math.Max(maxLipStepUpVoxels, (int)MathF.Floor(MAX_LIP_TOTAL_RISE / ch));
        var maxUnwalkableLipStepUpVoxels    = Math.Max(1, (int)MathF.Floor(MAX_UNWALKABLE_LIP_STEP_UP    / ch));
        var maxUnwalkableLipStepDownVoxels  = Math.Max(1, (int)MathF.Floor(MAX_UNWALKABLE_LIP_STEP_DOWN  / ch));
        var maxUnwalkableLipTotalDropVoxels = Math.Max(maxUnwalkableLipStepDownVoxels, (int)MathF.Floor(MAX_UNWALKABLE_LIP_TOTAL_DROP / ch));
        var bodyRadiusVoxels             = Math.Max(1, (int)MathF.Floor(WorldCharacterPhysics.COLLISION_SPHERE_RADIUS / cs));
        var maxLipSteps                  = Math.Clamp((int)MathF.Ceiling(MAX_LIP_WALKOUT_DIST / cs), 1, 6);
        var maxFallTime                  = MathF.Sqrt((2f * DROP_DOWN_MAX_HEIGHT) / WorldCharacterPhysics.GRAVITY);
        var maxAirSteps                  = Math.Max(2, (int)MathF.Ceiling((MAX_HORIZONTAL_SPEED * maxFallTime) / cs));

        if (maxDropVoxels < minDropVoxels)
            return results;

        var visited = new HashSet<EdgeClusterKey>();
        var nvp     = pmesh.nvp;
        var pBminX  = pmesh.bmin.X;
        var pBminY  = pmesh.bmin.Y;
        var pBminZ  = pmesh.bmin.Z;
        var pCs     = pmesh.cs;
        var pCh     = pmesh.ch;

        foreach (var fillGaps in (ReadOnlySpan<bool>)[false, true])
        for (var i = 0; i < pmesh.npolys; ++i)
        {
            var polyArea = pmesh.areas[i];

            if (polyArea != (int)NavmeshArea.Ground)
                continue;

            var p         = i * nvp * 2;
            var vertCount = 0;

            for (var j = 0; j < nvp; ++j)
            {
                if (pmesh.polys[p + j] == RcRecast.RC_MESH_NULL_IDX)
                    break;

                vertCount++;
            }

            if (vertCount < 3)
                continue;

            var polyCenterX = 0f;
            var polyCenterZ = 0f;

            for (var j = 0; j < vertCount; ++j)
            {
                var v = pmesh.polys[p + j] * 3;
                polyCenterX += pBminX + (pmesh.verts[v + 0] * pCs);
                polyCenterZ += pBminZ + (pmesh.verts[v + 2] * pCs);
            }

            polyCenterX /= vertCount;
            polyCenterZ /= vertCount;

            for (var j = 0; j < vertCount; ++j)
            {
                // Skip interior shared edges. A portal edge (0x8000 | side) may still be a ledge ending at the tile
                // border; when ground continues in the next tile the checks below reject it.
                if ((pmesh.polys[p + nvp + j] & 0x8000) == 0)
                    continue;

                var va = pmesh.polys[p + j] * 3;
                var vb = pmesh.polys[p + (j + 1 == vertCount ? 0 : j + 1)] * 3;

                var ax = pBminX + (pmesh.verts[va + 0] * pCs);
                var ay = pBminY + (pmesh.verts[va + 1] * pCh);
                var az = pBminZ + (pmesh.verts[va + 2] * pCs);

                var bx = pBminX + (pmesh.verts[vb + 0] * pCs);
                var by = pBminY + (pmesh.verts[vb + 1] * pCh);
                var bz = pBminZ + (pmesh.verts[vb + 2] * pCs);

                var ex      = bx - ax;
                var ez      = bz - az;
                var edgeLen = MathF.Sqrt((ex * ex) + (ez * ez));

                if (edgeLen < MIN_GAP_EDGE_LENGTH ||
                    (edgeLen < MIN_EDGE_LENGTH) != fillGaps)
                    continue;

                var dirX = ez / edgeLen;
                var dirZ = -ex / edgeLen;
                var mx   = (ax + bx) * 0.5f;
                var mz   = (az + bz) * 0.5f;

                if ((dirX * (mx - polyCenterX)) + (dirZ * (mz - polyCenterZ)) < 0f)
                {
                    dirX = -dirX;
                    dirZ = -dirZ;
                }

                var tanX        = -dirZ;
                var tanZ        = dirX;
                var dirBucket   = (int)MathF.Floor((MathF.Atan2(dirZ, dirX) + MathF.PI) / (MathF.PI / 4f)) & 7;
                var sampleCount = Math.Max(1, (int)MathF.Round(edgeLen / EDGE_SAMPLE_SPACING));

                for (var s = 0; s < sampleCount; ++s)
                {
                    var t  = (s + 0.5f) / sampleCount;
                    var px = ax + (ex * t);
                    var py = ay + ((by - ay) * t);
                    var pz = az + (ez * t);

                    if (fillGaps && HasLinkNear(results, px, py, pz))
                        continue;

                    if (!TryResolveBoundaryStart
                        (
                            chf,
                            px,
                            py,
                            pz,
                            dirX,
                            dirZ,
                            polyArea,
                            invCs,
                            walkableClimbVoxels,
                            clearanceVoxels,
                            out var startWx,
                            out var startWz,
                            out var startCellX,
                            out var startCellZ,
                            out var startY
                        ))
                        continue;

                    if (!TryFindPhysicalCliffLip
                        (
                            shf,
                            chf,
                            startWx,
                            startWz,
                            startCellX,
                            startCellZ,
                            startY,
                            dirX,
                            dirZ,
                            tanX,
                            tanZ,
                            invCs,
                            maxLipSteps,
                            walkableClimbVoxels,
                            maxLipStepUpVoxels,
                            maxLipTotalRiseVoxels,
                            maxUnwalkableLipStepUpVoxels,
                            maxUnwalkableLipStepDownVoxels,
                            maxUnwalkableLipTotalDropVoxels,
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
                            startWx,
                            startWz,
                            startY,
                            dirX,
                            dirZ,
                            tanX,
                            tanZ,
                            invCs,
                            lipStep,
                            lipY,
                            dropEdgeStep,
                            maxAirSteps,
                            minDropVoxels,
                            maxDropVoxels,
                            clearanceVoxels,
                            walkableClimbVoxels,
                            groundToleranceVoxels,
                            bodyRadiusVoxels,
                            maxLipStepUpVoxels,
                            out var landStep,
                            out var landY
                        ))
                        continue;

                    var start = new Vector3
                    (
                        startWx,
                        chf.bmin.Y + (startY * ch),
                        startWz
                    );
                    var target = new Vector3
                    (
                        startWx + (dirX * landStep * cs),
                        chf.bmin.Y + (landY * ch),
                        startWz + (dirZ * landStep * cs)
                    );

                    var key = new EdgeClusterKey
                    (
                        dirBucket,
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

    private static bool HasLinkNear
    (
        List<DropDownLink> links,
        float              x,
        float              y,
        float              z
    )
    {
        foreach (var link in links)
        {
            var dx = link.Start.X - x;
            var dz = link.Start.Z - z;

            if ((dx * dx) + (dz * dz)        <= EDGE_SAMPLE_SPACING * EDGE_SAMPLE_SPACING &&
                MathF.Abs(link.Start.Y - y) <= WorldCharacterPhysics.CHARACTER_HEIGHT)
                return true;
        }

        return false;
    }

    private static bool TryResolveBoundaryStart
    (
        RcCompactHeightfield chf,
        float                px,
        float                py,
        float                pz,
        float                dirX,
        float                dirZ,
        int                  polyArea,
        float                invCs,
        int                  walkableClimbVoxels,
        int                  clearanceVoxels,
        out float            startWx,
        out float            startWz,
        out int              startCellX,
        out int              startCellZ,
        out int              startY
    )
    {
        startWx    = 0f;
        startWz    = 0f;
        startCellX = 0;
        startCellZ = 0;
        startY     = 0;

        var cs        = chf.cs;
        var border    = chf.borderSize;
        var maxX      = chf.width  - border;
        var maxZ      = chf.height - border;
        var expectedY = (int)MathF.Round((py - chf.bmin.Y) / chf.ch);
        var maxDelta  = walkableClimbVoxels + 2;
        var found     = false;

        foreach (var probe in StartProbeOffsets)
        {
            var offset = probe * cs;
            var wx     = px - (dirX * offset);
            var wz     = pz - (dirZ * offset);
            var sx     = WorldToCell(wx, chf.bmin.X, invCs);
            var sz     = WorldToCell(wz, chf.bmin.Z, invCs);

            if (sx < border || sx >= maxX ||
                sz < border || sz >= maxZ)
                continue;

            if (TryFindMatchingSpan(chf, sx, sz, polyArea, expectedY, maxDelta, clearanceVoxels, out var spanY))
            {
                startWx    = wx;
                startWz    = wz;
                startCellX = sx;
                startCellZ = sz;
                startY     = spanY;
                found      = true;
                break;
            }
        }

        if (!found)
            return false;

        for (var step = 0; step < 2; ++step)
        {
            var nextWx = startWx + (dirX * cs);
            var nextWz = startWz + (dirZ * cs);
            var nx     = WorldToCell(nextWx, chf.bmin.X, invCs);
            var nz     = WorldToCell(nextWz, chf.bmin.Z, invCs);

            if (nx < border || nx >= maxX ||
                nz < border || nz >= maxZ)
                break;

            if (!TryFindMatchingSpan(chf, nx, nz, polyArea, startY, walkableClimbVoxels, clearanceVoxels, out var nextY))
                break;

            startWx    = nextWx;
            startWz    = nextWz;
            startCellX = nx;
            startCellZ = nz;
            startY     = nextY;
        }

        return true;
    }

    private static bool TryFindMatchingSpan
    (
        RcCompactHeightfield chf,
        int                  cx,
        int                  cz,
        int                  area,
        int                  targetY,
        int                  maxDelta,
        int                  clearanceVoxels,
        out int              bestY
    )
    {
        bestY = 0;
        var bestDelta = int.MaxValue;
        var found     = false;

        ref readonly var cell = ref chf.cells[(cz * chf.width) + cx];

        for (int i = cell.index, end = cell.index + cell.count; i < end; ++i)
        {
            if (chf.areas[i] != area)
                continue;

            ref readonly var span = ref chf.spans[i];

            if (span.h < clearanceVoxels)
                continue;

            var delta = Math.Abs(span.y - targetY);

            if (delta <= maxDelta && delta < bestDelta)
            {
                bestDelta = delta;
                bestY     = span.y;
                found     = true;
            }
        }

        return found;
    }

    private static bool TryFindPhysicalCliffLip
    (
        RcHeightfield        shf,
        RcCompactHeightfield chf,
        float                startWx,
        float                startWz,
        int                  startCellX,
        int                  startCellZ,
        int                  startY,
        float                dirX,
        float                dirZ,
        float                tanX,
        float                tanZ,
        float                invCs,
        int                  maxLipSteps,
        int                  walkableClimbVoxels,
        int                  maxLipStepUpVoxels,
        int                  maxLipTotalRiseVoxels,
        int                  maxUnwalkableLipStepUpVoxels,
        int                  maxUnwalkableLipStepDownVoxels,
        int                  maxUnwalkableLipTotalDropVoxels,
        int                  clearanceVoxels,
        out int              lipStep,
        out int              lipY,
        out int              dropEdgeStep
    )
    {
        lipStep      = 0;
        lipY         = startY;
        dropEdgeStep = -1;

        var cs               = chf.cs;
        var lastWalkableLipY = startY;

        for (var step = 1; step <= maxLipSteps; ++step)
        {
            var wx = startWx + (dirX * step * cs);
            var wz = startWz + (dirZ * step * cs);
            var cx = WorldToCell(wx, chf.bmin.X, invCs);
            var cz = WorldToCell(wz, chf.bmin.Z, invCs);

            if (cx < 0 || cx >= chf.width ||
                cz < 0 || cz >= chf.height)
                return false;

            if (step == 1 && cx == startCellX && cz == startCellZ)
                continue;

            var maxFloorY           = Math.Min(lipY + maxLipStepUpVoxels, startY + maxLipTotalRiseVoxels);
            var maxUnwalkableFloorY = Math.Min(lipY + maxUnwalkableLipStepUpVoxels, maxFloorY);

            if (TryFindTraversableFloor(shf, cx, cz, lipY, maxFloorY, maxUnwalkableFloorY, clearanceVoxels, out var nextFloor, out var nextIsWalkable))
            {
                var minLipFloorY = nextIsWalkable ?
                                       lipY - walkableClimbVoxels :
                                       Math.Max(lipY - maxUnwalkableLipStepDownVoxels, lastWalkableLipY - maxUnwalkableLipTotalDropVoxels);

                if (nextFloor >= minLipFloorY)
                {
                    if (HasWalkableCompactSpanNear(chf, cx, cz, nextFloor, walkableClimbVoxels))
                        return false;

                    if (!HasLateralOpenVerticalGap(shf, wx, wz, tanX, tanZ, cs, invCs, nextFloor + maxLipStepUpVoxels, nextFloor + clearanceVoxels))
                        return false;

                    lipY    = nextFloor;
                    lipStep = step;

                    if (nextIsWalkable)
                        lastWalkableLipY = nextFloor;

                    continue;
                }
            }

            if (!HasOpenVerticalGap(shf, cx, cz, lipY, lipY + clearanceVoxels))
                return false;

            if (!HasLateralOpenVerticalGap(shf, wx, wz, tanX, tanZ, cs, invCs, lipY + maxLipStepUpVoxels, lipY + clearanceVoxels))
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
        out int       floorY,
        out bool      isWalkable
    )
    {
        floorY     = 0;
        isWalkable = false;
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
                floorY     = span.smax;
                isWalkable = span.area != RcRecast.RC_NULL_AREA;
                found      = true;
            }

            spanIdx = span.next;
        }

        return found;
    }

    private static bool HasLateralOpenVerticalGap
    (
        RcHeightfield shf,
        float         wx,
        float         wz,
        float         tanX,
        float         tanZ,
        float         cs,
        float         invCs,
        int           minY,
        int           maxY
    )
    {
        for (var lat = -1; lat <= 1; lat += 2)
        {
            var lx = WorldToCell(wx + (tanX * cs * lat), shf.bmin.X, invCs);
            var lz = WorldToCell(wz + (tanZ * cs * lat), shf.bmin.Z, invCs);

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
        float                startWx,
        float                startWz,
        int                  startY,
        float                dirX,
        float                dirZ,
        float                tanX,
        float                tanZ,
        float                invCs,
        int                  lipStep,
        int                  lipY,
        int                  dropEdgeStep,
        int                  maxAirSteps,
        int                  minDropVoxels,
        int                  maxDropVoxels,
        int                  clearanceVoxels,
        int                  walkableClimbVoxels,
        int                  groundToleranceVoxels,
        int                  bodyRadiusVoxels,
        int                  maxLipStepUpVoxels,
        out int              landStep,
        out int              landY
    )
    {
        landStep = 0;
        landY    = 0;

        var cs        = chf.cs;
        var ch        = chf.ch;
        var maxStep   = lipStep + maxAirSteps;
        var bestScore = float.MaxValue;
        var found     = false;

        for (var step = dropEdgeStep; step <= maxStep; ++step)
        {
            var wx = startWx + (dirX * step * cs);
            var wz = startWz + (dirZ * step * cs);
            var nx = WorldToCell(wx, chf.bmin.X, invCs);
            var nz = WorldToCell(wz, chf.bmin.Z, invCs);

            if (nx < 0 || nx >= chf.width ||
                nz < 0 || nz >= chf.height)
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
                        startWx,
                        startWz,
                        dirX,
                        dirZ,
                        tanX,
                        tanZ,
                        cs,
                        invCs,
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

                if (!HeightfieldLinkReplayValidator.ValidateDrop
                    (
                        shf,
                        chf,
                        startWx,
                        startWz,
                        startY,
                        dirX,
                        dirZ,
                        tanX,
                        tanZ,
                        lipStep,
                        lipY,
                        nSpan.y,
                        clearanceVoxels,
                        walkableClimbVoxels
                    ))
                    continue;

                bestScore = score;
                landStep  = step;
                landY     = nSpan.y;
                found     = true;
            }
        }

        return found;
    }

    private static bool HasClearDropArc
    (
        RcHeightfield shf,
        float         startWx,
        float         startWz,
        float         dirX,
        float         dirZ,
        float         tanX,
        float         tanZ,
        float         cs,
        float         invCs,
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

        for (var k = dropEdgeStep; k <= landStep; ++k)
        {
            var frac        = (k - lipStep) * invAirSpan;
            var arcY        = k == landStep ? landY : lipY - (int)MathF.Ceiling(dropVoxels * frac * frac);
            var enterStep   = Math.Max(lipStep, k - bodyRadiusVoxels);
            var enterFrac   = (enterStep - lipStep) * invAirSpan;
            var enterY      = enterStep == lipStep ? lipY : lipY - (int)MathF.Ceiling(dropVoxels * enterFrac * enterFrac);
            var headTopY    = Math.Max(arcY, enterY) + clearanceVoxels;
            var wx          = startWx + (dirX * k * cs);
            var wz          = startWz + (dirZ * k * cs);
            var cx          = WorldToCell(wx, shf.bmin.X, invCs);
            var cz          = WorldToCell(wz, shf.bmin.Z, invCs);
            var centerFootY = Math.Min(lipY, arcY + groundToleranceVoxels);

            if (cx < 0 || cx >= shf.width ||
                cz < 0 || cz >= shf.height)
                return false;

            if (!HasOpenVerticalGap(shf, cx, cz, centerFootY, headTopY))
                return false;

            var lateralFootY = Math.Min(lipY + maxLipStepUpVoxels, arcY + maxLipStepUpVoxels);

            if (!HasLateralOpenVerticalGap(shf, wx, wz, tanX, tanZ, cs, invCs, lateralFootY, headTopY))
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

    private static int WorldToCell
    (
        float world,
        float bmin,
        float invCs
    ) =>
        (int)MathF.Floor((world - bmin) * invCs);

    private static int Quantize
    (
        float value,
        float scale
    ) =>
        (int)MathF.Floor(value / scale);
}

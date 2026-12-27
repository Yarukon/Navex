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
        int DirBucket,
        int StartX,
        int StartY,
        int StartZ,
        int EndX,
        int EndY,
        int EndZ
    );

    private readonly record struct TakeoffCandidate
    (
        int   TotalSteps,
        int   Y,
        float HorizontalSpeed,
        float Score
    );

    private const float MIN_JUMP_HEIGHT = 0.55f;

    private const float MAX_UNWALKABLE_GAP_DIST = 2.00f;

    private const float MAX_POST_APEX_DIST = 0.45f;

    private const float MIN_TAKEOFF_WINDOW_WIDTH = 0.65f;

    private const float FOOT_CLEARANCE_MARGIN = 0.05f;

    private const float TAKEOFF_SAFETY_MARGIN = 0.30f;

    private const float MIN_EDGE_LENGTH = 0.80f;

    // Detailed borders split into short edges; those only fill gaps the longer edges leave.
    private const float MIN_GAP_EDGE_LENGTH = 0.50f;

    private const float EDGE_SAMPLE_SPACING = 1.5f;

    private const float CLUSTER_SCALE = 0.75f;

    private const int MAX_BACK_STEPS = 8;

    private const int MAX_CANDIDATES = MAX_BACK_STEPS + 1;

    // The outermost cells lose their walkable area to erosion and median filtering.
    private const int BORDER_UNRELIABLE_CELLS = 3;

    private const float BORDER_LINK_SPACING = 1.4f;

    private static readonly float[] StartProbeOffsets = [0.5f, 1.0f, 0.25f, 1.5f];

    public static List<UpwardJumpLink> Generate
    (
        RcHeightfield        shf,
        RcCompactHeightfield chf,
        RcPolyMesh           pmesh
    )
    {
        var results = new List<UpwardJumpLink>();

        if (chf.spanCount == 0 || pmesh.npolys == 0)
            return results;

        var cs                  = chf.cs;
        var invCs               = 1.0f / cs;
        var ch                  = chf.ch;
        var walkableClimbVoxels = (int)MathF.Floor(WorldCharacterPhysics.MAX_CLIMB_HEIGHT / ch);
        var minJumpVoxels       = Math.Max(walkableClimbVoxels + 1, (int)MathF.Ceiling(MIN_JUMP_HEIGHT / ch));
        var maxJumpVoxels       = (int)MathF.Floor(WorldCharacterPhysics.MAX_SAFE_JUMP_HEIGHT / ch);
        var clearanceVoxels     = (int)MathF.Ceiling(WorldCharacterPhysics.CHARACTER_HEIGHT   / ch);
        var footMarginVoxels    = Math.Max(1, (int)MathF.Ceiling(FOOT_CLEARANCE_MARGIN        / ch));
        var maxGapSteps         = Math.Clamp((int)MathF.Ceiling(MAX_UNWALKABLE_GAP_DIST / cs), 4, 10);

        if (maxJumpVoxels < minJumpVoxels)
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

                var outX = ez / edgeLen;
                var outZ = -ex / edgeLen;
                var mx   = (ax + bx) * 0.5f;
                var mz   = (az + bz) * 0.5f;

                if ((outX * (mx - polyCenterX)) + (outZ * (mz - polyCenterZ)) < 0f)
                {
                    outX = -outX;
                    outZ = -outZ;
                }

                var jumpX       = -outX;
                var jumpZ       = -outZ;
                var tanX        = -jumpZ;
                var tanZ        = jumpX;
                var dirBucket   = (int)MathF.Floor((MathF.Atan2(jumpZ, jumpX) + MathF.PI) / (MathF.PI / 4f)) & 7;
                var sampleCount = Math.Max(1, (int)MathF.Round(edgeLen / EDGE_SAMPLE_SPACING));

                for (var s = 0; s < sampleCount; ++s)
                {
                    var t  = (s + 0.5f) / sampleCount;
                    var px = ax + (ex * t);
                    var py = ay + ((by - ay) * t);
                    var pz = az + (ez * t);

                    if (fillGaps && HasNearbyLink(results, 0, new(px, py, pz), outX, outZ))
                        continue;

                    if (!TryResolveBoundaryStart
                        (
                            chf,
                            px,
                            py,
                            pz,
                            outX,
                            outZ,
                            polyArea,
                            invCs,
                            walkableClimbVoxels,
                            clearanceVoxels,
                            out var landWx,
                            out var landWz,
                            out var landCellX,
                            out var landCellZ,
                            out var landY
                        ))
                        continue;

                    if (!TryFindBestTakeoffFromUpperEdge
                        (
                            shf,
                            chf,
                            landWx,
                            landWz,
                            landCellX,
                            landCellZ,
                            landY,
                            outX,
                            outZ,
                            jumpX,
                            jumpZ,
                            tanX,
                            tanZ,
                            invCs,
                            maxGapSteps,
                            walkableClimbVoxels,
                            minJumpVoxels,
                            maxJumpVoxels,
                            clearanceVoxels,
                            footMarginVoxels,
                            out var takeoffWx,
                            out var takeoffWz,
                            out var takeoffY
                        ))
                        continue;

                    var start = new Vector3
                    (
                        takeoffWx,
                        chf.bmin.Y + (takeoffY * ch),
                        takeoffWz
                    );
                    var target = new Vector3
                    (
                        landWx,
                        chf.bmin.Y + (landY * ch),
                        landWz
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

        AppendLinksLandingInBorder
        (
            shf,
            chf,
            maxGapSteps,
            walkableClimbVoxels,
            minJumpVoxels,
            maxJumpVoxels,
            clearanceVoxels,
            footMarginVoxels,
            results
        );

        return results;
    }

    /// <summary>
    ///     Adds jumps that take off in this tile but land on a ledge in the neighbouring one.
    ///     A link must be stored in its takeoff tile, and polygon edges only cover ledges of the own tile.
    /// </summary>
    private static void AppendLinksLandingInBorder
    (
        RcHeightfield        shf,
        RcCompactHeightfield chf,
        int                  maxGapSteps,
        int                  walkableClimbVoxels,
        int                  minJumpVoxels,
        int                  maxJumpVoxels,
        int                  clearanceVoxels,
        int                  footMarginVoxels,
        List<UpwardJumpLink> results
    )
    {
        var cs          = chf.cs;
        var ch          = chf.ch;
        var invCs       = 1.0f / cs;
        var firstBorder = results.Count;

        for (var z = BORDER_UNRELIABLE_CELLS; z < chf.height - BORDER_UNRELIABLE_CELLS; ++z)
        {
            for (var x = BORDER_UNRELIABLE_CELLS; x < chf.width - BORDER_UNRELIABLE_CELLS; ++x)
            {
                if (IsInsideTile(chf, x, z))
                    continue;

                ref readonly var cell = ref chf.cells[(z * chf.width) + x];

                for (int i = cell.index, end = cell.index + cell.count; i < end; ++i)
                {
                    if (chf.areas[i] != (int)NavmeshArea.Ground)
                        continue;

                    var landY = chf.spans[i].y;

                    if (chf.spans[i].h < clearanceVoxels ||
                        !TryResolveLedgeNormal(chf, x, z, landY, walkableClimbVoxels, clearanceVoxels, out var outX, out var outZ))
                        continue;

                    var landWx = chf.bmin.X + ((x + 0.5f) * cs);
                    var landWz = chf.bmin.Z + ((z + 0.5f) * cs);
                    var target = new Vector3(landWx, chf.bmin.Y + (landY * ch), landWz);

                    if (HasNearbyLink(results, firstBorder, target, outX, outZ))
                        continue;

                    if (!TryFindBestTakeoffFromUpperEdge
                        (
                            shf,
                            chf,
                            landWx,
                            landWz,
                            x,
                            z,
                            landY,
                            outX,
                            outZ,
                            -outX,
                            -outZ,
                            outZ,
                            -outX,
                            invCs,
                            maxGapSteps,
                            walkableClimbVoxels,
                            minJumpVoxels,
                            maxJumpVoxels,
                            clearanceVoxels,
                            footMarginVoxels,
                            out var takeoffWx,
                            out var takeoffWz,
                            out var takeoffY
                        ))
                        continue;

                    results.Add(new(new(takeoffWx, chf.bmin.Y + (takeoffY * ch), takeoffWz), target));
                }
            }
        }
    }

    private static bool IsInsideTile
    (
        RcCompactHeightfield chf,
        int                  x,
        int                  z
    ) =>
        x >= chf.borderSize && x < chf.width  - chf.borderSize &&
        z >= chf.borderSize && z < chf.height - chf.borderSize;

    /// <summary>
    ///     Resolves the outward direction of a walkable cell on a ledge at least three cells long.
    /// </summary>
    private static bool TryResolveLedgeNormal
    (
        RcCompactHeightfield chf,
        int                  x,
        int                  z,
        int                  y,
        int                  maxDelta,
        int                  clearanceVoxels,
        out float            outX,
        out float            outZ
    )
    {
        outX = 0f;
        outZ = 0f;

        for (var dz = -2; dz <= 2; ++dz)
        {
            for (var dx = -2; dx <= 2; ++dx)
            {
                if ((dx == 0 && dz == 0) || IsLedgeGround(dx, dz))
                    continue;

                var weight = 1f / ((dx * dx) + (dz * dz));
                outX += dx * weight;
                outZ += dz * weight;
            }
        }

        var length = MathF.Sqrt((outX * outX) + (outZ * outZ));

        if (length < 0.5f)
            return false;

        outX /= length;
        outZ /= length;

        var stepX = (int)MathF.Round(outX);
        var stepZ = (int)MathF.Round(outZ);
        return !IsLedgeGround(stepX, stepZ)  &&
               IsLedgeGround(-stepZ, stepX) &&
               IsLedgeGround(stepZ, -stepX);

        bool IsLedgeGround(int dx, int dz) =>
            TryFindMatchingSpan(chf, x + dx, z + dz, (int)NavmeshArea.Ground, y, maxDelta, clearanceVoxels, out _);
    }

    private static bool HasNearbyLink
    (
        List<UpwardJumpLink> links,
        int                  firstIndex,
        Vector3              landing,
        float                outX,
        float                outZ
    )
    {
        for (var i = firstIndex; i < links.Count; ++i)
        {
            var link = links[i];

            if (Vector3.DistanceSquared(link.End, landing) < BORDER_LINK_SPACING * BORDER_LINK_SPACING &&
                ((link.Start.X - link.End.X) * outX) + ((link.Start.Z - link.End.Z) * outZ) > 0f)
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
        float                outX,
        float                outZ,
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
            var wx     = px - (outX * offset);
            var wz     = pz - (outZ * offset);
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
            var nextWx = startWx + (outX * cs);
            var nextWz = startWz + (outZ * cs);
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

    private static bool TryFindBestTakeoffFromUpperEdge
    (
        RcHeightfield        shf,
        RcCompactHeightfield chf,
        float                landWx,
        float                landWz,
        int                  landCellX,
        int                  landCellZ,
        int                  landY,
        float                outX,
        float                outZ,
        float                jumpX,
        float                jumpZ,
        float                tanX,
        float                tanZ,
        float                invCs,
        int                  maxGapSteps,
        int                  walkableClimbVoxels,
        int                  minJumpVoxels,
        int                  maxJumpVoxels,
        int                  clearanceVoxels,
        int                  footMarginVoxels,
        out float            takeoffWx,
        out float            takeoffWz,
        out int              takeoffY
    )
    {
        takeoffWx = 0f;
        takeoffWz = 0f;
        takeoffY  = 0;

        var cs = chf.cs;
        var ch = chf.ch;

        // Phase 1: Find the first valid lower walkable edge within MAX_UNWALKABLE_GAP_DIST.
        var lowerEdgeStep = -1;
        var lowerEdgeY    = int.MinValue;
        var lowerEdgeArea = RcRecast.RC_NULL_AREA;

        for (var step = 1; step <= maxGapSteps; ++step)
        {
            var wx = landWx + (outX * step * cs);
            var wz = landWz + (outZ * step * cs);
            var tx = WorldToCell(wx, chf.bmin.X, invCs);
            var tz = WorldToCell(wz, chf.bmin.Z, invCs);

            if (tx < 0 || tx >= chf.width ||
                tz < 0 || tz >= chf.height)
                break;

            if (step == 1 && tx == landCellX && tz == landCellZ)
                continue;

            ref readonly var cell = ref chf.cells[(tz * chf.width) + tx];

            for (int ni = cell.index, nEnd = cell.index + cell.count; ni < nEnd; ++ni)
            {
                var nArea = chf.areas[ni];

                if (nArea == RcRecast.RC_NULL_AREA)
                    continue;

                ref readonly var nSpan = ref chf.spans[ni];

                if (step <= 4 && Math.Abs(nSpan.y - landY) <= walkableClimbVoxels)
                    return false;

                if (nArea is not ((int)NavmeshArea.Ground or (int)NavmeshArea.Water))
                    continue;

                if (nSpan.h < clearanceVoxels)
                    continue;

                var dy = landY - nSpan.y;

                if (dy < minJumpVoxels || dy > maxJumpVoxels)
                    continue;

                if (nSpan.y > lowerEdgeY)
                {
                    lowerEdgeStep = step;
                    lowerEdgeY    = nSpan.y;
                    lowerEdgeArea = nArea;
                }
            }

            if (lowerEdgeStep != -1)
                break;
        }

        if (lowerEdgeStep == -1)
            return false;

        // Phase 2: Walk continuously back along the lower walkable surface within the apex-bounded window.
        Span<TakeoffCandidate> candidates     = stackalloc TakeoffCandidate[MAX_CANDIDATES];
        var                    candidateCount = 0;
        var                    curY           = lowerEdgeY;
        var                    curArea        = lowerEdgeArea;

        for (var backStep = 0; backStep <= MAX_BACK_STEPS; ++backStep)
        {
            var totalSteps = lowerEdgeStep + backStep;

            if (backStep > 0)
            {
                var curWx = landWx + (outX * totalSteps * cs);
                var curWz = landWz + (outZ * totalSteps * cs);
                var tx    = WorldToCell(curWx, chf.bmin.X, invCs);
                var tz    = WorldToCell(curWz, chf.bmin.Z, invCs);

                if (tx < 0 || tx >= chf.width ||
                    tz < 0 || tz >= chf.height)
                    break;

                ref readonly var cell      = ref chf.cells[(tz * chf.width) + tx];
                var              found     = false;
                var              bestY     = 0;
                var              bestArea  = RcRecast.RC_NULL_AREA;
                var              bestDelta = int.MaxValue;

                for (int ni = cell.index, nEnd = cell.index + cell.count; ni < nEnd; ++ni)
                {
                    var nArea = chf.areas[ni];

                    if (lowerEdgeArea == (int)NavmeshArea.Ground)
                    {
                        if (nArea != (int)NavmeshArea.Ground)
                            continue;
                    }
                    else if (nArea is not ((int)NavmeshArea.Ground or (int)NavmeshArea.Water))
                    {
                        continue;
                    }

                    ref readonly var nSpan = ref chf.spans[ni];

                    if (nSpan.h < clearanceVoxels)
                        continue;

                    var delta = Math.Abs(nSpan.y - curY);

                    if (delta <= walkableClimbVoxels && delta < bestDelta)
                    {
                        bestDelta = delta;
                        bestY     = nSpan.y;
                        bestArea  = nArea;
                        found     = true;
                    }
                }

                if (!found)
                    break;

                curY    = bestY;
                curArea = bestArea;
            }

            var dy = landY - curY;

            if (dy < minJumpVoxels || dy > maxJumpVoxels)
                continue;

            var horizontalSpeed = curArea == (int)NavmeshArea.Water ?
                                      WorldCharacterPhysics.SWIM_SURFACE_MOVE_SPEED :
                                      WorldCharacterPhysics.MOVE_SPEED;

            if (!WorldCharacterPhysics.TryComputeJumpTakeoffDistanceWindow
                (
                    dy * ch,
                    horizontalSpeed,
                    out var minDist,
                    out var maxDist
                ))
                continue;

            var apexDist         = horizontalSpeed * (WorldCharacterPhysics.JUMP_SPEED / WorldCharacterPhysics.GRAVITY);
            var effectiveMaxDist = MathF.Min(maxDist, MathF.Max(minDist + MIN_TAKEOFF_WINDOW_WIDTH, apexDist + MAX_POST_APEX_DIST));
            var totalDist        = totalSteps * cs;

            if (totalDist > effectiveMaxDist)
                break;

            if (totalDist < minDist)
                continue;

            var idealDist = Math.Clamp(minDist + TAKEOFF_SAFETY_MARGIN, minDist, MathF.Max(minDist, effectiveMaxDist - 0.15f));

            candidates[candidateCount++] = new(totalSteps, curY, horizontalSpeed, MathF.Abs(totalDist - idealDist));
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
            var              candWx = landWx + (outX * cand.TotalSteps * cs);
            var              candWz = landWz + (outZ * cand.TotalSteps * cs);

            if (!HasClearJumpArc
                (
                    shf,
                    chf,
                    candWx,
                    candWz,
                    cand.Y,
                    jumpX,
                    jumpZ,
                    tanX,
                    tanZ,
                    invCs,
                    cand.TotalSteps,
                    landY,
                    cand.HorizontalSpeed,
                    clearanceVoxels,
                    footMarginVoxels
                ))
                continue;

            if (!HeightfieldLinkReplayValidator.ValidateUpwardJump
                (
                    shf,
                    chf,
                    candWx,
                    candWz,
                    cand.Y,
                    jumpX,
                    jumpZ,
                    tanX,
                    tanZ,
                    cand.TotalSteps * cs,
                    landY,
                    cand.HorizontalSpeed,
                    clearanceVoxels,
                    footMarginVoxels
                ))
                continue;

            takeoffWx = candWx;
            takeoffWz = candWz;
            takeoffY  = cand.Y;

            // The link belongs to the tile it takes off in; the neighbour generates it otherwise.
            return IsInsideTile(chf, WorldToCell(candWx, chf.bmin.X, invCs), WorldToCell(candWz, chf.bmin.Z, invCs));
        }

        return false;
    }

    private static bool HasClearJumpArc
    (
        RcHeightfield        shf,
        RcCompactHeightfield chf,
        float                takeoffWx,
        float                takeoffWz,
        int                  takeoffY,
        float                dirX,
        float                dirZ,
        float                tanX,
        float                tanZ,
        float                invCs,
        int                  totalSteps,
        int                  landY,
        float                horizontalSpeed,
        int                  clearanceVoxels,
        int                  footMarginVoxels
    )
    {
        var cs = chf.cs;
        var ch = chf.ch;

        for (var k = 1; k <= totalSteps; ++k)
        {
            var wx = takeoffWx + (dirX * k * cs);
            var wz = takeoffWz + (dirZ * k * cs);
            var cx = WorldToCell(wx, chf.bmin.X, invCs);
            var cz = WorldToCell(wz, chf.bmin.Z, invCs);

            if (cx < 0 || cx >= chf.width ||
                cz < 0 || cz >= chf.height)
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
                var lx = WorldToCell(wx + (tanX * cs * lat), shf.bmin.X, invCs);
                var lz = WorldToCell(wz + (tanZ * cs * lat), shf.bmin.Z, invCs);

                if (lx < 0 || lx >= shf.width ||
                    lz < 0 || lz >= shf.height)
                    return false;

                if (!HasOpenVerticalGap(shf, lx, lz, allowedFloorY + 2, headTopY))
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

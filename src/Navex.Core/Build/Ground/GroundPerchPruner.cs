using System.Numerics;
using DotRecast.Recast;

namespace Navex.Core.Build.Ground;

/// <summary>
///     Prunes auto-generated drop-down and upward-jump links entering or leaving tiny isolated cliff slivers,
///     rock nubs, or pillar caps ("perches") unless they are genuinely required to preserve connectivity between
///     normal walkable areas (adapted from MappingTheRealm's PerchFilter pairwise reachability restoration).
/// </summary>
internal static class GroundPerchPruner
{
    // Navex builds ground regions with REGION_MIN_AREA = 16 cells (1.0 m^2 at 0.25m cell size).
    // Candidate junk perches are either compact isolated rock nubs/pillar caps (<= 2.25m extent, <= 4.25 m^2)
    // or newly-preserved tiny/sliver isolated ledges below 3.0 m^2 (e.g. narrow cliff shelves).
    private const float JUNK_MAX_EXTENT = 2.25f;

    private const float JUNK_MAX_AREA = 4.25f;

    private const float JUNK_SLIVER_MAX_AREA = 3.0f;

    private const float ENDPOINT_MATCH_RADIUS_XZ = 0.85f;

    private const float ENDPOINT_MATCH_MAX_DY = 0.85f;

    private readonly record struct PieceLink
    (
        int From,
        int To
    );

    public static void Prune
    (
        RcPolyMesh                                 pmesh,
        HashSet<int>?                              protectedRegions,
        List<DropDownLinkGenerator.DropDownLink>   dropLinks,
        List<UpwardJumpLinkGenerator.UpwardJumpLink> jumpLinks
    )
    {
        if (pmesh.npolys == 0 ||
            (dropLinks.Count == 0 && jumpLinks.Count == 0))
            return;

        var polyCount  = pmesh.npolys;
        var nvp        = pmesh.nvp;
        var polyPiece  = new int[polyCount];
        Array.Fill(polyPiece, -1);

        var queue      = new int[polyCount];
        var pieceCount = 0;

        for (var seed = 0; seed < polyCount; ++seed)
        {
            if (polyPiece[seed] >= 0)
                continue;

            var pieceId = pieceCount++;
            polyPiece[seed] = pieceId;
            queue[0]        = seed;
            var tail = 1;

            for (var head = 0; head < tail; ++head)
            {
                var p        = queue[head];
                var polyBase = p * nvp * 2;

                for (var j = 0; j < nvp; ++j)
                {
                    if (pmesh.polys[polyBase + j] == RcRecast.RC_MESH_NULL_IDX)
                        break;

                    var nei = pmesh.polys[polyBase + nvp + j];

                    if (nei == RcRecast.RC_MESH_NULL_IDX || (nei & 0x8000) != 0)
                        continue;

                    if (nei < polyCount && polyPiece[nei] < 0)
                    {
                        polyPiece[nei] = pieceId;
                        queue[tail++]  = nei;
                    }
                }
            }
        }

        if (pieceCount <= 1)
            return;

        var minX         = new float[pieceCount];
        var maxX         = new float[pieceCount];
        var minZ         = new float[pieceCount];
        var maxZ         = new float[pieceCount];
        var area         = new double[pieceCount];
        var touchesTile  = new bool[pieceCount];
        var isProtected  = new bool[pieceCount];

        Array.Fill(minX, float.PositiveInfinity);
        Array.Fill(minZ, float.PositiveInfinity);
        Array.Fill(maxX, float.NegativeInfinity);
        Array.Fill(maxZ, float.NegativeInfinity);

        var bminX = pmesh.bmin.X;
        var bminY = pmesh.bmin.Y;
        var bminZ = pmesh.bmin.Z;
        var cs    = pmesh.cs;
        var ch    = pmesh.ch;

        for (var p = 0; p < polyCount; ++p)
        {
            var piece    = polyPiece[p];
            var polyBase = p * nvp * 2;

            if (protectedRegions != null && protectedRegions.Contains(pmesh.regs[p]))
                isProtected[piece] = true;

            var vertCount = 0;

            for (var j = 0; j < nvp; ++j)
            {
                if (pmesh.polys[polyBase + j] == RcRecast.RC_MESH_NULL_IDX)
                    break;

                vertCount++;
            }

            if (vertCount < 3)
                continue;

            var twiceArea = 0d;

            for (var j = 0; j < vertCount; ++j)
            {
                var nei = pmesh.polys[polyBase + nvp + j];

                // Edge flag 0x8000..0x8003 indicates a tile-border portal (continues into an adjacent tile).
                if ((nei & 0x8000) != 0 && (nei & 0x0f) != 0x0f)
                    touchesTile[piece] = true;

                var va = pmesh.polys[polyBase + j] * 3;
                var vb = pmesh.polys[polyBase + (j + 1 == vertCount ? 0 : j + 1)] * 3;
                var ax = bminX + (pmesh.verts[va + 0] * cs);
                var az = bminZ + (pmesh.verts[va + 2] * cs);
                var bx = bminX + (pmesh.verts[vb + 0] * cs);
                var bz = bminZ + (pmesh.verts[vb + 2] * cs);

                minX[piece] = MathF.Min(minX[piece], ax);
                maxX[piece] = MathF.Max(maxX[piece], ax);
                minZ[piece] = MathF.Min(minZ[piece], az);
                maxZ[piece] = MathF.Max(maxZ[piece], az);
                twiceArea  += ((double)ax * bz) - ((double)bx * az);
            }

            area[piece] += Math.Abs(twiceArea) * 0.5d;
        }

        // Virtual node representing any landing/takeoff lying across the tile border (always non-junk).
        var externalPiece = pieceCount;
        var nodeCount     = pieceCount + 1;
        var junk          = new bool[nodeCount];
        var anyJunk       = false;
        var anyNormal     = false;

        for (var c = 0; c < pieceCount; ++c)
        {
            var extent = MathF.Max(maxX[c] - minX[c], maxZ[c] - minZ[c]);

            var isCompactPerch = extent <= JUNK_MAX_EXTENT && area[c] <= JUNK_MAX_AREA;
            var isSmallSliver  = area[c] < JUNK_SLIVER_MAX_AREA;

            if (!touchesTile[c] &&
                !isProtected[c] &&
                (isCompactPerch || isSmallSliver))
            {
                junk[c] = true;
                anyJunk = true;
            }
            else
            {
                anyNormal = true;
            }
        }

        if (!anyJunk || !anyNormal)
            return;

        // Precompute polygon AABBs & Y bounds for fast endpoint-to-piece resolution.
        var polyMinX = new float[polyCount];
        var polyMaxX = new float[polyCount];
        var polyMinZ = new float[polyCount];
        var polyMaxZ = new float[polyCount];
        var polyMinY = new float[polyCount];
        var polyMaxY = new float[polyCount];

        for (var p = 0; p < polyCount; ++p)
        {
            var polyBase = p * nvp * 2;
            float x0 = float.PositiveInfinity, x1 = float.NegativeInfinity;
            float y0 = float.PositiveInfinity, y1 = float.NegativeInfinity;
            float z0 = float.PositiveInfinity, z1 = float.NegativeInfinity;

            for (var j = 0; j < nvp; ++j)
            {
                var vi = pmesh.polys[polyBase + j];
                if (vi == RcRecast.RC_MESH_NULL_IDX)
                    break;

                var v  = vi * 3;
                var vx = bminX + (pmesh.verts[v + 0] * cs);
                var vy = bminY + (pmesh.verts[v + 1] * ch);
                var vz = bminZ + (pmesh.verts[v + 2] * cs);
                x0 = MathF.Min(x0, vx); x1 = MathF.Max(x1, vx);
                y0 = MathF.Min(y0, vy); y1 = MathF.Max(y1, vy);
                z0 = MathF.Min(z0, vz); z1 = MathF.Max(z1, vz);
            }

            polyMinX[p] = x0; polyMaxX[p] = x1;
            polyMinY[p] = y0; polyMaxY[p] = y1;
            polyMinZ[p] = z0; polyMaxZ[p] = z1;
        }

        var dropEndpoints = new (int From, int To)[dropLinks.Count];
        var jumpEndpoints = new (int From, int To)[jumpLinks.Count];
        var links         = new List<PieceLink>(dropLinks.Count + jumpLinks.Count);
        var outgoing      = new List<int>?[nodeCount];
        var hasIncoming   = new bool[nodeCount];

        for (var i = 0; i < dropLinks.Count; ++i)
        {
            var from = ResolvePiece(dropLinks[i].Start);
            var to   = ResolvePiece(dropLinks[i].End);
            dropEndpoints[i] = (from, to);
            AddPieceEdge(from, to);
        }

        for (var i = 0; i < jumpLinks.Count; ++i)
        {
            var from = ResolvePiece(jumpLinks[i].Start);
            var to   = ResolvePiece(jumpLinks[i].End);
            jumpEndpoints[i] = (from, to);
            AddPieceEdge(from, to);
        }

        // Preserve escape drops off isolated perches that have no incoming links (nothing can route through them,
        // so keeping their outgoing link only helps if the player starts on that pillar/rooftop).
        for (var c = 0; c < pieceCount; ++c)
        {
            if (junk[c] && !hasIncoming[c])
                junk[c] = false;
        }

        RestorePairwise(links, outgoing, junk);

        var dropWrite = 0;

        for (var i = 0; i < dropLinks.Count; ++i)
        {
            var (from, to) = dropEndpoints[i];

            if (!junk[from] && !junk[to])
                dropLinks[dropWrite++] = dropLinks[i];
        }

        if (dropWrite < dropLinks.Count)
            dropLinks.RemoveRange(dropWrite, dropLinks.Count - dropWrite);

        var jumpWrite = 0;

        for (var i = 0; i < jumpLinks.Count; ++i)
        {
            var (from, to) = jumpEndpoints[i];

            if (!junk[from] && !junk[to])
                jumpLinks[jumpWrite++] = jumpLinks[i];
        }

        if (jumpWrite < jumpLinks.Count)
            jumpLinks.RemoveRange(jumpWrite, jumpLinks.Count - jumpWrite);

        void AddPieceEdge(int from, int to)
        {
            if (from == to)
                return;

            var edgeIdx = links.Count;
            links.Add(new(from, to));
            (outgoing[from] ??= []).Add(edgeIdx);
            hasIncoming[to] = true;
        }

        int ResolvePiece(Vector3 point)
        {
            var bestPoly   = -1;
            var bestDistSq = ENDPOINT_MATCH_RADIUS_XZ * ENDPOINT_MATCH_RADIUS_XZ;

            for (var p = 0; p < polyCount; ++p)
            {
                if (point.Y < polyMinY[p] - ENDPOINT_MATCH_MAX_DY ||
                    point.Y > polyMaxY[p] + ENDPOINT_MATCH_MAX_DY ||
                    point.X < polyMinX[p] - ENDPOINT_MATCH_RADIUS_XZ ||
                    point.X > polyMaxX[p] + ENDPOINT_MATCH_RADIUS_XZ ||
                    point.Z < polyMinZ[p] - ENDPOINT_MATCH_RADIUS_XZ ||
                    point.Z > polyMaxZ[p] + ENDPOINT_MATCH_RADIUS_XZ)
                    continue;

                var distSq = DistanceSqToPolygonXZ(pmesh, p, point.X, point.Z);

                if (distSq <= bestDistSq)
                {
                    bestDistSq = distSq;
                    bestPoly   = p;

                    if (distSq == 0f)
                        break;
                }
            }

            return bestPoly >= 0 ?
                       polyPiece[bestPoly] :
                       externalPiece;
        }
    }

    private static void RestorePairwise
    (
        List<PieceLink> links,
        List<int>?[]    outgoing,
        bool[]          junk
    )
    {
        var count  = junk.Length;
        var normal = new bool[count];
        var parent = new int[count];
        var queue  = new int[count];

        while (true)
        {
            var changed = false;

            for (var x = 0; x < count; ++x)
            {
                if (junk[x] || outgoing[x] is not { } first)
                    continue;

                var entersJunk = false;

                for (var i = 0; i < first.Count; ++i)
                {
                    if (junk[links[first[i]].To])
                    {
                        entersJunk = true;
                        break;
                    }
                }

                if (!entersJunk)
                    continue;

                // BFS using only non-junk pieces.
                Array.Clear(normal);
                normal[x] = true;
                queue[0]  = x;
                var tail = 1;

                for (var head = 0; head < tail; ++head)
                {
                    if (outgoing[queue[head]] is not { } edges)
                        continue;

                    for (var i = 0; i < edges.Count; ++i)
                    {
                        var to = links[edges[i]].To;

                        if (!junk[to] && !normal[to])
                        {
                            normal[to]    = true;
                            queue[tail++] = to;
                        }
                    }
                }

                // BFS allowing junk stepping stones to check if any non-junk piece becomes newly reachable.
                Array.Fill(parent, -1);
                parent[x] = x;
                queue[0]  = x;
                tail      = 1;

                for (var head = 0; head < tail; ++head)
                {
                    var from = queue[head];

                    if (outgoing[from] is not { } edges)
                        continue;

                    for (var i = 0; i < edges.Count; ++i)
                    {
                        var to = links[edges[i]].To;

                        if (parent[to] >= 0)
                            continue;

                        parent[to] = from;

                        if (junk[to])
                        {
                            queue[tail++] = to;
                            continue;
                        }

                        if (normal[to])
                            continue;

                        for (var at = from; at != x; at = parent[at])
                            junk[at] = false;

                        changed = true;
                        break;
                    }

                    if (changed)
                        break;
                }
            }

            if (!changed)
                return;
        }
    }

    private static float DistanceSqToPolygonXZ
    (
        RcPolyMesh pmesh,
        int        polyIndex,
        float      px,
        float      pz
    )
    {
        var nvp       = pmesh.nvp;
        var polyBase  = polyIndex * nvp * 2;
        var bminX     = pmesh.bmin.X;
        var bminZ     = pmesh.bmin.Z;
        var cs        = pmesh.cs;
        var vertCount = 0;

        for (var j = 0; j < nvp; ++j)
        {
            if (pmesh.polys[polyBase + j] == RcRecast.RC_MESH_NULL_IDX)
                break;

            vertCount++;
        }

        if (vertCount < 3)
            return float.PositiveInfinity;

        var inside    = false;
        var minDistSq = float.PositiveInfinity;

        for (int i = 0, j = vertCount - 1; i < vertCount; j = i++)
        {
            var va = pmesh.polys[polyBase + j] * 3;
            var vb = pmesh.polys[polyBase + i] * 3;
            var ax = bminX + (pmesh.verts[va + 0] * cs);
            var az = bminZ + (pmesh.verts[va + 2] * cs);
            var bx = bminX + (pmesh.verts[vb + 0] * cs);
            var bz = bminZ + (pmesh.verts[vb + 2] * cs);

            if (((az > pz) != (bz > pz)) &&
                (px < ((bx - ax) * (pz - az) / (bz - az)) + ax))
                inside = !inside;

            var ex  = bx - ax;
            var ez  = bz - az;
            var len = (ex * ex) + (ez * ez);
            var t   = len > 1e-12f ? Math.Clamp((((px - ax) * ex) + ((pz - az) * ez)) / len, 0f, 1f) : 0f;
            var dx  = (ax + (ex * t)) - px;
            var dz  = (az + (ez * t)) - pz;
            var dSq = (dx * dx) + (dz * dz);

            if (dSq < minDistSq)
                minDistSq = dSq;
        }

        return inside ? 0f : minDistSq;
    }
}

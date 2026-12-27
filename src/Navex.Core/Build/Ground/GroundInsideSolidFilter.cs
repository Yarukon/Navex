using System.Numerics;
using DotRecast.Recast;
using Navex.Core.Build.Enums;
using Navex.Core.Build.Ground.Enums;
using Navex.Core.World;

namespace Navex.Core.Build.Ground;

/// <summary>
///     Drops walkable connected components trapped inside closed outward-normal solid shells (rocks, pillars,
///     buildings) or buried beneath single-sided overhanging terrain/rock caps (such as sunken cliff skirts inside
///     <c>tr*.pcb</c> terrain chunks).
/// </summary>
internal static class GroundInsideSolidFilter
{
    private const float RAY_MAX_DISTANCE = 48f;

    private const float VERTICAL_RAY_MAX_DISTANCE = 256f;

    private const int MAX_PROBES_PER_COMPONENT = 5;

    private const int REQUIRED_AXIS_BACKFACE_VOTES = 4;

    private const int REQUIRED_UPPER_BACKFACE_VOTES = 6;

    private const int REQUIRED_UPPER_TERRAIN_BACKFACE_VOTES = 5;

    private const int REQUIRED_UPPER_TERRAIN_BACKFACE_VOTES_WITH_ONE_MISS = 7;

    private const int REQUIRED_UPPER_BACKFACE_VOTES_FOR_NON_TERRAIN_CAP = 5;

    private const int REQUIRED_HORIZ_BACKFACE_VOTES_FOR_NON_TERRAIN_CAP = 2;

    private const double TIE_EPSILON = 1e-4;

    private const PrimitiveFlags IGNORED_SOLID_FLAGS = PrimitiveFlags.Ignore       |
                                                       PrimitiveFlags.VolumeOnly   |
                                                       PrimitiveFlags.WaterSurface;

    // 6 cardinal axes: +Y first so open-sky probes short-circuit the upper-hemisphere check immediately,
    // followed by the 4 horizontal axes and -Y.
    private static readonly Vector3[] AxisDirections =
    [
        Vector3.UnitY,
        Vector3.UnitX,
        -Vector3.UnitX,
        Vector3.UnitZ,
        -Vector3.UnitZ,
        -Vector3.UnitY
    ];

    // 8 angled upper-hemisphere rays (4 at ~63.4° elevation, 4 at 45° elevation) combined with +Y (9 total).
    // Steep enough to stay within the tile's terrain jobs even when buried 40-65m underground, yet wide
    // enough (45°) that real bridges/plazas under high city roofs (e.g. Limsa Mizzenmast) still see their
    // front-face railings and open sky rather than jumping over railings into the roof cap.
    private static readonly Vector3[] UpperAngledDirections =
    [
        Vector3.Normalize(new(0.5f,  1f, 0f)),
        Vector3.Normalize(new(-0.5f, 1f, 0f)),
        Vector3.Normalize(new(0f,    1f, 0.5f)),
        Vector3.Normalize(new(0f,    1f, -0.5f)),
        Vector3.Normalize(new(1f,    1f, 0f)),
        Vector3.Normalize(new(-1f,   1f, 0f)),
        Vector3.Normalize(new(0f,    1f, 1f)),
        Vector3.Normalize(new(0f,    1f, -1f))
    ];

    private readonly record struct RayHit(bool Hit, bool IsBackFace, double Distance, MeshType MeshType);

    public static void DropRegionsInsideSolids
    (
        ReadOnlySpan<GroundRasterizer.TileJob> jobs,
        RcCompactHeightfield                   chf,
        HashSet<int>?                          protectedRegions,
        Func<int, Vector3[]>                   ensureVertexBuffer
    )
    {
        if (jobs.IsEmpty || chf.spanCount == 0 || chf.maxRegions <= 0)
            return;

        var width  = chf.width;
        var height = chf.height;
        var border = chf.borderSize;
        var maxX   = width  - border;
        var maxZ   = height - border;
        var cells  = chf.cells;
        var spans  = chf.spans;
        var areas  = chf.areas;

        // Pass 1: group surviving ground spans (including connected border-margin spans so drop/jump link
        // generators cannot target culled underground layers across tile edges) into 4-neighbor walkable
        // connected components. Grouping by connected component rather than individual Recast watershed
        // regions ensures a floor under a single-sided bridge or awning that connects walkably to open
        // air is never false-culled.
        var compOf             = new int[chf.spanCount];
        var compInteriorCounts = new List<int> { 0 };
        var compTotalCounts    = new List<int> { 0 };
        var compProtected      = new List<bool> { false };
        var queue              = new Queue<(int X, int Z, int SpanIndex)>();
        var compCount          = 0;

        for (var z = 0; z < height; ++z)
        {
            var rowBase = z * width;

            for (var x = 0; x < width; ++x)
            {
                ref readonly var cell = ref cells[rowBase + x];

                for (int i = cell.index, end = cell.index + cell.count; i < end; ++i)
                {
                    if (compOf[i] != 0 || !IsCandidateSpan(areas[i], spans[i].reg))
                        continue;

                    var cid           = ++compCount;
                    var totalCount    = 0;
                    var interiorCount = 0;
                    var isProt        = false;
                    compOf[i]         = cid;
                    queue.Enqueue((x, z, i));

                    while (queue.Count > 0)
                    {
                        var (cx, cz, sIdx) = queue.Dequeue();
                        totalCount++;

                        if (cx >= border && cx < maxX && cz >= border && cz < maxZ)
                            interiorCount++;

                        var reg = spans[sIdx].reg;

                        if (!isProt && protectedRegions != null && (reg & RcRecast.RC_BORDER_REG) == 0 && protectedRegions.Contains(reg))
                            isProt = true;

                        ref readonly var span = ref spans[sIdx];

                        for (var dir = 0; dir < 4; ++dir)
                        {
                            var con = RcRecast.GetCon(in span, dir);

                            if (con == RcRecast.RC_NOT_CONNECTED)
                                continue;

                            var nx = cx + RcRecast.GetDirOffsetX(dir);
                            var nz = cz + RcRecast.GetDirOffsetY(dir);

                            if (nx < 0 || nx >= width || nz < 0 || nz >= height)
                                continue;

                            var nIdx = cells[(nz * width) + nx].index + con;

                            if (compOf[nIdx] != 0 || !IsCandidateSpan(areas[nIdx], spans[nIdx].reg))
                                continue;

                            compOf[nIdx] = cid;
                            queue.Enqueue((nx, nz, nIdx));
                        }
                    }

                    compInteriorCounts.Add(interiorCount);
                    compTotalCounts.Add(totalCount);
                    compProtected.Add(isProt);
                }
            }
        }

        if (compCount == 0)
            return;

        // Pass 2: collect up to MAX_PROBES_PER_COMPONENT evenly-spaced probe positions per component
        // (preferring interior spans so probes stay well within the tile's geometry jobs).
        var compCapacity = compCount + 1;
        var probes       = new Vector3[compCapacity * MAX_PROBES_PER_COMPONENT];
        var probeCount   = new int[compCapacity];
        var seenCount    = new int[compCapacity];
        var cs           = chf.cs;
        var ch           = chf.ch;
        var bminX        = chf.bmin.X;
        var bminY        = chf.bmin.Y;
        var bminZ        = chf.bmin.Z;

        for (var z = 0; z < height; ++z)
        {
            var rowBase    = z * width;
            var isInteriorZ = z >= border && z < maxZ;

            for (var x = 0; x < width; ++x)
            {
                var              isInterior = isInteriorZ && x >= border && x < maxX;
                ref readonly var cell       = ref cells[rowBase + x];

                for (int i = cell.index, end = cell.index + cell.count; i < end; ++i)
                {
                    var cid = compOf[i];

                    if (cid <= 0 || compProtected[cid])
                        continue;

                    var interiorTotal = compInteriorCounts[cid];

                    if (interiorTotal > 0 && !isInterior)
                        continue;

                    var total   = interiorTotal > 0 ? interiorTotal : compTotalCounts[cid];
                    var idx     = seenCount[cid]++;
                    var targetK = probeCount[cid];
                    var wanted  = Math.Min(MAX_PROBES_PER_COMPONENT, total);

                    if (targetK >= wanted)
                        continue;

                    var sampleIdx = wanted == 1 ? 0 : (int)((long)targetK * (total - 1) / (wanted - 1));

                    if (idx == sampleIdx)
                    {
                        probes[(cid * MAX_PROBES_PER_COMPONENT) + targetK] = new
                        (
                            bminX + ((x + 0.5f) * cs),
                            bminY + (spans[i].y * ch) + WorldCharacterPhysics.COLLISION_SPHERE_CENTER_Y,
                            bminZ + ((z + 0.5f) * cs)
                        );
                        probeCount[cid] = targetK + 1;
                    }
                }
            }
        }

        // Pass 3: test each candidate component; drop only when ALL sampled probes lie inside a solid / buried layer.
        var dropped    = new bool[compCapacity];
        var anyDropped = false;

        for (var cid = 1; cid <= compCount; ++cid)
        {
            var count = probeCount[cid];

            if (count == 0)
                continue;

            var allInside = true;
            var baseIdx   = cid * MAX_PROBES_PER_COMPONENT;

            for (var k = 0; k < count; ++k)
            {
                if (!IsInsideSolid(jobs, probes[baseIdx + k], ensureVertexBuffer))
                {
                    allInside = false;
                    break;
                }
            }

            if (allInside)
            {
                dropped[cid] = true;
                anyDropped   = true;
            }
        }

        if (!anyDropped)
            return;

        // Pass 4: clear culled component spans.
        for (var i = 0; i < chf.spanCount; ++i)
        {
            var cid = compOf[i];

            if (cid > 0 && dropped[cid])
            {
                ref readonly var current = ref spans[i];
                var builder = new RcCompactSpanBuilder
                {
                    y   = current.y,
                    reg = 0,
                    con = current.con,
                    h   = current.h
                };
                spans[i] = new(in builder);
                areas[i] = RcRecast.RC_NULL_AREA;
            }
        }
    }

    private static bool IsCandidateSpan
    (
        int area,
        int reg
    ) =>
        area != RcRecast.RC_NULL_AREA &&
        area != (int)NavmeshArea.Water &&
        reg != 0;

    private static bool IsInsideSolid
    (
        ReadOnlySpan<GroundRasterizer.TileJob> jobs,
        Vector3                                origin,
        Func<int, Vector3[]>                   ensureVertexBuffer
    )
    {
        var upHit          = CastClosestRay(jobs, origin, AxisDirections[0], VERTICAL_RAY_MAX_DISTANCE, ensureVertexBuffer);
        var upIsBack       = upHit.Hit && upHit.IsBackFace;
        var axisBackVotes  = upIsBack && upHit.Distance <= RAY_MAX_DISTANCE ? 1 : 0;
        var horizBackVotes = 0;

        for (var axis = 1; axis < AxisDirections.Length; ++axis)
        {
            var remaining = AxisDirections.Length - axis;

            // If +Y did not hit a back-face, Rule 2 cannot fire, so we can short-circuit as soon as
            // Rule 1 (>= 4 of 6 axes) becomes impossible.
            if (!upIsBack && axisBackVotes + remaining < REQUIRED_AXIS_BACKFACE_VOTES)
                return false;

            var hit = CastClosestRay(jobs, origin, AxisDirections[axis], RAY_MAX_DISTANCE, ensureVertexBuffer);

            if (hit.Hit && hit.IsBackFace)
            {
                axisBackVotes++;

                if (axis <= 4)
                    horizBackVotes++;

                if (axisBackVotes >= REQUIRED_AXIS_BACKFACE_VOTES)
                    return true;
            }
        }

        // Rule 2: buried beneath a single-sided overhanging terrain/rock cap (including deep underground
        // rocks/props buried 40-100m beneath continuous forest/mountain terrain, or rock pockets jammed
        // into cave corners where horizontal rays shoot into void or hit front-face walls).
        if (!upIsBack)
            return false;

        var allowTerrainCap    = upHit.MeshType == MeshType.Terrain;
        var allowNonTerrainCap = horizBackVotes >= REQUIRED_HORIZ_BACKFACE_VOTES_FOR_NON_TERRAIN_CAP;

        if (!allowTerrainCap && !allowNonTerrainCap)
            return false;

        // Scale angled reach with overhead depth so rays climbing into rising mountain cliffs above
        // deep caves (e.g. dy = 45..65m climbing to Y = 90..120m) do not stop short mid-air.
        var dy          = MathF.Max(0.25f, (float)upHit.Distance);
        var upperMaxDst = MathF.Min(VERTICAL_RAY_MAX_DISTANCE, MathF.Max(RAY_MAX_DISTANCE, (dy * 3.0f) + 32f));

        var upperBackVotes        = 1;
        var upperTerrainBackVotes = upHit.MeshType == MeshType.Terrain ? 1 : 0;
        var steepTerrainBackVotes = upperTerrainBackVotes;
        var upperMisses           = 0;
        var maxAllowedMisses      = allowTerrainCap ? 2 : 0;

        for (var i = 0; i < UpperAngledDirections.Length; ++i)
        {
            var remaining = UpperAngledDirections.Length - i;
            var minNeeded = allowNonTerrainCap ? REQUIRED_UPPER_BACKFACE_VOTES_FOR_NON_TERRAIN_CAP : REQUIRED_UPPER_BACKFACE_VOTES;

            if (upperBackVotes + remaining < minNeeded)
                return false;

            if (!allowNonTerrainCap)
            {
                var terrainNeeded = upperMisses == 0 ?
                                        REQUIRED_UPPER_TERRAIN_BACKFACE_VOTES :
                                        REQUIRED_UPPER_TERRAIN_BACKFACE_VOTES_WITH_ONE_MISS;

                if (upperTerrainBackVotes + remaining < terrainNeeded)
                    return false;
            }

            var hit = CastClosestRay(jobs, origin, UpperAngledDirections[i], upperMaxDst, ensureVertexBuffer);

            if (!hit.Hit)
            {
                upperMisses++;

                if (upperMisses > maxAllowedMisses)
                    return false;

                continue;
            }

            if (hit.IsBackFace)
            {
                upperBackVotes++;

                if (hit.MeshType == MeshType.Terrain)
                {
                    upperTerrainBackVotes++;

                    // First 4 entries of UpperAngledDirections are the 63.4° steep cone rays.
                    if (i < 4)
                        steepTerrainBackVotes++;
                }
            }
        }

        if (allowTerrainCap)
        {
            if (upperMisses == 0 &&
                upperBackVotes >= REQUIRED_UPPER_BACKFACE_VOTES &&
                upperTerrainBackVotes >= REQUIRED_UPPER_TERRAIN_BACKFACE_VOTES)
                return true;

            if (upperMisses == 1 &&
                upperBackVotes >= REQUIRED_UPPER_TERRAIN_BACKFACE_VOTES_WITH_ONE_MISS &&
                upperTerrainBackVotes >= REQUIRED_UPPER_TERRAIN_BACKFACE_VOTES_WITH_ONE_MISS)
                return true;

            // Near tile edges beneath rising mountain cliffs, up to 2 of the wider 45° rays may exit
            // the loaded tile box without hitting anything. Accept only when ALL 5 steep rays (+Y and
            // all 4 63.4° rays) and ALL 7 non-missing rays (zero front-faces) hit Terrain back-faces.
            if (upperMisses == 2 &&
                steepTerrainBackVotes == 5 &&
                upperTerrainBackVotes == REQUIRED_UPPER_TERRAIN_BACKFACE_VOTES_WITH_ONE_MISS)
                return true;
        }

        return allowNonTerrainCap &&
               upperMisses == 0 &&
               upperBackVotes >= REQUIRED_UPPER_BACKFACE_VOTES_FOR_NON_TERRAIN_CAP;
    }

    private static RayHit CastClosestRay
    (
        ReadOnlySpan<GroundRasterizer.TileJob> jobs,
        Vector3                                origin,
        Vector3                                dir,
        float                                  maxDistance,
        Func<int, Vector3[]>                   ensureVertexBuffer
    )
    {
        var end      = origin + (dir * maxDistance);
        var rayMinX  = MathF.Min(origin.X, end.X);
        var rayMaxX  = MathF.Max(origin.X, end.X);
        var rayMinY  = MathF.Min(origin.Y, end.Y);
        var rayMaxY  = MathF.Max(origin.Y, end.Y);
        var rayMinZ  = MathF.Min(origin.Z, end.Z);
        var rayMaxZ  = MathF.Max(origin.Z, end.Z);
        var bestT    = (double)maxDistance;
        var hitAny   = false;
        var backFace = false;
        var meshType = MeshType.FileMesh;

        foreach (ref readonly var job in jobs)
        {
            var bounds = job.WorldBounds;

            if (bounds.Max.X < rayMinX || bounds.Min.X > rayMaxX ||
                bounds.Max.Y < rayMinY || bounds.Min.Y > rayMaxY ||
                bounds.Max.Z < rayMinZ || bounds.Min.Z > rayMaxZ)
                continue;

            var vertices   = job.Part.VertexSpan;
            var primitives = job.Part.PrimitiveSpan;

            if (vertices.IsEmpty || primitives.IsEmpty)
                continue;

            ReadOnlySpan<Vector3> worldVerts;

            if (job.PretransformedVertices != null)
                worldVerts = job.PretransformedVertices;
            else if (job.Instance.WorldTransform.IsIdentity)
                worldVerts = vertices;
            else
            {
                var buf       = ensureVertexBuffer(vertices.Length);
                var transform = job.Instance.WorldTransform;

                for (var i = 0; i < vertices.Length; ++i)
                    buf[i] = transform.TransformCoordinate(vertices[i]);

                worldVerts = buf.AsSpan(0, vertices.Length);
            }

            var hasMaterialMask = job.Instance.MaterialMask != 0;
            var forceClear      = job.Instance.ForceClearPrimFlags;
            var forceSet        = job.Instance.ForceSetPrimFlags;

            foreach (ref readonly var prim in primitives)
            {
                var flags = hasMaterialMask ?
                                job.Instance.GetPrimitiveFlags(prim) :
                                (prim.Flags & ~forceClear) | forceSet;

                if ((flags & IGNORED_SOLID_FLAGS) != 0)
                    continue;

                var a = worldVerts[prim.V1];
                var b = worldVerts[prim.V2];
                var c = worldVerts[prim.V3];

                var triMinX = MathF.Min(a.X, MathF.Min(b.X, c.X));
                var triMaxX = MathF.Max(a.X, MathF.Max(b.X, c.X));

                if (triMaxX < rayMinX || triMinX > rayMaxX)
                    continue;

                var triMinY = MathF.Min(a.Y, MathF.Min(b.Y, c.Y));
                var triMaxY = MathF.Max(a.Y, MathF.Max(b.Y, c.Y));

                if (triMaxY < rayMinY || triMinY > rayMaxY)
                    continue;

                var triMinZ = MathF.Min(a.Z, MathF.Min(b.Z, c.Z));
                var triMaxZ = MathF.Max(a.Z, MathF.Max(b.Z, c.Z));

                if (triMaxZ < rayMinZ || triMinZ > rayMaxZ)
                    continue;

                // Möller–Trumbore ray-triangle intersection (det = -Dot(dir, Cross(e1, e2)): det < 0 => back-face).
                double e1x = (double)b.X - a.X, e1y = (double)b.Y - a.Y, e1z = (double)b.Z - a.Z;
                double e2x = (double)c.X - a.X, e2y = (double)c.Y - a.Y, e2z = (double)c.Z - a.Z;
                double px  = (dir.Y * e2z) - (dir.Z * e2y);
                double py  = (dir.Z * e2x) - (dir.X * e2z);
                double pz  = (dir.X * e2y) - (dir.Y * e2x);
                var    det = (e1x * px) + (e1y * py) + (e1z * pz);

                if (Math.Abs(det) < 1e-12)
                    continue;

                double tx = (double)origin.X - a.X, ty = (double)origin.Y - a.Y, tz = (double)origin.Z - a.Z;
                var    u  = ((tx * px) + (ty * py) + (tz * pz)) / det;

                if (u < -1e-6 || u > 1.0 + 1e-6)
                    continue;

                double qx = (ty * e1z) - (tz * e1y);
                double qy = (tz * e1x) - (tx * e1z);
                double qz = (tx * e1y) - (ty * e1x);
                var    v  = ((dir.X * qx) + (dir.Y * qy) + (dir.Z * qz)) / det;

                if (v < -1e-6 || u + v > 1.0 + 1e-6)
                    continue;

                var t = ((e2x * qx) + (e2y * qy) + (e2z * qz)) / det;

                if (t <= 1e-4 || t > bestT + TIE_EPSILON)
                    continue;

                var isBack = det < 0;

                if (!hitAny || t < bestT - TIE_EPSILON)
                {
                    bestT    = t;
                    hitAny   = true;
                    backFace = isBack;
                    meshType = job.MeshType;
                }
                else if (!isBack)
                {
                    // Coincident two-sided plane: prefer front-face so two-sided walls never vote back-face.
                    backFace = false;
                }
                else if (backFace && job.MeshType == MeshType.Terrain)
                {
                    meshType = MeshType.Terrain;
                }
            }
        }

        return new(hitAny, backFace, bestT, meshType);
    }
}

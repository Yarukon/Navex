using System.Numerics;
using System.Runtime.CompilerServices;
using DotRecast.Recast;
using Navex.Core.Build.Enums;
using Navex.Core.Build.Ground.Enums;
using Navex.Core.Build.Models;
using Navex.Core.Geometry;

namespace Navex.Core.Build.Ground;

internal static class GroundRasterizer
{
    internal const int STEEP_WALL_AREA = 60;

    internal const int FORCE_WALKABLE_AREA = 41;

    internal const int GROUND_WITH_WALL_AREA = 61;

    internal const int WALL_ABOVE_GROUND_AREA = 62;

    private const int WALL_FLUSH_MAX_DELTA_VOXELS = 1;

    public readonly record struct TileJob
    (
        MeshPart     Part,
        MeshInstance Instance,
        AABB         WorldBounds,
        Vector3[]?   PretransformedVertices = null,
        bool         HasWalkableCandidate   = true,
        MeshType     MeshType               = MeshType.FileMesh
    );

    public static void RasterizeJobs
    (
        ReadOnlySpan<TileJob> jobs,
        RcHeightfield         heightfield,
        float                 walkableNormalThresholdSq,
        int                   walkableClimbVoxels,
        int                   walkableHeightVoxels,
        Func<int, Vector3[]>  ensureVertexBuffer
    )
    {
        var tileMinX   = heightfield.bmin.X;
        var tileMaxX   = heightfield.bmax.X;
        var tileMinY   = heightfield.bmin.Y;
        var tileMaxY   = heightfield.bmax.Y;
        var tileMinZ   = heightfield.bmin.Z;
        var tileMaxZ   = heightfield.bmax.Z;
        var invCs      = 1.0f / heightfield.cs;
        var invCh      = 1.0f / heightfield.ch;
        var minSpanGap = Math.Max(0, walkableHeightVoxels - 1);

        foreach (ref readonly var job in jobs)
        {
            if (job.WorldBounds.Max.X < tileMinX ||
                job.WorldBounds.Min.X > tileMaxX ||
                job.WorldBounds.Max.Z < tileMinZ ||
                job.WorldBounds.Min.Z > tileMaxZ ||
                job.WorldBounds.Max.Y < tileMinY ||
                job.WorldBounds.Min.Y > tileMaxY)
                continue;

            var vertices   = job.Part.VertexSpan;
            var primitives = job.Part.PrimitiveSpan;

            if (vertices.IsEmpty ||
                primitives.IsEmpty)
                continue;

            ReadOnlySpan<Vector3> worldVerts;

            if (job.PretransformedVertices != null)
                worldVerts = job.PretransformedVertices;
            else if (job.Instance.WorldTransform.IsIdentity)
                worldVerts = vertices;
            else
            {
                var vertexBuffer = ensureVertexBuffer(vertices.Length);
                var transform    = job.Instance.WorldTransform;

                for (var i = 0; i < vertices.Length; ++i)
                    vertexBuffer[i] = transform.TransformCoordinate(vertices[i]);

                worldVerts = vertexBuffer.AsSpan(0, vertices.Length);
            }

            var hasMaterialMask = job.Instance.MaterialMask != 0;
            var forceClear      = job.Instance.ForceClearPrimFlags;
            var forceSet        = job.Instance.ForceSetPrimFlags;

            foreach (ref readonly var prim in primitives)
            {
                var v1 = worldVerts[prim.V1];
                var v2 = worldVerts[prim.V2];
                var v3 = worldVerts[prim.V3];

                var minX = MathF.Min(v1.X, MathF.Min(v2.X, v3.X));
                var maxX = MathF.Max(v1.X, MathF.Max(v2.X, v3.X));
                var minZ = MathF.Min(v1.Z, MathF.Min(v2.Z, v3.Z));
                var maxZ = MathF.Max(v1.Z, MathF.Max(v2.Z, v3.Z));

                if (maxX < tileMinX ||
                    minX > tileMaxX ||
                    maxZ < tileMinZ ||
                    minZ > tileMaxZ)
                    continue;

                var minY = MathF.Min(v1.Y, MathF.Min(v2.Y, v3.Y));
                var maxY = MathF.Max(v1.Y, MathF.Max(v2.Y, v3.Y));

                if (maxY < tileMinY ||
                    minY > tileMaxY)
                    continue;

                var flags = hasMaterialMask ?
                                job.Instance.GetPrimitiveFlags(prim) :
                                (prim.Flags & ~forceClear) | forceSet;

                if ((flags & (PrimitiveFlags.Ignore | PrimitiveFlags.VolumeOnly)) != 0)
                    continue;

                var e1X    = v2.X              - v1.X;
                var e1Y    = v2.Y              - v1.Y;
                var e1Z    = v2.Z              - v1.Z;
                var e2X    = v3.X              - v1.X;
                var e2Y    = v3.Y              - v1.Y;
                var e2Z    = v3.Z              - v1.Z;
                var crossX = (e1Y    * e2Z)    - (e1Z    * e2Y);
                var crossY = (e1Z    * e2X)    - (e1X    * e2Z);
                var crossZ = (e1X    * e2Y)    - (e1Y    * e2X);
                var lenSq  = (crossX * crossX) + (crossY * crossY) + (crossZ * crossZ);

                if (lenSq <= 0f)
                    continue;

                var areaId = ResolveAreaId(flags, crossY, lenSq, walkableNormalThresholdSq);
                RasterizeTriangle
                (
                    v1,
                    v2,
                    v3,
                    minX,
                    maxX,
                    minY,
                    maxY,
                    minZ,
                    maxZ,
                    crossX,
                    crossY,
                    crossZ,
                    lenSq,
                    areaId,
                    heightfield,
                    invCs,
                    invCh,
                    walkableClimbVoxels,
                    minSpanGap
                );
            }
        }
    }

    private static int ResolveAreaId
    (
        PrimitiveFlags flags,
        float          crossY,
        float          lenSq,
        float          walkableNormalThresholdSq
    )
    {
        if (flags.HasFlag(PrimitiveFlags.ForceUnwalkable))
            return RcRecast.RC_NULL_AREA;

        if (flags.HasFlag(PrimitiveFlags.WaterSurface))
        {
            return crossY > 0f ?
                       (int)NavmeshArea.Water :
                       RcRecast.RC_NULL_AREA;
        }

        if (flags.HasFlag(PrimitiveFlags.ForceWalkable))
            return crossY > 0f ?
                       FORCE_WALKABLE_AREA :
                       RcRecast.RC_NULL_AREA;

        if (crossY * crossY < walkableNormalThresholdSq * lenSq)
            return STEEP_WALL_AREA;

        if (crossY <= 0f)
            return RcRecast.RC_NULL_AREA;

        return (int)NavmeshArea.Ground;
    }

    public static void ClearStandaloneSteepWalls
    (
        RcHeightfield heightfield
    )
    {
        var spans = heightfield.spans;
        var pool  = heightfield.spanPool;

        for (var i = 0; i < spans.Length; ++i)
        {
            for (var spanIndex = spans[i]; spanIndex != 0; spanIndex = pool.Span(spanIndex).next)
            {
                ref var span = ref pool.Span(spanIndex);

                if (span.area == STEEP_WALL_AREA)
                    span.area = RcRecast.RC_NULL_AREA;
            }
        }
    }

    public static AABB TransformBounds
    (
        Matrix4x3 worldTransform,
        AABB      localBounds
    )
    {
        var localCenter = (localBounds.Min + localBounds.Max) * 0.5f;
        var localExtent = (localBounds.Max - localBounds.Min) * 0.5f;
        var axisX       = worldTransform.Row0;
        var axisY       = worldTransform.Row1;
        var axisZ       = worldTransform.Row2;
        var center      = (axisX              * localCenter.X) + (axisY              * localCenter.Y) + (axisZ              * localCenter.Z) + worldTransform.Row3;
        var extent      = (Vector3.Abs(axisX) * localExtent.X) + (Vector3.Abs(axisY) * localExtent.Y) + (Vector3.Abs(axisZ) * localExtent.Z);
        return new()
        {
            Min = center - extent,
            Max = center + extent
        };
    }

    private static void RasterizeTriangle
    (
        Vector3       v0,
        Vector3       v1,
        Vector3       v2,
        float         triMinX,
        float         triMaxX,
        float         triMinY,
        float         triMaxY,
        float         triMinZ,
        float         triMaxZ,
        float         crossX,
        float         crossY,
        float         crossZ,
        float         lenSq,
        int           areaId,
        RcHeightfield heightfield,
        float         inverseCellSize,
        float         inverseCellHeight,
        int           walkableClimbVoxels,
        int           minSpanGap
    )
    {
        var w                = heightfield.width;
        var h                = heightfield.height;
        var heightfieldBBMin = heightfield.bmin;
        var by               = heightfield.bmax.Y - heightfieldBBMin.Y;
        var cellSize         = heightfield.cs;

        var z0 = (int)MathF.Floor((triMinZ - heightfieldBBMin.Z) * inverseCellSize);
        var z1 = (int)MathF.Floor((triMaxZ - heightfieldBBMin.Z) * inverseCellSize);

        if (z0 == z1 &&
            z0 >= 0  &&
            z0 < h)
        {
            var x0 = (int)MathF.Floor((triMinX - heightfieldBBMin.X) * inverseCellSize);
            var x1 = (int)MathF.Floor((triMaxX - heightfieldBBMin.X) * inverseCellSize);

            if (x0 == x1 &&
                x0 >= 0  &&
                x0 < w)
            {
                var spanMin = triMinY - heightfieldBBMin.Y;
                var spanMax = triMaxY - heightfieldBBMin.Y;

                if (spanMax < 0.0f ||
                    spanMin > by)
                    return;

                if (spanMin < 0.0f)
                    spanMin = 0f;

                if (spanMax > by)
                    spanMax = by;

                QuantizeSpan(spanMin, spanMax, inverseCellHeight, out var spanMinCellIndex, out var spanMaxCellIndex);
                AddSpan(heightfield, x0, z0, spanMinCellIndex, spanMaxCellIndex, areaId, walkableClimbVoxels, minSpanGap);
                return;
            }
        }

        if (crossY * crossY > 1e-6f * lenSq)
        {
            RasterizePlanarTriangle
            (
                v0,
                v1,
                v2,
                triMinY,
                triMaxY,
                z0,
                z1,
                crossX,
                crossY,
                crossZ,
                areaId,
                heightfield,
                inverseCellSize,
                inverseCellHeight,
                walkableClimbVoxels,
                minSpanGap
            );
            return;
        }

        z0 = Math.Clamp(z0, -1, h - 1);
        z1 = Math.Clamp(z1, 0,  h - 1);

        Span<Vector3> buf   = stackalloc Vector3[7 * 4];
        var           @in   = 0;
        var           inRow = 7;
        var           p1    = 14;
        var           p2    = 21;

        buf[0] = v0;
        buf[1] = v1;
        buf[2] = v2;
        var nvIn = 3;

        for (var z = z0; z <= z1; ++z)
        {
            var cellZ = heightfieldBBMin.Z + (z * cellSize);
            int nvRow;

            if (z == z1 && triMaxZ <= cellZ + cellSize)
            {
                (inRow, @in) = (@in, inRow);
                nvRow        = nvIn;
                nvIn         = 0;
            }
            else
            {
                DividePoly(buf, @in, nvIn, inRow, out nvRow, p1, out nvIn, cellZ + cellSize, RcAxis.RC_AXIS_Z);
                (@in, p1) = (p1, @in);
            }

            if (nvRow >= 3 && z >= 0)
            {
                var minX = buf[inRow].X;
                var maxX = minX;

                for (var i = 1; i < nvRow; ++i)
                {
                    var v = buf[inRow + i].X;
                    minX = MathF.Min(minX, v);
                    maxX = MathF.Max(maxX, v);
                }

                var x0 = (int)MathF.Floor((minX - heightfieldBBMin.X) * inverseCellSize);
                var x1 = (int)MathF.Floor((maxX - heightfieldBBMin.X) * inverseCellSize);

                if (x1 >= 0 && x0 < w)
                {
                    x0 = Math.Clamp(x0, -1, w - 1);
                    x1 = Math.Clamp(x1, 0,  w - 1);

                    var nv2 = nvRow;

                    for (var x = x0; x <= x1; ++x)
                    {
                        var cx = heightfieldBBMin.X + (x * cellSize);
                        int nv;
                        int polyOffset;

                        if (x == x1 && maxX <= cx + cellSize)
                        {
                            polyOffset = inRow;
                            nv         = nv2;
                            nv2        = 0;
                        }
                        else
                        {
                            DividePoly(buf, inRow, nv2, p1, out nv, p2, out nv2, cx + cellSize, RcAxis.RC_AXIS_X);
                            (inRow, p2) = (p2, inRow);
                            polyOffset  = p1;
                        }

                        if (nv >= 3 && x >= 0)
                        {
                            var spanMin = buf[polyOffset].Y;
                            var spanMax = spanMin;

                            for (var i = 1; i < nv; ++i)
                            {
                                var y = buf[polyOffset + i].Y;
                                spanMin = MathF.Min(spanMin, y);
                                spanMax = MathF.Max(spanMax, y);
                            }

                            spanMin -= heightfieldBBMin.Y;
                            spanMax -= heightfieldBBMin.Y;

                            if (spanMax >= 0.0f && spanMin <= by)
                            {
                                if (spanMin < 0.0f)
                                    spanMin = 0f;

                                if (spanMax > by)
                                    spanMax = by;

                                QuantizeSpan(spanMin, spanMax, inverseCellHeight, out var spanMinCellIndex, out var spanMaxCellIndex);

                                AddSpan(heightfield, x, z, spanMinCellIndex, spanMaxCellIndex, areaId, walkableClimbVoxels, minSpanGap);
                            }
                        }

                        if (nv2 < 3)
                            break;
                    }
                }
            }

            if (nvIn < 3)
                break;
        }
    }

    private static void RasterizePlanarTriangle
    (
        Vector3       v0,
        Vector3       v1,
        Vector3       v2,
        float         triMinY,
        float         triMaxY,
        int           z0,
        int           z1,
        float         crossX,
        float         crossY,
        float         crossZ,
        int           areaId,
        RcHeightfield heightfield,
        float         inverseCellSize,
        float         inverseCellHeight,
        int           walkableClimbVoxels,
        int           minSpanGap
    )
    {
        var w        = heightfield.width;
        var h        = heightfield.height;
        var bminX    = heightfield.bmin.X;
        var bminY    = heightfield.bmin.Y;
        var bminZ    = heightfield.bmin.Z;
        var by       = heightfield.bmax.Y - bminY;
        var cellSize = heightfield.cs;

        var zMin = Math.Clamp(z0, 0, h - 1);
        var zMax = Math.Clamp(z1, 0, h - 1);

        if (zMin > zMax)
            return;

        var triMinRelY = triMinY - bminY;
        var triMaxRelY = triMaxY - bminY;

        if (triMaxRelY < 0.0f || triMinRelY > by)
            return;

        if (triMinRelY < 0.0f)
            triMinRelY = 0f;

        if (triMaxRelY > by)
            triMaxRelY = by;

        var r0x = v0.X - bminX;
        var r0y = v0.Y - bminY;
        var r0z = v0.Z - bminZ;
        var r1x = v1.X - bminX;
        var r1y = v1.Y - bminY;
        var r1z = v1.Z - bminZ;
        var r2x = v2.X - bminX;
        var r2y = v2.Y - bminY;
        var r2z = v2.Z - bminZ;

        var sign = crossY >= 0f ? 1f : -1f;

        var a0 = (r1z - r0z) * sign;
        var b0 = (r0x - r1x) * sign;
        var c0 = -((a0 * r0x) + (b0 * r0z));

        var a1 = (r2z - r1z) * sign;
        var b1 = (r1x - r2x) * sign;
        var c1 = -((a1 * r1x) + (b1 * r1z));

        var a2 = (r0z - r2z) * sign;
        var b2 = (r2x - r0x) * sign;
        var c2 = -((a2 * r2x) + (b2 * r2z));

        var stepX0  = a0 * cellSize;
        var stepZ0  = b0 * cellSize;
        var accept0 = MathF.Max(0f, stepX0) + MathF.Max(0f, stepZ0);
        var eps0    = 1e-5f * (MathF.Abs(stepX0) + MathF.Abs(stepZ0));

        var stepX1  = a1 * cellSize;
        var stepZ1  = b1 * cellSize;
        var accept1 = MathF.Max(0f, stepX1) + MathF.Max(0f, stepZ1);
        var eps1    = 1e-5f * (MathF.Abs(stepX1) + MathF.Abs(stepZ1));

        var stepX2  = a2 * cellSize;
        var stepZ2  = b2 * cellSize;
        var accept2 = MathF.Max(0f, stepX2) + MathF.Max(0f, stepZ2);
        var eps2    = 1e-5f * (MathF.Abs(stepX2) + MathF.Abs(stepZ2));

        if (triMaxY - triMinY <= 1e-4f)
        {
            QuantizeSpan(triMinRelY, triMaxRelY, inverseCellHeight, out var flatMinIdx, out var flatMaxIdx);

            for (var z = zMin; z <= zMax; ++z)
            {
                var cz = z * cellSize;

                if (!ComputeRowXBounds(r0x, r0z, r1x, r1z, r2x, r2z, cz, cz + cellSize, out var rowMinX, out var rowMaxX))
                    continue;

                var xStart = Math.Clamp((int)MathF.Floor(rowMinX * inverseCellSize), 0, w - 1);
                var xEnd   = Math.Clamp((int)MathF.Floor(rowMaxX * inverseCellSize), 0, w - 1);

                var startX = xStart * cellSize;
                var e0     = (a0 * startX) + (b0 * cz) + c0;
                var e1     = (a1 * startX) + (b1 * cz) + c1;
                var e2     = (a2 * startX) + (b2 * cz) + c2;

                for (var x = xStart; x <= xEnd; ++x)
                {
                    if (e0 + accept0 > eps0 &&
                        e1 + accept1 > eps1 &&
                        e2 + accept2 > eps2)
                        AddSpan(heightfield, x, z, flatMinIdx, flatMaxIdx, areaId, walkableClimbVoxels, minSpanGap);

                    e0 += stepX0;
                    e1 += stepX1;
                    e2 += stepX2;
                }
            }

            return;
        }

        var reject0 = MathF.Min(0f, stepX0) + MathF.Min(0f, stepZ0);
        var reject1 = MathF.Min(0f, stepX1) + MathF.Min(0f, stepZ1);
        var reject2 = MathF.Min(0f, stepX2) + MathF.Min(0f, stepZ2);

        var invCrossY    = 1f / crossY;
        var dydx         = -crossX * invCrossY;
        var dydz         = -crossZ * invCrossY;
        var stepYx       = dydx * cellSize;
        var stepYz       = dydz * cellSize;
        var dyMin        = MathF.Min(0f, stepYx) + MathF.Min(0f, stepYz);
        var dyMax        = MathF.Max(0f, stepYx) + MathF.Max(0f, stepYz);
        var planeOriginY = r0y - (dydx * r0x) - (dydz * r0z);

        var dx0 = r1x - r0x;
        var dy0 = r1y - r0y;
        var dz0 = r1z - r0z;
        var dx1 = r2x - r1x;
        var dy1 = r2y - r1y;
        var dz1 = r2z - r1z;
        var dx2 = r0x - r2x;
        var dy2 = r0y - r2y;
        var dz2 = r0z - r2z;

        for (var z = zMin; z <= zMax; ++z)
        {
            var cz    = z * cellSize;
            var czMax = cz + cellSize;

            if (!ComputeRowXBounds(r0x, r0z, r1x, r1z, r2x, r2z, cz, czMax, out var rowMinX, out var rowMaxX))
                continue;

            var xStart = Math.Clamp((int)MathF.Floor(rowMinX * inverseCellSize), 0, w - 1);
            var xEnd   = Math.Clamp((int)MathF.Floor(rowMaxX * inverseCellSize), 0, w - 1);

            var startX  = xStart * cellSize;
            var e0      = (a0 * startX) + (b0 * cz) + c0;
            var e1      = (a1 * startX) + (b1 * cz) + c1;
            var e2      = (a2 * startX) + (b2 * cz) + c2;
            var yCorner = planeOriginY + (xStart * stepYx) + (z * stepYz);

            for (var x = xStart; x <= xEnd; ++x)
            {
                if (e0 + accept0 > eps0 &&
                    e1 + accept1 > eps1 &&
                    e2 + accept2 > eps2)
                {
                    float spanMin;
                    float spanMax;

                    if (e0 + reject0 >= 0f &&
                        e1 + reject1 >= 0f &&
                        e2 + reject2 >= 0f)
                    {
                        spanMin = yCorner + dyMin;
                        spanMax = yCorner + dyMax;
                    }
                    else
                    {
                        var cx    = x * cellSize;
                        var cxMax = cx + cellSize;
                        spanMin = float.PositiveInfinity;
                        spanMax = float.NegativeInfinity;

                        ClipEdgeToCell(r0x, r0y, r0z, dx0, dy0, dz0, cx, cxMax, cz, czMax, ref spanMin, ref spanMax);
                        ClipEdgeToCell(r1x, r1y, r1z, dx1, dy1, dz1, cx, cxMax, cz, czMax, ref spanMin, ref spanMax);
                        ClipEdgeToCell(r2x, r2y, r2z, dx2, dy2, dz2, cx, cxMax, cz, czMax, ref spanMin, ref spanMax);

                        if (e0 >= -eps0 && e1 >= -eps1 && e2 >= -eps2)
                        {
                            if (yCorner < spanMin) spanMin = yCorner;
                            if (yCorner > spanMax) spanMax = yCorner;
                        }

                        if (e0 + stepX0 >= -eps0 && e1 + stepX1 >= -eps1 && e2 + stepX2 >= -eps2)
                        {
                            var y10 = yCorner + stepYx;
                            if (y10 < spanMin) spanMin = y10;
                            if (y10 > spanMax) spanMax = y10;
                        }

                        if (e0 + stepZ0 >= -eps0 && e1 + stepZ1 >= -eps1 && e2 + stepZ2 >= -eps2)
                        {
                            var y01 = yCorner + stepYz;
                            if (y01 < spanMin) spanMin = y01;
                            if (y01 > spanMax) spanMax = y01;
                        }

                        if (e0 + stepX0 + stepZ0 >= -eps0 && e1 + stepX1 + stepZ1 >= -eps1 && e2 + stepX2 + stepZ2 >= -eps2)
                        {
                            var y11 = yCorner + stepYx + stepYz;
                            if (y11 < spanMin) spanMin = y11;
                            if (y11 > spanMax) spanMax = y11;
                        }
                    }

                    if (spanMin <= spanMax)
                    {
                        if (spanMin < triMinRelY) spanMin = triMinRelY;
                        if (spanMax > triMaxRelY) spanMax = triMaxRelY;

                        if (spanMax >= 0f && spanMin <= by)
                        {
                            QuantizeSpan(spanMin, spanMax, inverseCellHeight, out var sminIdx, out var smaxIdx);
                            AddSpan(heightfield, x, z, sminIdx, smaxIdx, areaId, walkableClimbVoxels, minSpanGap);
                        }
                    }
                }

                e0      += stepX0;
                e1      += stepX1;
                e2      += stepX2;
                yCorner += stepYx;
            }
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool ComputeRowXBounds
    (
        float     r0x,
        float     r0z,
        float     r1x,
        float     r1z,
        float     r2x,
        float     r2z,
        float     zLo,
        float     zHi,
        out float minX,
        out float maxX
    )
    {
        minX = float.PositiveInfinity;
        maxX = float.NegativeInfinity;

        if (r0z >= zLo && r0z <= zHi)
        {
            if (r0x < minX) minX = r0x;
            if (r0x > maxX) maxX = r0x;
        }

        if (r1z >= zLo && r1z <= zHi)
        {
            if (r1x < minX) minX = r1x;
            if (r1x > maxX) maxX = r1x;
        }

        if (r2z >= zLo && r2z <= zHi)
        {
            if (r2x < minX) minX = r2x;
            if (r2x > maxX) maxX = r2x;
        }

        IntersectEdgeWithZBand(r0x, r0z, r1x, r1z, zLo, zHi, ref minX, ref maxX);
        IntersectEdgeWithZBand(r1x, r1z, r2x, r2z, zLo, zHi, ref minX, ref maxX);
        IntersectEdgeWithZBand(r2x, r2z, r0x, r0z, zLo, zHi, ref minX, ref maxX);

        return minX <= maxX;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void IntersectEdgeWithZBand
    (
        float     ax,
        float     az,
        float     bx,
        float     bz,
        float     zLo,
        float     zHi,
        ref float minX,
        ref float maxX
    )
    {
        var dz = bz - az;

        if (dz == 0f)
            return;

        if ((az < zLo && bz > zLo) || (bz < zLo && az > zLo))
        {
            var x = ax + ((bx - ax) * ((zLo - az) / dz));
            if (x < minX) minX = x;
            if (x > maxX) maxX = x;
        }

        if ((az < zHi && bz > zHi) || (bz < zHi && az > zHi))
        {
            var x = ax + ((bx - ax) * ((zHi - az) / dz));
            if (x < minX) minX = x;
            if (x > maxX) maxX = x;
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void ClipEdgeToCell
    (
        float     rx,
        float     ry,
        float     rz,
        float     dx,
        float     dy,
        float     dz,
        float     xMin,
        float     xMax,
        float     zMin,
        float     zMax,
        ref float spanMin,
        ref float spanMax
    )
    {
        var t0 = 0f;
        var t1 = 1f;

        if (!ClipAxis(-dx, rx - xMin, ref t0, ref t1) ||
            !ClipAxis(dx,  xMax - rx, ref t0, ref t1) ||
            !ClipAxis(-dz, rz - zMin, ref t0, ref t1) ||
            !ClipAxis(dz,  zMax - rz, ref t0, ref t1))
            return;

        var y0 = ry + (t0 * dy);
        var y1 = ry + (t1 * dy);

        if (y0 < y1)
        {
            if (y0 < spanMin) spanMin = y0;
            if (y1 > spanMax) spanMax = y1;
        }
        else
        {
            if (y1 < spanMin) spanMin = y1;
            if (y0 > spanMax) spanMax = y0;
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool ClipAxis
    (
        float     p,
        float     q,
        ref float t0,
        ref float t1
    )
    {
        if (p == 0f)
            return q >= 0f;

        var r = q / p;

        if (p < 0f)
        {
            if (r > t1)
                return false;

            if (r > t0)
                t0 = r;
        }
        else
        {
            if (r < t0)
                return false;

            if (r < t1)
                t1 = r;
        }

        return true;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void DividePoly
    (
        Span<Vector3> vertices,
        int           inVertsOffset,
        int           inVertsCount,
        int           outVerts1,
        out int       outVerts1Count,
        int           outVerts2,
        out int       outVerts2Count,
        float         axisOffset,
        int           axis
    )
    {
        var poly1Vert = 0;
        var poly2Vert = 0;

        if (inVertsCount > 0)
        {
            var previous      = vertices[inVertsOffset + inVertsCount - 1];
            var isAxisX       = axis == RcAxis.RC_AXIS_X;
            var previousDelta = axisOffset - (isAxisX ? previous.X : previous.Z);

            for (var i = 0; i < inVertsCount; ++i)
            {
                var point   = vertices[inVertsOffset + i];
                var delta   = axisOffset - (isAxisX ? point.X : point.Z);
                var crosses = (delta >= 0f) != (previousDelta >= 0f);

                if (crosses)
                {
                    var fraction     = previousDelta / (previousDelta - delta);
                    var intersection = previous + ((point - previous) * fraction);
                    vertices[outVerts1 + poly1Vert++] = intersection;
                    vertices[outVerts2 + poly2Vert++] = intersection;
                }

                if (delta > 0f || (!crosses && delta >= 0f))
                    vertices[outVerts1 + poly1Vert++] = point;

                if (delta < 0f || (!crosses && delta <= 0f))
                    vertices[outVerts2 + poly2Vert++] = point;

                previous      = point;
                previousDelta = delta;
            }
        }

        outVerts1Count = poly1Vert;
        outVerts2Count = poly2Vert;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void QuantizeSpan
    (
        float   spanMin,
        float   spanMax,
        float   inverseCellHeight,
        out int spanMinCellIndex,
        out int spanMaxCellIndex
    )
    {
        var minIndex = Math.Clamp((int)MathF.Floor(spanMin   * inverseCellHeight), 0, RcRecast.RC_SPAN_MAX_HEIGHT);
        var maxIndex = Math.Clamp((int)MathF.Ceiling(spanMax * inverseCellHeight), 0, RcRecast.RC_SPAN_MAX_HEIGHT);

        if (maxIndex <= minIndex)
        {
            if (minIndex > 0)
                minIndex--;
            else
                maxIndex = 1;
        }

        spanMinCellIndex = minIndex;
        spanMaxCellIndex = maxIndex;
    }

    private static void AddSpan
    (
        RcHeightfield heightfield,
        int           x,
        int           z,
        int           min,
        int           max,
        int           areaId,
        int           walkableClimbVoxels,
        int           minSpanGap
    )
    {
        if (areaId == STEEP_WALL_AREA && max - min < 2)
            areaId = RcRecast.RC_NULL_AREA;

        ref var head     = ref heightfield.spans[x + (z * heightfield.width)];
        var     pool     = heightfield.spanPool;
        var     current  = head;
        uint    previous = 0;

        while (current != 0 && pool.Span(current).smax < min - minSpanGap)
        {
            previous = current;
            current  = pool.Span(current).next;
        }

        if (current != 0 && pool.Span(current).smin <= max + minSpanGap)
        {
            ref var merged = ref pool.Span(current);
            var     next   = current;

            do
            {
                ref var span = ref pool.Span(next);
                areaId = MergeArea(areaId, max, span.area, span.smax, walkableClimbVoxels);
                min    = Math.Min(min, span.smin);
                max    = Math.Max(max, span.smax);

                var consumed = next;
                next = span.next;

                if (consumed != current)
                    pool.Free(consumed);
            }
            while (next != 0 && pool.Span(next).smin <= max + minSpanGap);

            merged.smin = min;
            merged.smax = max;
            merged.area = areaId;
            merged.next = next;
            return;
        }

        var index = pool.Alloc();
        pool.Span(index) = new()
        {
            smin = min,
            smax = max,
            area = areaId,
            next = current
        };

        if (previous == 0)
            head = index;
        else
            pool.Span(previous).next = index;
    }

    private static int MergeArea
    (
        int areaA,
        int maxA,
        int areaB,
        int maxB,
        int walkableClimbVoxels
    )
    {
        var diff = maxA - maxB;

        if (diff > walkableClimbVoxels)
            return areaA;

        if (diff < -walkableClimbVoxels)
            return areaB;

        if (areaA == FORCE_WALKABLE_AREA || areaB == FORCE_WALKABLE_AREA)
            return FORCE_WALKABLE_AREA;

        var hasGround = areaA is (int)NavmeshArea.Ground or GROUND_WITH_WALL_AREA or WALL_ABOVE_GROUND_AREA ||
                        areaB is (int)NavmeshArea.Ground or GROUND_WITH_WALL_AREA or WALL_ABOVE_GROUND_AREA;
        var hasWall   = areaA is STEEP_WALL_AREA or GROUND_WITH_WALL_AREA or WALL_ABOVE_GROUND_AREA ||
                        areaB is STEEP_WALL_AREA or GROUND_WITH_WALL_AREA or WALL_ABOVE_GROUND_AREA;

        if (hasGround && hasWall)
        {
            if (maxA == maxB)
            {
                return areaA is (int)NavmeshArea.Ground or GROUND_WITH_WALL_AREA ||
                       areaB is (int)NavmeshArea.Ground or GROUND_WITH_WALL_AREA ?
                           GROUND_WITH_WALL_AREA :
                           WALL_ABOVE_GROUND_AREA;
            }

            var hiArea = maxA > maxB ? areaA : areaB;
            var loArea = maxA > maxB ? areaB : areaA;

            if (hiArea is STEEP_WALL_AREA or WALL_ABOVE_GROUND_AREA)
                return WALL_ABOVE_GROUND_AREA;

            if (hiArea == GROUND_WITH_WALL_AREA)
                return GROUND_WITH_WALL_AREA;

            if (hiArea == (int)NavmeshArea.Ground)
            {
                return loArea is STEEP_WALL_AREA or WALL_ABOVE_GROUND_AREA &&
                       Math.Abs(diff) <= WALL_FLUSH_MAX_DELTA_VOXELS ?
                           GROUND_WITH_WALL_AREA :
                           (int)NavmeshArea.Ground;
            }

            return loArea == WALL_ABOVE_GROUND_AREA ?
                       WALL_ABOVE_GROUND_AREA :
                       GROUND_WITH_WALL_AREA;
        }

        if ((areaA == STEEP_WALL_AREA && areaB == RcRecast.RC_NULL_AREA) ||
            (areaB == STEEP_WALL_AREA && areaA == RcRecast.RC_NULL_AREA))
            return STEEP_WALL_AREA;

        var priorityA = GetAreaMergePriority(areaA);
        var priorityB = GetAreaMergePriority(areaB);

        if (priorityA != priorityB)
            return priorityA > priorityB ? areaA : areaB;

        return Math.Max(areaA, areaB);
    }

    private static int GetAreaMergePriority
    (
        int areaId
    ) =>
        areaId switch
        {
            FORCE_WALKABLE_AREA                                                        => 3,
            (int)NavmeshArea.Ground or GROUND_WITH_WALL_AREA or WALL_ABOVE_GROUND_AREA => 2,
            (int)NavmeshArea.Water                                                     => 1,
            RcRecast.RC_NULL_AREA or STEEP_WALL_AREA                                   => 0,
            _                                                                          => 1
        };
}

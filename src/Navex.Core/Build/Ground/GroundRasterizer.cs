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
    public readonly record struct TileJob
    (
        MeshPart     Part,
        MeshInstance Instance,
        AABB         WorldBounds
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

            var vertexBuffer = ensureVertexBuffer(vertices.Length);
            var transform    = job.Instance.WorldTransform;

            for (var i = 0; i < vertices.Length; ++i)
                vertexBuffer[i] = transform.TransformCoordinate(vertices[i]);

            foreach (ref readonly var prim in primitives)
            {
                var flags = job.Instance.GetPrimitiveFlags(prim);

                if ((flags & (PrimitiveFlags.Ignore | PrimitiveFlags.VolumeOnly)) != 0)
                    continue;

                var v1 = vertexBuffer[prim.V1];
                var v2 = vertexBuffer[prim.V2];
                var v3 = vertexBuffer[prim.V3];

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
            return (int)NavmeshArea.Ground;

        if (crossY          <= 0f ||
            crossY * crossY < walkableNormalThresholdSq * lenSq)
            return RcRecast.RC_NULL_AREA;

        return (int)NavmeshArea.Ground;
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
            DividePoly(buf, @in, nvIn, inRow, out var nvRow, p1, out nvIn, cellZ + cellSize, RcAxis.RC_AXIS_Z);
            (@in, p1) = (p1, @in);

            if (nvRow < 3 || z < 0)
                continue;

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

            if (x1 < 0 || x0 >= w)
                continue;

            x0 = Math.Clamp(x0, -1, w - 1);
            x1 = Math.Clamp(x1, 0,  w - 1);

            var nv2 = nvRow;

            for (var x = x0; x <= x1; ++x)
            {
                var cx = heightfieldBBMin.X + (x * cellSize);
                DividePoly(buf, inRow, nv2, p1, out var nv, p2, out nv2, cx + cellSize, RcAxis.RC_AXIS_X);
                (inRow, p2) = (p2, inRow);

                if (nv < 3 || x < 0)
                    continue;

                var spanMin = buf[p1].Y;
                var spanMax = spanMin;

                for (var i = 1; i < nv; ++i)
                {
                    var y = buf[p1 + i].Y;
                    spanMin = MathF.Min(spanMin, y);
                    spanMax = MathF.Max(spanMax, y);
                }

                spanMin -= heightfieldBBMin.Y;
                spanMax -= heightfieldBBMin.Y;

                if (spanMax < 0.0f || spanMin > by)
                    continue;

                if (spanMin < 0.0f)
                    spanMin = 0f;

                if (spanMax > by)
                    spanMax = by;

                QuantizeSpan(spanMin, spanMax, inverseCellHeight, out var spanMinCellIndex, out var spanMaxCellIndex);

                AddSpan(heightfield, x, z, spanMinCellIndex, spanMaxCellIndex, areaId, walkableClimbVoxels, minSpanGap);
            }
        }
    }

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
        var input     = vertices.Slice(inVertsOffset, inVertsCount);
        var poly1Vert = 0;
        var poly2Vert = 0;

        if (!input.IsEmpty)
        {
            var previous      = input[^1];
            var isAxisX       = axis == RcAxis.RC_AXIS_X;
            var previousDelta = axisOffset - (isAxisX ? previous.X : previous.Z);

            foreach (var point in input)
            {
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
            (int)NavmeshArea.Ground => 2,
            (int)NavmeshArea.Water  => 1,
            RcRecast.RC_NULL_AREA   => 0,
            _                       => 1
        };
}

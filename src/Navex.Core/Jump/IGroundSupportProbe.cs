using System.Numerics;
using DotRecast.Detour;
using Navex.Core.Build.Ground.Enums;
using Navex.Core.Extensions;
using Navex.Core.World;

namespace Navex.Core.Jump;

public readonly record struct GroundSupportSample
(
    bool    IsSupported,
    bool    IsCenterOnSurface,
    float   GroundY,
    float   DiscOverlap,
    Vector3 ContactPoint,
    Vector3 SurfaceNormal
)
{
    public static GroundSupportSample Unsupported => default;
}

public readonly record struct BodySphereSweepHit
(
    bool    IsBlocked,
    float   HitFraction,
    Vector3 ArrestedFootPosition,
    Vector3 ObstacleNormal
)
{
    public static BodySphereSweepHit Clear => default;
}

public interface IGroundSupportProbe
{
    bool IsAvailable { get; }

    GroundSupportSample ProbeFootSupport
    (
        Vector3 footPosition,
        float   maxStepUp   = WorldCharacterPhysics.MAX_CLIMB_HEIGHT,
        float   maxStepDown = 0.45f,
        float   footRadius  = WorldCharacterPhysics.COLLISION_SPHERE_RADIUS
    );

    BodySphereSweepHit SweepBodySphere
    (
        Vector3 fromFootPosition,
        Vector3 toFootPosition,
        float   maxWalkableLandingY,
        float   sphereRadius  = WorldCharacterPhysics.COLLISION_SPHERE_RADIUS,
        float   sphereCenterY = WorldCharacterPhysics.COLLISION_SPHERE_CENTER_Y
    );

    bool HasBodySphereClearance
    (
        Vector3 fromFootPosition,
        Vector3 toFootPosition,
        float   maxWalkableLandingY,
        float   sphereRadius  = WorldCharacterPhysics.COLLISION_SPHERE_RADIUS,
        float   sphereCenterY = WorldCharacterPhysics.COLLISION_SPHERE_CENTER_Y
    );
}

/// <summary>
///     Detour-backed fallback probe used when live game collision is unavailable.
/// </summary>
public sealed class NavmeshGroundSupportProbe
(
    DtNavMesh? mesh
) : IGroundSupportProbe
{
    private static readonly DtQueryDefaultFilter Filter = new
    (
        (int)(NavmeshPolyFlags.Ground | NavmeshPolyFlags.Water),
        (int)NavmeshPolyFlags.Unreachable,
        []
    );

    public bool IsAvailable => mesh != null;

    public GroundSupportSample ProbeFootSupport
    (
        Vector3 footPosition,
        float   maxStepUp   = WorldCharacterPhysics.MAX_CLIMB_HEIGHT,
        float   maxStepDown = 0.45f,
        float   footRadius  = WorldCharacterPhysics.COLLISION_SPHERE_RADIUS
    )
    {
        if (mesh == null)
            return GroundSupportSample.Unsupported;

        var query   = new DtNavMeshQuery(mesh);
        var halfExt = new Vector3(footRadius + 0.15f, MathF.Max(maxStepUp, maxStepDown) + 0.35f, footRadius + 0.15f);
        var status  = query.FindNearestPoly
        (
            footPosition.ToRecast(),
            halfExt.ToRecast(),
            Filter,
            out var polyRef,
            out var nearestRc,
            out var isOverPoly
        );

        if (status.Failed() || polyRef == 0)
            return GroundSupportSample.Unsupported;

        var nearest = nearestRc.ToSystem();
        var dy      = nearest.Y - footPosition.Y;

        if (dy > maxStepUp + 0.05f || dy < -maxStepDown - 0.05f)
            return GroundSupportSample.Unsupported;

        var dx        = footPosition.X - nearest.X;
        var dz        = footPosition.Z - nearest.Z;
        var horizDist = MathF.Sqrt((dx * dx) + (dz * dz));

        if (!isOverPoly && horizDist >= footRadius)
            return GroundSupportSample.Unsupported;

        var overlap = isOverPoly ?
                          footRadius :
                          MathF.Max(0.001f, footRadius - horizDist);

        return new
        (
            true,
            isOverPoly,
            nearest.Y,
            overlap,
            nearest,
            Vector3.UnitY
        );
    }

    public BodySphereSweepHit SweepBodySphere
    (
        Vector3 fromFootPosition,
        Vector3 toFootPosition,
        float   maxWalkableLandingY,
        float   sphereRadius  = WorldCharacterPhysics.COLLISION_SPHERE_RADIUS,
        float   sphereCenterY = WorldCharacterPhysics.COLLISION_SPHERE_CENTER_Y
    ) => BodySphereSweepHit.Clear;

    public bool HasBodySphereClearance
    (
        Vector3 fromFootPosition,
        Vector3 toFootPosition,
        float   maxWalkableLandingY,
        float   sphereRadius  = WorldCharacterPhysics.COLLISION_SPHERE_RADIUS,
        float   sphereCenterY = WorldCharacterPhysics.COLLISION_SPHERE_CENTER_Y
    ) => true;
}

/// <summary>
///     Analytic collision scene (oriented boxes, walkable floors, and triangles) for offline replay and unit tests.
/// </summary>
public sealed class AnalyticGroundSupportProbe : IGroundSupportProbe
{
    private readonly record struct OrientedBox
    (
        Vector3 Center,
        Vector3 HalfExtents,
        float   CosYaw,
        float   SinYaw,
        bool    TopSurfaceOnly
    );

    private readonly record struct Triangle3D
    (
        Vector3 A,
        Vector3 B,
        Vector3 C,
        Vector3 Normal,
        bool    DoubleSided
    );

    private static readonly float MinWalkableNormalY =
        MathF.Cos(WorldCharacterPhysics.MAX_WALKABLE_SLOPE_DEG * (MathF.PI / 180f));

    private readonly List<OrientedBox> boxes     = [];
    private readonly List<Triangle3D>  triangles = [];

    public bool IsAvailable => boxes.Count > 0 || triangles.Count > 0;

    public void AddWalkableFloorFromBounds
    (
        Vector3 min,
        Vector3 max,
        float   rotationYDegrees = 0f,
        float   thickness        = 0.42f
    )
    {
        var lo     = Vector3.Min(min, max);
        var hi     = Vector3.Max(min, max);
        var topY   = hi.Y;
        var halfX  = MathF.Max((hi.X - lo.X) * 0.5f, 0.05f);
        var halfZ  = MathF.Max((hi.Z - lo.Z) * 0.5f, 0.05f);
        var halfY  = MathF.Max(thickness * 0.5f, 0.02f);
        var center = new Vector3((lo.X + hi.X) * 0.5f, topY - halfY, (lo.Z + hi.Z) * 0.5f);
        AddOrientedBox(center, new(halfX, halfY, halfZ), rotationYDegrees, false);
    }

    public void AddOrientedBox
    (
        Vector3 center,
        Vector3 halfExtents,
        float   rotationYDegrees = 0f,
        bool    topSurfaceOnly   = false
    )
    {
        var rad        = rotationYDegrees * (MathF.PI / 180f);
        var (sin, cos) = MathF.SinCos(rad);
        boxes.Add(new(center, Vector3.Max(Vector3.Abs(halfExtents), new(0.005f)), cos, sin, topSurfaceOnly));
    }

    public void AddSolidBoxFromBounds
    (
        Vector3 min,
        Vector3 max,
        float   rotationYDegrees = 0f
    )
    {
        var lo = Vector3.Min(min, max);
        var hi = Vector3.Max(min, max);
        AddOrientedBox((lo + hi) * 0.5f, (hi - lo) * 0.5f, rotationYDegrees, false);
    }

    public void AddTriangle
    (
        Vector3 a,
        Vector3 b,
        Vector3 c,
        bool    doubleSided = true
    )
    {
        var cross = Vector3.Cross(b - a, c - a);
        var len   = cross.Length();

        if (len <= 1e-6f)
            return;

        triangles.Add(new(a, b, c, cross / len, doubleSided));
    }

    public GroundSupportSample ProbeFootSupport
    (
        Vector3 footPosition,
        float   maxStepUp   = WorldCharacterPhysics.MAX_CLIMB_HEIGHT,
        float   maxStepDown = 0.45f,
        float   footRadius  = WorldCharacterPhysics.COLLISION_SPHERE_RADIUS
    )
    {
        var minY = footPosition.Y - maxStepDown;
        var maxY = footPosition.Y + maxStepUp;
        var best = GroundSupportSample.Unsupported;

        foreach (var box in boxes)
        {
            var topY = box.Center.Y + box.HalfExtents.Y;

            if (topY < minY - 1e-3f || topY > maxY + 1e-3f)
                continue;

            var dx = footPosition.X - box.Center.X;
            var dz = footPosition.Z - box.Center.Z;

            // Inverse of Matrix4x4.CreateRotationY(rad): u = dx*cos - dz*sin, v = dx*sin + dz*cos.
            var u  = (dx * box.CosYaw) - (dz * box.SinYaw);
            var v  = (dx * box.SinYaw) + (dz * box.CosYaw);
            var cu = Math.Clamp(u, -box.HalfExtents.X, box.HalfExtents.X);
            var cv = Math.Clamp(v, -box.HalfExtents.Z, box.HalfExtents.Z);
            var du = u - cu;
            var dv = v - cv;
            var d2 = (du * du) + (dv * dv);

            if (d2 >= footRadius * footRadius)
                continue;

            var isInside = MathF.Abs(u) <= box.HalfExtents.X + 1e-5f &&
                           MathF.Abs(v) <= box.HalfExtents.Z + 1e-5f;
            float overlap;

            if (isInside)
            {
                var interior = MathF.Min(box.HalfExtents.X - MathF.Abs(u), box.HalfExtents.Z - MathF.Abs(v));
                overlap = footRadius + MathF.Max(0f, interior);
            }
            else
            {
                overlap = footRadius - MathF.Sqrt(d2);
            }

            var worldContactX = box.Center.X + (cu * box.CosYaw) + (cv * box.SinYaw);
            var worldContactZ = box.Center.Z - (cu * box.SinYaw) + (cv * box.CosYaw);
            var candidate = new GroundSupportSample
            (
                true,
                isInside,
                topY,
                overlap,
                new(worldContactX, topY, worldContactZ),
                Vector3.UnitY
            );

            if (IsBetterSupport(candidate, best))
                best = candidate;
        }

        foreach (var tri in triangles)
        {
            var normal = tri.Normal;

            if (tri.DoubleSided && normal.Y < 0f)
                normal = -normal;

            if (normal.Y < MinWalkableNormalY)
                continue;

            var closest = ClosestPointOnTriangleXZOr3D(footPosition, tri.A, tri.B, tri.C);

            if (closest.Y < minY - 1e-3f || closest.Y > maxY + 1e-3f)
                continue;

            var dx = footPosition.X - closest.X;
            var dz = footPosition.Z - closest.Z;
            var d2 = (dx * dx) + (dz * dz);

            if (d2 >= footRadius * footRadius)
                continue;

            var dist     = MathF.Sqrt(d2);
            var isInside = dist <= 1e-3f;
            var overlap  = isInside ? footRadius : footRadius - dist;
            var candidate = new GroundSupportSample
            (
                true,
                isInside,
                closest.Y,
                overlap,
                closest,
                normal
            );

            if (IsBetterSupport(candidate, best))
                best = candidate;
        }

        return best;
    }

    public BodySphereSweepHit SweepBodySphere
    (
        Vector3 fromFootPosition,
        Vector3 toFootPosition,
        float   maxWalkableLandingY,
        float   sphereRadius  = WorldCharacterPhysics.COLLISION_SPHERE_RADIUS,
        float   sphereCenterY = WorldCharacterPhysics.COLLISION_SPHERE_CENTER_Y
    )
    {
        var startCenter = fromFootPosition + new Vector3(0f, sphereCenterY, 0f);
        var endCenter   = toFootPosition   + new Vector3(0f, sphereCenterY, 0f);
        var segDelta    = endCenter - startCenter;
        var segLen      = segDelta.Length();
        var moveXZ      = new Vector2(segDelta.X, segDelta.Z);
        var hasMoveXZ   = moveXZ.LengthSquared() > 1e-6f;
        var moveDirXZ   = hasMoveXZ ? Vector2.Normalize(moveXZ) : Vector2.Zero;
        var steps       = Math.Max(1, (int)MathF.Ceiling(segLen / 0.03f));
        var outerRadius = MathF.Max(0.05f, sphereRadius - 0.005f);
        var radiusSq    = outerRadius * outerRadius;

        // Only allow strictly-parallel / separating flat wall touch (< 2.5cm skin, <= ~1° inward)
        // so any oblique pillar or corner clip is caught as blocked.
        var grazeInnerRadSq = MathF.Max(0.05f, outerRadius - 0.025f);
        grazeInnerRadSq    *= grazeInnerRadSq;

        for (var i = 0; i <= steps; ++i)
        {
            var t      = i / (float)steps;
            var center = Vector3.Lerp(startCenter, endCenter, t);

            foreach (var box in boxes)
            {
                if (box.TopSurfaceOnly)
                    continue;

                var rel = center - box.Center;
                var lx  = (rel.X * box.CosYaw) - (rel.Z * box.SinYaw);
                var ly  = rel.Y;
                var lz  = (rel.X * box.SinYaw) + (rel.Z * box.CosYaw);

                var cx = Math.Clamp(lx, -box.HalfExtents.X, box.HalfExtents.X);
                var cy = Math.Clamp(ly, -box.HalfExtents.Y, box.HalfExtents.Y);
                var cz = Math.Clamp(lz, -box.HalfExtents.Z, box.HalfExtents.Z);

                var dx = lx - cx;
                var dy = ly - cy;
                var dz = lz - cz;
                var d2 = (dx * dx) + (dy * dy) + (dz * dz);

                if (d2 >= radiusSq)
                    continue;

                var contactWorldY = box.Center.Y + cy;
                var isTopHit      = cy >= box.HalfExtents.Y - 1e-3f && dy > 0f && (dy * dy) >= ((dx * dx) + (dz * dz));

                if (isTopHit && contactWorldY <= maxWalkableLandingY + 0.02f)
                    continue;

                var wx     = (dx * box.CosYaw) + (dz * box.SinYaw);
                var wz     = -(dx * box.SinYaw) + (dz * box.CosYaw);
                var norm3D = new Vector3(wx, dy, wz);
                var nLen   = norm3D.Length();
                var normal = nLen > 1e-5f ? norm3D / nLen : -Vector3.Normalize(segDelta.LengthSquared() > 1e-6f ? segDelta : Vector3.UnitZ);

                if (hasMoveXZ && d2 >= grazeInnerRadSq)
                {
                    var normXZ = new Vector2(normal.X, normal.Z);

                    if (normXZ.LengthSquared() > 1e-6f && Vector2.Dot(moveDirXZ, Vector2.Normalize(normXZ)) >= -0.02f)
                        continue;
                }

                var contactWorldX = box.Center.X + (cx * box.CosYaw) + (cz * box.SinYaw);
                var contactWorldZ = box.Center.Z - (cx * box.SinYaw) + (cz * box.CosYaw);
                var arrestedFoot  = ComputeArrestedFoot(fromFootPosition, toFootPosition, t, center, new(contactWorldX, contactWorldY, contactWorldZ), normal, sphereRadius);
                return new(true, t, arrestedFoot, normal);
            }

            foreach (var tri in triangles)
            {
                var closest = ClosestPointOnTriangle3D(center, tri.A, tri.B, tri.C);
                var diff    = center - closest;
                var d2      = diff.LengthSquared();

                if (d2 >= radiusSq)
                    continue;

                var normal = tri.Normal;

                if (tri.DoubleSided && Vector3.Dot(diff, normal) < 0f)
                    normal = -normal;

                if (normal.Y >= MinWalkableNormalY && closest.Y <= maxWalkableLandingY + 0.02f)
                    continue;

                if (hasMoveXZ && d2 >= grazeInnerRadSq)
                {
                    var normXZ = new Vector2(normal.X, normal.Z);

                    if (normXZ.LengthSquared() > 1e-6f && Vector2.Dot(moveDirXZ, Vector2.Normalize(normXZ)) >= -0.02f)
                        continue;
                }

                var arrestedFoot = ComputeArrestedFoot(fromFootPosition, toFootPosition, t, center, closest, normal, sphereRadius);
                return new(true, t, arrestedFoot, normal);
            }
        }

        return BodySphereSweepHit.Clear;
    }

    public bool HasBodySphereClearance
    (
        Vector3 fromFootPosition,
        Vector3 toFootPosition,
        float   maxWalkableLandingY,
        float   sphereRadius  = WorldCharacterPhysics.COLLISION_SPHERE_RADIUS,
        float   sphereCenterY = WorldCharacterPhysics.COLLISION_SPHERE_CENTER_Y
    ) =>
        !SweepBodySphere(fromFootPosition, toFootPosition, maxWalkableLandingY, sphereRadius, sphereCenterY).IsBlocked;

    private static Vector3 ComputeArrestedFoot
    (
        Vector3 fromFoot,
        Vector3 toFoot,
        float   t,
        Vector3 hitSphereCenter,
        Vector3 contactPoint,
        Vector3 normal,
        float   sphereRadius
    )
    {
        var footY  = fromFoot.Y + ((toFoot.Y - fromFoot.Y) * t);
        var pushXZ = new Vector3(hitSphereCenter.X - contactPoint.X, 0f, hitSphereCenter.Z - contactPoint.Z);

        if (pushXZ.LengthSquared() <= 1e-6f)
            pushXZ = new(normal.X, 0f, normal.Z);

        if (pushXZ.LengthSquared() <= 1e-6f)
            return Vector3.Lerp(fromFoot, toFoot, t);

        var outDir = Vector3.Normalize(pushXZ);
        var stand  = contactPoint + (outDir * (sphereRadius + 0.002f));
        return new(stand.X, footY, stand.Z);
    }

    private static bool IsBetterSupport
    (
        in GroundSupportSample candidate,
        in GroundSupportSample current
    )
    {
        if (!current.IsSupported)
            return true;

        if (candidate.GroundY > current.GroundY + 0.08f)
            return true;

        if (current.GroundY > candidate.GroundY + 0.08f)
            return false;

        return candidate.DiscOverlap > current.DiscOverlap;
    }

    private static Vector3 ClosestPointOnTriangleXZOr3D
    (
        Vector3 p,
        Vector3 a,
        Vector3 b,
        Vector3 c
    )
    {
        var v0    = new Vector2(c.X - a.X, c.Z - a.Z);
        var v1    = new Vector2(b.X - a.X, b.Z - a.Z);
        var v2    = new Vector2(p.X - a.X, p.Z - a.Z);
        var dot00 = Vector2.Dot(v0, v0);
        var dot01 = Vector2.Dot(v0, v1);
        var dot02 = Vector2.Dot(v0, v2);
        var dot11 = Vector2.Dot(v1, v1);
        var dot12 = Vector2.Dot(v1, v2);
        var denom = (dot00 * dot11) - (dot01 * dot01);

        if (MathF.Abs(denom) > 1e-7f)
        {
            var inv = 1f / denom;
            var u   = ((dot11 * dot02) - (dot01 * dot12)) * inv;
            var v   = ((dot00 * dot12) - (dot01 * dot02)) * inv;

            if (u >= 0f && v >= 0f && u + v <= 1f)
                return a + ((c - a) * u) + ((b - a) * v);
        }

        var e0 = ClosestPointOnSegmentXZ(p, a, b);
        var e1 = ClosestPointOnSegmentXZ(p, b, c);
        var e2 = ClosestPointOnSegmentXZ(p, c, a);
        var d0 = HorizontalDistSq(p, e0);
        var d1 = HorizontalDistSq(p, e1);
        var d2 = HorizontalDistSq(p, e2);

        if (d0 <= d1 && d0 <= d2)
            return e0;

        return d1 <= d2 ? e1 : e2;
    }

    private static Vector3 ClosestPointOnSegmentXZ
    (
        Vector3 p,
        Vector3 a,
        Vector3 b
    )
    {
        var dx  = b.X - a.X;
        var dz  = b.Z - a.Z;
        var len = (dx * dx) + (dz * dz);

        if (len <= 1e-7f)
            return a;

        var t = Math.Clamp((((p.X - a.X) * dx) + ((p.Z - a.Z) * dz)) / len, 0f, 1f);
        return Vector3.Lerp(a, b, t);
    }

    private static float HorizontalDistSq
    (
        Vector3 a,
        Vector3 b
    )
    {
        var dx = a.X - b.X;
        var dz = a.Z - b.Z;
        return (dx * dx) + (dz * dz);
    }

    private static Vector3 ClosestPointOnTriangle3D
    (
        Vector3 p,
        Vector3 a,
        Vector3 b,
        Vector3 c
    )
    {
        var ab = b - a;
        var ac = c - a;
        var ap = p - a;
        var d1 = Vector3.Dot(ab, ap);
        var d2 = Vector3.Dot(ac, ap);

        if (d1 <= 0f && d2 <= 0f)
            return a;

        var bp = p - b;
        var d3 = Vector3.Dot(ab, bp);
        var d4 = Vector3.Dot(ac, bp);

        if (d3 >= 0f && d4 <= d3)
            return b;

        var vc = (d1 * d4) - (d3 * d2);

        if (vc <= 0f && d1 >= 0f && d3 <= 0f)
            return a + (ab * (d1 / (d1 - d3)));

        var cp = p - c;
        var d5 = Vector3.Dot(ab, cp);
        var d6 = Vector3.Dot(ac, cp);

        if (d6 >= 0f && d5 <= d6)
            return c;

        var vb = (d5 * d2) - (d1 * d6);

        if (vb <= 0f && d2 >= 0f && d6 <= 0f)
            return a + (ac * (d2 / (d2 - d6)));

        var va = (d3 * d6) - (d5 * d4);

        if (va <= 0f && (d4 - d3) >= 0f && (d5 - d6) >= 0f)
            return b + ((c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6))));

        var denom = 1f / (va + vb + vc);
        var v     = vb * denom;
        var w     = vc * denom;
        return a + (ab * v) + (ac * w);
    }
}

using System.Numerics;
using FFXIVClientStructs.FFXIV.Client.System.Framework;
using FFXIVClientStructs.FFXIV.Common.Component.BGCollision;
using Navex.Core.Jump;
using Navex.Core.World;

namespace Navex.Game;

/// <summary>
///     Queries FFXIV's live <see cref="BGCollisionModule" /> using the client's ground-support sphere parameters
///     (verified from ffxiv_dx11_7_59.exe sub_1417FE080 / sub_1417FEB60 / sub_1417FCFE0:
///     center +1.011m, pin radius 0.005m, foot radius 0.50m, Mask=0x2800, Value=0x2000).
/// </summary>
public sealed unsafe class BGCollisionSupportProbe : IGroundSupportProbe
{
    private const float CLIENT_SPHERE_CENTER_OFFSET_Y = 1.011f;
    private const float PIN_PROBE_RADIUS              = 0.005f;
    private const int   GROUND_COLLISION_LAYER_MASK   = 1;

    // Verified from sub_1417FEB60 (v42[0] = 0x2800, v42[1] = 0x2000) and FFXIVClientStructs.RaycastMaterialFilter
    // (Mask @ +0x00, Value @ +0x08): requires CharacterCollision (0x2000) and excludes WaterSurface (0x0800).
    private const ulong WALK_MATERIAL_FILTER_MASK  = 0x2800UL;
    private const ulong WALK_MATERIAL_FILTER_VALUE = 0x2000UL;

    private static readonly float MinWalkableNormalY =
        MathF.Cos(WorldCharacterPhysics.MAX_WALKABLE_SLOPE_DEG * (MathF.PI / 180f));

    public bool IsAvailable
    {
        get
        {
            var fw = Framework.Instance();

            if (fw == null || fw->BGCollisionModule == null || fw->BGCollisionModule->SceneManager == null)
                return false;

            return fw->BGCollisionModule->SceneManager->NumScenes > 0;
        }
    }

    public GroundSupportSample ProbeFootSupport
    (
        Vector3 footPosition,
        float   maxStepUp   = WorldCharacterPhysics.MAX_CLIMB_HEIGHT,
        float   maxStepDown = 0.45f,
        float   footRadius  = WorldCharacterPhysics.COLLISION_SPHERE_RADIUS
    )
    {
        var fw = Framework.Instance();

        if (fw == null || fw->BGCollisionModule == null)
            return GroundSupportSample.Unsupported;

        var bgc     = fw->BGCollisionModule;
        var originY = footPosition.Y + MathF.Max(CLIENT_SPHERE_CENTER_OFFSET_Y, maxStepUp + footRadius + 0.15f);
        var maxDist = (originY - footPosition.Y) + maxStepDown + footRadius + 0.30f;
        var minY    = footPosition.Y - maxStepDown - 0.04f;
        var maxY    = footPosition.Y + maxStepUp   + 0.04f;
        var downDir = new Vector3(0f, -1f, 0f);

        // 1. 0.005m pin probe (matches sub_1417FE080's small sphere @ 0x14211ADE4):
        //    determines if the foot center itself lies directly over walkable ground.
        if (TrySweepSphere(bgc, new(footPosition.X, originY, footPosition.Z), PIN_PROBE_RADIUS, downDir, maxDist, out var centerHit))
        {
            var centerNormal  = ExtractHitNormal(in centerHit, downDir);
            var centerContact = ExtractContactPoint(in centerHit, PIN_PROBE_RADIUS, centerNormal);

            if (centerNormal.Y >= MinWalkableNormalY &&
                centerContact.Y >= minY              &&
                centerContact.Y <= maxY)
            {
                return new
                (
                    true,
                    true,
                    centerContact.Y,
                    footRadius,
                    centerContact,
                    centerNormal
                );
            }
        }

        // 2. Full 0.50m foot-disc sphere sweep: detects edge overhang support like sub_1417FE080.
        var sweepOrigin = new Vector3(footPosition.X, originY, footPosition.Z);

        if (!TrySweepSphere(bgc, sweepOrigin, footRadius, downDir, maxDist, out var discHit))
            return GroundSupportSample.Unsupported;

        var discNormal  = ExtractHitNormal(in discHit, downDir);
        var discContact = ExtractContactPoint(in discHit, footRadius, discNormal);

        // If the 0.50m downward sphere grazed an adjacent vertical wall before reaching the floor underneath
        // (e.g. narrow pegs L18..L22 protruding from a tower wall), nudge the sweep origin slightly off the wall
        // while keeping radial overlap measured from the true un-nudged footPosition.
        if (discNormal.Y < MinWalkableNormalY)
        {
            var wallNormalXZ = new Vector2(discNormal.X, discNormal.Z);
            var wallNormLen  = wallNormalXZ.Length();

            if (wallNormLen <= 1e-4f)
                return GroundSupportSample.Unsupported;

            var wallDirXZ = wallNormalXZ / wallNormLen;
            var wallDx    = footPosition.X - discContact.X;
            var wallDz    = footPosition.Z - discContact.Z;
            var wallDist  = MathF.Sqrt((wallDx * wallDx) + (wallDz * wallDz));
            var wallPen   = MathF.Max(0f, footRadius - wallDist);

            if (wallPen > 0.22f)
                return GroundSupportSample.Unsupported;

            var nudge       = wallPen + 0.02f;
            var nudgedStart = new Vector3(footPosition.X + (wallDirXZ.X * nudge), originY, footPosition.Z + (wallDirXZ.Y * nudge));

            if (!TrySweepSphere(bgc, nudgedStart, footRadius, downDir, maxDist, out discHit))
                return GroundSupportSample.Unsupported;

            discNormal  = ExtractHitNormal(in discHit, downDir);
            discContact = ExtractContactPoint(in discHit, footRadius, discNormal);
        }

        if (discNormal.Y < MinWalkableNormalY ||
            discContact.Y < minY              ||
            discContact.Y > maxY)
            return GroundSupportSample.Unsupported;

        var dx        = footPosition.X - discContact.X;
        var dz        = footPosition.Z - discContact.Z;
        var horizDist = MathF.Sqrt((dx * dx) + (dz * dz));

        if (horizDist >= footRadius)
            return GroundSupportSample.Unsupported;

        var overlap = MathF.Max(0.001f, footRadius - horizDist);

        return new
        (
            true,
            horizDist <= PIN_PROBE_RADIUS * 2f,
            discContact.Y,
            overlap,
            discContact,
            discNormal
        );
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
        var fw = Framework.Instance();

        if (fw == null || fw->BGCollisionModule == null)
            return BodySphereSweepHit.Clear;

        var bgc         = fw->BGCollisionModule;
        var start       = fromFootPosition + new Vector3(0f, sphereCenterY, 0f);
        var delta       = (toFootPosition + new Vector3(0f, sphereCenterY, 0f)) - start;
        var dist        = delta.Length();
        var outerRadius = MathF.Max(0.05f, sphereRadius - 0.005f);

        if (dist <= 1e-4f)
            return BodySphereSweepHit.Clear;

        var dir = delta / dist;

        if (!TrySweepSphere(bgc, start, outerRadius, dir, dist, out var hit))
            return BodySphereSweepHit.Clear;

        var normal  = ExtractHitNormal(in hit, dir);
        var contact = ExtractContactPoint(in hit, outerRadius, normal);

        // Matches sub_14182CA70: walkable surfaces at or below maxLandingY do not horizontally block airborne landing.
        if (normal.Y >= MinWalkableNormalY &&
            contact.Y <= maxWalkableLandingY + 0.025f)
            return BodySphereSweepHit.Clear;

        // Only allow strictly-parallel / separating flat wall touch (< 2.5cm skin, <= ~1.1° inward):
        // any oblique collision into a pillar or wall corner truncates airborne velocity in FFXIV and must report blocked.
        var moveXZ   = new Vector2(delta.X, delta.Z);
        var normalXZ = new Vector2(normal.X, normal.Z);

        if (moveXZ.LengthSquared() > 1e-6f && normalXZ.LengthSquared() > 1e-4f)
        {
            var cosIncidence = Vector2.Dot(Vector2.Normalize(moveXZ), Vector2.Normalize(normalXZ));

            if (cosIncidence >= -0.02f)
            {
                var grazeRadius = MathF.Max(0.05f, outerRadius - 0.025f);

                if (!TrySweepSphere(bgc, start, grazeRadius, dir, dist, out var coreHit))
                    return BodySphereSweepHit.Clear;

                var coreNormal  = ExtractHitNormal(in coreHit, dir);
                var coreContact = ExtractContactPoint(in coreHit, grazeRadius, coreNormal);

                if (coreNormal.Y >= MinWalkableNormalY &&
                    coreContact.Y <= maxWalkableLandingY + 0.025f)
                    return BodySphereSweepHit.Clear;
            }
        }

        var t      = Math.Clamp(hit.Distance / dist, 0f, 1f);
        var footY  = fromFootPosition.Y + ((toFootPosition.Y - fromFootPosition.Y) * t);
        var pushXZ = new Vector3(hit.Point.X - contact.X, 0f, hit.Point.Z - contact.Z);

        if (pushXZ.LengthSquared() <= 1e-6f)
            pushXZ = new(normal.X, 0f, normal.Z);

        Vector3 arrestedFoot;

        if (pushXZ.LengthSquared() > 1e-6f)
        {
            var outDir = Vector3.Normalize(pushXZ);
            var stand  = contact + (outDir * (sphereRadius + 0.002f));
            arrestedFoot = new(stand.X, footY, stand.Z);
        }
        else
        {
            arrestedFoot = Vector3.Lerp(fromFootPosition, toFootPosition, t);
        }

        return new(true, t, arrestedFoot, normal);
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

    private static bool TrySweepSphere
    (
        BGCollisionModule* bgc,
        Vector3            origin,
        float              radius,
        Vector3            direction,
        float              maxDistance,
        out RaycastHit     hit
    )
    {
        // sub_1405F09E0 reads a 16-byte float4 (X, Y, Z, Radius) from r8 and a 16-byte RaycastMaterialFilter from [rsp+30h].
        var hitLocal    = new RaycastHit();
        var sphereParam = new Vector4(origin.X, origin.Y, origin.Z, radius);
        var dirLocal    = direction;
        var matFilter   = new RaycastMaterialFilter
        {
            Mask  = WALK_MATERIAL_FILTER_MASK,
            Value = WALK_MATERIAL_FILTER_VALUE
        };

        var succeeded = bgc->SweepSphereMaterialFilter
        (
            &hitLocal,
            (Vector3*)&sphereParam,
            &dirLocal,
            maxDistance + 1e-4f,
            GROUND_COLLISION_LAYER_MASK,
            (int*)&matFilter
        );

        hit = hitLocal;
        return succeeded && hitLocal.Distance <= maxDistance + 1e-3f;
    }

    private static Vector3 ExtractHitNormal
    (
        in RaycastHit hit,
        Vector3       sweepDirection
    )
    {
        Vector3 normal;

        if (hit.Object != null && hit.Object->GetColliderType() == ColliderType.Cylinder)
        {
            normal = hit.Normal.LengthSquared() > 1e-6f ?
                         Vector3.Normalize(hit.Normal) :
                         Vector3.UnitY;
            return normal;
        }

        var cross = Vector3.Cross(hit.V2 - hit.V1, hit.V3 - hit.V2);
        var lenSq = cross.LengthSquared();

        if (lenSq > 1e-10f)
        {
            normal = cross / MathF.Sqrt(lenSq);

            if (hit.Object != null &&
                hit.Object->GetColliderType() == ColliderType.PlaneTwoSided &&
                Vector3.Dot(normal, sweepDirection) > 0f)
                normal = -normal;

            return normal;
        }

        return hit.Normal.LengthSquared() > 1e-6f ?
                   Vector3.Normalize(hit.Normal) :
                   Vector3.UnitY;
    }

    private static Vector3 ExtractContactPoint
    (
        in RaycastHit hit,
        float         sphereRadius,
        Vector3       normal
    )
    {
        if (hit.Object != null && hit.Object->GetColliderType() == ColliderType.Cylinder)
            return hit.Point - (normal * sphereRadius);

        var ab = hit.V2 - hit.V1;
        var ac = hit.V3 - hit.V1;

        if (Vector3.Cross(ab, ac).LengthSquared() <= 1e-12f)
            return hit.Point - (normal * sphereRadius);

        return ClosestPointOnTriangle3D(hit.Point, hit.V1, hit.V2, hit.V3);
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

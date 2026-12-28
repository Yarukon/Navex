using System.Numerics;
using DotRecast.Recast;
using Navex.Core.Build.Ground.Enums;
using Navex.Core.World;

namespace Navex.Core.Build.Ground;

/// <summary>
///     Validates generated drop-down and upward-jump links by replaying FFXIV's discrete frame-stepped
///     character physics across multiple frame rates (30/36/60/90 FPS), frame-time jitter, and approach speeds
///     against the tile heightfields.
/// </summary>
internal static class HeightfieldLinkReplayValidator
{
    private const float WALK_OFF_SPEED_SCALE = 0.75f;

    private const float SPRINT_MOVE_SPEED = 7.8f;

    private const float DROP_LANDING_MAX_DY = 0.65f;

    private const float DROP_LANDING_SPREAD_XZ = 1.50f;

    private const float JUMP_LANDING_MAX_DY = 0.45f;

    private const float MAX_UNWALKABLE_SUPPORT_STEP_UP = 0.10f;

    private const float MAX_UNWALKABLE_SUPPORT_STEP_DOWN = 0.15f;

    private const float MAX_UNWALKABLE_SUPPORT_TOTAL_DROP = 0.25f;

    private const float SPHERE_BOTTOM_OFFSET_Y = WorldCharacterPhysics.COLLISION_SPHERE_CENTER_Y - WorldCharacterPhysics.COLLISION_SPHERE_RADIUS;

    private static readonly float[] DropFrameRates = [30f, 60f, 90f];

    private static readonly float[] JumpFrameRates = [30f, 36f, 60f, 90f];

    private static readonly float[] FrameJitterMultipliers = [0.97f, 1.03f];

    private readonly record struct ReplayOutcome
    (
        bool    Landed,
        bool    ExitedBoundsOverTarget,
        float   LandX,
        float   LandY,
        float   LandZ
    );

    /// <summary>
    ///     Replays walking off a ledge at both normal run speed (6.0 m/s → 4.5 m/s airborne) and sprint speed
    ///     (7.8 m/s → 5.85 m/s airborne) across 30/60/90 FPS with frame jitter.
    ///     Rejects brittle mid-cliff slivers that a player overshoots into a deeper drop.
    /// </summary>
    public static bool ValidateDrop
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
        int                  lipStep,
        int                  lipY,
        int                  expectedLandY,
        int                  clearanceVoxels,
        int                  walkableClimbVoxels
    )
    {
        var cs            = chf.cs;
        var invCs         = 1.0f / cs;
        var ch            = chf.ch;
        var expectedLandW = chf.bmin.Y + (expectedLandY * ch);
        var startWorldY   = chf.bmin.Y + (startY        * ch);
        var lipWorldY     = chf.bmin.Y + (lipY          * ch);
        var lipDist       = lipStep * cs;
        var maxDropDepth  = MathF.Max(1.0f, (lipWorldY - expectedLandW) + 0.85f);

        // Start slightly behind the lip on solid ground so each FPS quantizes its own realistic walk-off tick.
        var runStartDist = MathF.Max(0f, lipDist - (1.25f * cs));
        var runStartX    = startWx + (dirX * runStartDist);
        var runStartZ    = startWz + (dirZ * runStartDist);

        var   hasRefLanding = false;
        float refLandX      = 0f;
        float refLandZ      = 0f;

        foreach (var fps in DropFrameRates)
        foreach (var jitter in FrameJitterMultipliers)
        {
            var dt = jitter / fps;

            var normal = SimulateDrop
            (
                shf,
                chf,
                runStartX,
                runStartZ,
                startWorldY,
                dirX,
                dirZ,
                tanX,
                tanZ,
                invCs,
                WorldCharacterPhysics.MOVE_SPEED,
                dt,
                expectedLandW,
                maxDropDepth,
                clearanceVoxels,
                walkableClimbVoxels
            );

            if (!normal.Landed)
                return false;

            if (!hasRefLanding)
            {
                hasRefLanding = true;
                refLandX      = normal.LandX;
                refLandZ      = normal.LandZ;
            }
            else
            {
                var dx = normal.LandX - refLandX;
                var dz = normal.LandZ - refLandZ;

                if ((dx * dx) + (dz * dz) > DROP_LANDING_SPREAD_XZ * DROP_LANDING_SPREAD_XZ)
                    return false;
            }
        }

        // Fast-speed (sprint) envelope check: must also land on the same target level instead of overshooting
        // a tiny mid-cliff perch into a deeper drop. Exiting the tile border over continuous target-level ground is allowed.
        foreach (var fps in DropFrameRates)
        {
            var fast = SimulateDrop
            (
                shf,
                chf,
                runStartX,
                runStartZ,
                startWorldY,
                dirX,
                dirZ,
                tanX,
                tanZ,
                invCs,
                SPRINT_MOVE_SPEED,
                1f / fps,
                expectedLandW,
                maxDropDepth,
                clearanceVoxels,
                walkableClimbVoxels
            );

            if (!fast.Landed && !fast.ExitedBoundsOverTarget)
                return false;
        }

        return true;
    }

    /// <summary>
    ///     Replays FFXIV's discrete frame-stepped upward jump trajectory across 30/36/60/90 FPS with ±3% frame jitter.
    ///     Rejects brittle takeoffs that clip the ledge lip or overshoot tiny narrow tops at different frame rates.
    /// </summary>
    public static bool ValidateUpwardJump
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
        float                linkDistXZ,
        int                  landY,
        float                horizontalSpeed,
        int                  clearanceVoxels,
        int                  footMarginVoxels
    )
    {
        var invCs         = 1.0f / chf.cs;
        var ch            = chf.ch;
        var takeoffWorldY = chf.bmin.Y + (takeoffY * ch);
        var landWorldY    = chf.bmin.Y + (landY    * ch);
        var deltaY        = landWorldY - takeoffWorldY;

        if (deltaY > WorldCharacterPhysics.CLIENT_MAX_JUMP_LANDING_HEIGHT)
            return false;

        if (AllJumpRatesPass(horizontalSpeed))
            return true;

        // Narrow curbs/ledges (e.g. 1.8m wide) are cleared at runtime by JumpTakeoffPlanner using a slower
        // walk/standing launch speed aimed at the landing edge rather than overshooting at full 6.0 m/s run speed.
        if (WorldCharacterPhysics.TryComputeJumpLandingTimeWindow(deltaY, out _, out var fallTime) &&
            fallTime > 0.05f)
        {
            var targetedSpeed = Math.Clamp
            (
                linkDistXZ / fallTime,
                WorldCharacterPhysics.WALK_MOVE_SPEED,
                horizontalSpeed
            );

            if (MathF.Abs(targetedSpeed - horizontalSpeed) > 0.25f &&
                AllJumpRatesPass(targetedSpeed))
                return true;
        }

        return false;

        bool AllJumpRatesPass(float speed)
        {
            foreach (var fps in JumpFrameRates)
            foreach (var jitter in FrameJitterMultipliers)
            {
                var dt = jitter / fps;

                var result = SimulateUpwardJump
                (
                    shf,
                    chf,
                    takeoffWx,
                    takeoffWz,
                    takeoffWorldY,
                    dirX,
                    dirZ,
                    tanX,
                    tanZ,
                    invCs,
                    landWorldY,
                    speed,
                    dt,
                    clearanceVoxels,
                    footMarginVoxels
                );

                if (!result.Landed && !result.ExitedBoundsOverTarget)
                    return false;
            }

            return true;
        }
    }

    private static ReplayOutcome SimulateDrop
    (
        RcHeightfield        shf,
        RcCompactHeightfield chf,
        float                startX,
        float                startZ,
        float                startY,
        float                dirX,
        float                dirZ,
        float                tanX,
        float                tanZ,
        float                invCs,
        float                groundSpeed,
        float                dt,
        float                expectedLandY,
        float                maxDropDepth,
        int                  clearanceVoxels,
        int                  walkableClimbVoxels
    )
    {
        var cs     = chf.cs;
        var ch     = chf.ch;
        var invCh  = 1.0f / ch;
        var bminX  = chf.bmin.X;
        var bminY  = chf.bmin.Y;
        var bminZ  = chf.bmin.Z;
        var width  = chf.width;
        var height = chf.height;
        var moveDt                       = MathF.Min(dt, WorldCharacterPhysics.MAX_HORIZONTAL_MOVE_STEP_SECONDS);
        var maxUnwalkableStepUpVoxels    = Math.Max(1, (int)MathF.Floor(MAX_UNWALKABLE_SUPPORT_STEP_UP    / ch));
        var maxUnwalkableStepDownVoxels  = Math.Max(1, (int)MathF.Floor(MAX_UNWALKABLE_SUPPORT_STEP_DOWN  / ch));
        var maxUnwalkableTotalDropVoxels = Math.Max(maxUnwalkableStepDownVoxels, (int)MathF.Floor(MAX_UNWALKABLE_SUPPORT_TOTAL_DROP / ch));

        var x                  = startX;
        var z                  = startZ;
        var y                  = startY;
        var lastWalkableVoxelY = (int)MathF.Round((startY - bminY) * invCh);
        var airborne           = false;
        var airSpeed           = groundSpeed * WALK_OFF_SPEED_SCALE;
        var airTime            = 0f;
        var dropY0             = startY;

        const int MAX_TICKS = 240;

        for (var tick = 0; tick < MAX_TICKS; ++tick)
        {
            var prevY = y;
            var stepD = (airborne ? airSpeed : groundSpeed) * moveDt;
            var nextX = x + (dirX * stepD);
            var nextZ = z + (dirZ * stepD);
            var cx    = (int)MathF.Floor((nextX - bminX) * invCs);
            var cz    = (int)MathF.Floor((nextZ - bminZ) * invCs);

            if (cx < 0 || cx >= width ||
                cz < 0 || cz >= height)
            {
                var prevCx = Math.Clamp((int)MathF.Floor((x - bminX) * invCs), 0, width  - 1);
                var prevCz = Math.Clamp((int)MathF.Floor((z - bminZ) * invCs), 0, height - 1);
                var borderHasTarget = HasWalkableNearY(chf, prevCx, prevCz, expectedLandY, DROP_LANDING_MAX_DY, clearanceVoxels);
                return new(false, airborne && borderHasTarget, x, y, z);
            }

            if (!airborne)
            {
                var curVoxelY = (int)MathF.Round((y - bminY) * invCh);

                if (TryFindSolidSupportNear
                    (
                        shf,
                        cx,
                        cz,
                        curVoxelY,
                        lastWalkableVoxelY,
                        walkableClimbVoxels,
                        maxUnwalkableStepUpVoxels,
                        maxUnwalkableStepDownVoxels,
                        maxUnwalkableTotalDropVoxels,
                        clearanceVoxels,
                        out var floorVoxelY,
                        out var floorIsWalkable
                    ))
                {
                    var floorY = bminY + (floorVoxelY * ch);

                    // Stop walking if we somehow looped on a flat shelf for > 2m without ever walking off.
                    if (tick > 45 && floorY >= startY - 0.50f)
                        return new(false, false, nextX, floorY, nextZ);

                    x = nextX;
                    z = nextZ;
                    y = floorY;

                    if (floorIsWalkable)
                        lastWalkableVoxelY = floorVoxelY;

                    continue;
                }

                // Walked off the cliff lip.
                airborne = true;
                airTime  = 0f;
                dropY0   = y;
            }

            airTime += dt;
            var fallDist = ComputeFreeFallDistance(airTime);
            var nextY    = dropY0 - fallDist;

            // Check mid-air touchdown on any solid surface actually crossed between prevY and nextY.
            if (TryFindCrossedSolidSurface(shf, cx, cz, bminY, ch, prevY + 0.05f, nextY - 0.02f, out var hitY))
            {
                if (MathF.Abs(hitY - expectedLandY) > DROP_LANDING_MAX_DY)
                    return new(false, false, nextX, hitY, nextZ);

                if (!HasWalkableNearY(chf, cx, cz, hitY, 0.35f, clearanceVoxels))
                    return new(false, false, nextX, hitY, nextZ);

                return new(true, false, nextX, hitY, nextZ);
            }

            // Still falling: verify 3D body clearance (center + lateral ±1 cell).
            var bodyMinVoxel = (int)MathF.Ceiling(((nextY + SPHERE_BOTTOM_OFFSET_Y) - bminY) * invCh);
            var bodyMaxVoxel = (int)MathF.Ceiling(((nextY + WorldCharacterPhysics.CHARACTER_HEIGHT) - bminY) * invCh);

            if (!HasOpenVerticalGap(shf, cx, cz, bodyMinVoxel, bodyMaxVoxel) ||
                !HasLateralOpenGap(shf, nextX, nextZ, tanX, tanZ, cs, invCs, bodyMinVoxel, bodyMaxVoxel))
                return new(false, false, nextX, nextY, nextZ);

            // Already fell past the expected landing platform without touching it (overshot mid-cliff perch!).
            if (nextY < expectedLandY - DROP_LANDING_MAX_DY ||
                dropY0 - nextY > maxDropDepth)
                return new(false, false, nextX, nextY, nextZ);

            x = nextX;
            z = nextZ;
            y = nextY;
        }

        return new(false, false, x, y, z);
    }

    private static ReplayOutcome SimulateUpwardJump
    (
        RcHeightfield        shf,
        RcCompactHeightfield chf,
        float                takeoffX,
        float                takeoffZ,
        float                takeoffY,
        float                dirX,
        float                dirZ,
        float                tanX,
        float                tanZ,
        float                invCs,
        float                expectedLandY,
        float                horizontalSpeed,
        float                dt,
        int                  clearanceVoxels,
        int                  footMarginVoxels
    )
    {
        var cs     = chf.cs;
        var ch     = chf.ch;
        var invCh  = 1.0f / ch;
        var bminX  = chf.bmin.X;
        var bminY  = chf.bmin.Y;
        var bminZ  = chf.bmin.Z;
        var width  = chf.width;
        var height = chf.height;
        var moveDt = MathF.Min(dt, WorldCharacterPhysics.MAX_HORIZONTAL_MOVE_STEP_SECONDS);

        var windupTicks = Math.Max(1, (int)MathF.Ceiling(WorldCharacterPhysics.JUMP_WINDUP_SECONDS / dt));
        var t0          = MathF.Max(0f, (windupTicks * dt) - WorldCharacterPhysics.JUMP_WINDUP_SECONDS);

        var x       = takeoffX;
        var z       = takeoffZ;
        var prevY   = takeoffY;
        var vyPrev  = WorldCharacterPhysics.JUMP_SPEED;
        var hasRise = expectedLandY <= takeoffY;

        const int MAX_TICKS = 180;

        for (var k = 0; k < MAX_TICKS; ++k)
        {
            var t           = t0 + (k * dt);
            var vyNew       = MathF.Max(-WorldCharacterPhysics.TERMINAL_FALL_SPEED, WorldCharacterPhysics.JUMP_SPEED - (WorldCharacterPhysics.GRAVITY * t));
            var crossedApex = (vyNew * vyPrev) < 0f;

            float relY;
            float vyCurr;

            if (crossedApex)
            {
                relY   = WorldCharacterPhysics.JUMP_HEIGHT;
                vyCurr = 0f;
            }
            else
            {
                relY = (WorldCharacterPhysics.JUMP_SPEED * t) - (0.5f * WorldCharacterPhysics.GRAVITY * t * t);

                if (vyNew <= -WorldCharacterPhysics.TERMINAL_FALL_SPEED)
                {
                    var maxStepDrop = -WorldCharacterPhysics.TERMINAL_FALL_SPEED * moveDt;
                    var rawDy       = (takeoffY + relY) - prevY;

                    if (MathF.Abs(rawDy) > MathF.Abs(maxStepDrop))
                        relY = (prevY + maxStepDrop) - takeoffY;
                }

                vyCurr = vyNew;
            }

            var nextX = takeoffX + (dirX * horizontalSpeed * t);
            var nextZ = takeoffZ + (dirZ * horizontalSpeed * t);
            var nextY = takeoffY + relY;
            var cx    = (int)MathF.Floor((nextX - bminX) * invCs);
            var cz    = (int)MathF.Floor((nextZ - bminZ) * invCs);

            if (cx < 0 || cx >= width ||
                cz < 0 || cz >= height)
            {
                var prevCx = Math.Clamp((int)MathF.Floor((x - bminX) * invCs), 0, width  - 1);
                var prevCz = Math.Clamp((int)MathF.Floor((z - bminZ) * invCs), 0, height - 1);
                var borderHasTarget = hasRise && HasWalkableNearY(chf, prevCx, prevCz, expectedLandY, JUMP_LANDING_MAX_DY, clearanceVoxels);
                return new(false, borderHasTarget, x, prevY, z);
            }

            if (!hasRise && nextY >= expectedLandY - 0.05f)
                hasRise = true;

            var descending = k > 0 && nextY <= prevY;

            // Check landing touchdown once descending across expectedLandY.
            if (hasRise && descending && nextY <= expectedLandY + 0.08f)
            {
                if (TryFindCrossedSolidSurface(shf, cx, cz, bminY, ch, prevY + 0.05f, nextY - 0.02f, out var hitY))
                {
                    if (MathF.Abs(hitY - expectedLandY) <= JUMP_LANDING_MAX_DY &&
                        HasWalkableNearYWithCellFallback(chf, cx, cz, dirX, dirZ, hitY, 0.35f, clearanceVoxels))
                        return new(true, false, nextX, hitY, nextZ);

                    return new(false, false, nextX, hitY, nextZ);
                }

                if (nextY < expectedLandY - JUMP_LANDING_MAX_DY)
                    return new(false, false, nextX, nextY, nextZ);
            }

            // Mid-air clearance check against solid spans in shf.
            var footVoxel = (int)MathF.Floor((nextY - bminY) * invCh) + footMarginVoxels;
            var headVoxel = (int)MathF.Ceiling(((nextY + WorldCharacterPhysics.CHARACTER_HEIGHT) - bminY) * invCh);

            if (k > 0)
            {
                if (!HasOpenVerticalGap(shf, cx, cz, footVoxel, headVoxel) ||
                    !HasLateralOpenGap(shf, nextX, nextZ, tanX, tanZ, cs, invCs, footVoxel + 2, headVoxel))
                    return new(false, false, nextX, nextY, nextZ);
            }

            x      = nextX;
            z      = nextZ;
            prevY  = nextY;
            vyPrev = vyCurr;
        }

        return new(false, false, x, prevY, z);
    }

    private static float ComputeFreeFallDistance
    (
        float airTime
    )
    {
        var capTime = WorldCharacterPhysics.TERMINAL_FALL_SPEED / WorldCharacterPhysics.GRAVITY;

        if (airTime <= capTime)
            return 0.5f * WorldCharacterPhysics.GRAVITY * airTime * airTime;

        var capDist = 0.5f * WorldCharacterPhysics.GRAVITY * capTime * capTime;
        return capDist + (WorldCharacterPhysics.TERMINAL_FALL_SPEED * (airTime - capTime));
    }

    private static bool TryFindSolidSupportNear
    (
        RcHeightfield shf,
        int           cx,
        int           cz,
        int           curVoxelY,
        int           lastWalkableVoxelY,
        int           walkableClimbVoxels,
        int           maxUnwalkableStepUpVoxels,
        int           maxUnwalkableStepDownVoxels,
        int           maxUnwalkableTotalDropVoxels,
        int           clearanceVoxels,
        out int       floorVoxelY,
        out bool      floorIsWalkable
    )
    {
        floorVoxelY     = 0;
        floorIsWalkable = false;
        var bestDelta = int.MaxValue;
        var found     = false;
        var spanIdx   = shf.spans[cx + (cz * shf.width)];
        var pool      = shf.spanPool;

        while (spanIdx != 0)
        {
            ref readonly var span = ref pool.Span(spanIdx);

            if (span.smax > curVoxelY + walkableClimbVoxels)
                break;

            var isWalkable = span.area != RcRecast.RC_NULL_AREA;
            var minSpanY = isWalkable ?
                               curVoxelY - walkableClimbVoxels :
                               Math.Max(curVoxelY - maxUnwalkableStepDownVoxels, lastWalkableVoxelY - maxUnwalkableTotalDropVoxels);
            var maxSpanY = isWalkable ?
                               curVoxelY + walkableClimbVoxels :
                               curVoxelY + maxUnwalkableStepUpVoxels;

            if (span.smax >= minSpanY &&
                span.smax <= maxSpanY)
            {
                var ceiling = span.next != 0 ?
                                  pool.Span(span.next).smin :
                                  RcRecast.RC_SPAN_MAX_HEIGHT;

                if (ceiling - Math.Max(curVoxelY, span.smax) >= clearanceVoxels)
                {
                    var delta = Math.Abs(span.smax - curVoxelY);

                    if (delta < bestDelta)
                    {
                        bestDelta       = delta;
                        floorVoxelY     = span.smax;
                        floorIsWalkable = isWalkable;
                        found           = true;
                    }
                }
            }

            spanIdx = span.next;
        }

        return found;
    }

    private static bool TryFindCrossedSolidSurface
    (
        RcHeightfield shf,
        int           cx,
        int           cz,
        float         bminY,
        float         ch,
        float         upperY,
        float         lowerY,
        out float     hitY
    )
    {
        hitY = 0f;
        var found   = false;
        var spanIdx = shf.spans[cx + (cz * shf.width)];
        var pool    = shf.spanPool;

        while (spanIdx != 0)
        {
            ref readonly var span = ref pool.Span(spanIdx);
            var              topY = bminY + (span.smax * ch);

            if (topY > upperY)
                break;

            if (topY >= lowerY)
            {
                hitY  = topY;
                found = true;
            }

            spanIdx = span.next;
        }

        return found;
    }

    private static bool HasWalkableNearY
    (
        RcCompactHeightfield chf,
        int                  cx,
        int                  cz,
        float                targetY,
        float                maxDy,
        int                  clearanceVoxels
    )
    {
        if (cx < 0 || cx >= chf.width ||
            cz < 0 || cz >= chf.height)
            return false;

        ref readonly var cell = ref chf.cells[(cz * chf.width) + cx];

        for (int i = cell.index, end = cell.index + cell.count; i < end; ++i)
        {
            if (chf.areas[i] is not ((int)NavmeshArea.Ground or (int)NavmeshArea.Water))
                continue;

            ref readonly var span = ref chf.spans[i];

            if (span.h < clearanceVoxels)
                continue;

            var y = chf.bmin.Y + (span.y * chf.ch);

            if (MathF.Abs(y - targetY) <= maxDy)
                return true;
        }

        return false;
    }

    private static bool HasWalkableNearYWithCellFallback
    (
        RcCompactHeightfield chf,
        int                  cx,
        int                  cz,
        float                dirX,
        float                dirZ,
        float                targetY,
        float                maxDy,
        int                  clearanceVoxels
    )
    {
        if (HasWalkableNearY(chf, cx, cz, targetY, maxDy, clearanceVoxels))
            return true;

        // Allow ±1-cell neighbor lookup along landing direction when discrete frame touchdown hits the solid
        // top surface within 1 cell of the eroded chf strip (e.g. a 1.6m-wide balustrade eroded to 1 walkable cell).
        var stepX = (int)MathF.Round(dirX);
        var stepZ = (int)MathF.Round(dirZ);
        return (stepX != 0 || stepZ != 0) &&
               (HasWalkableNearY(chf, cx + stepX, cz + stepZ, targetY, maxDy, clearanceVoxels) ||
                HasWalkableNearY(chf, cx - stepX, cz - stepZ, targetY, maxDy, clearanceVoxels));
    }

    private static bool HasLateralOpenGap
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
            var lx = (int)MathF.Floor(((wx + (tanX * cs * lat)) - shf.bmin.X) * invCs);
            var lz = (int)MathF.Floor(((wz + (tanZ * cs * lat)) - shf.bmin.Z) * invCs);

            if (lx < 0 || lx >= shf.width ||
                lz < 0 || lz >= shf.height)
                return false;

            if (!HasOpenVerticalGap(shf, lx, lz, minY, maxY))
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
            ref readonly var span   = ref pool.Span(spanIdx);
            var              gapBot = span.smax;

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
}

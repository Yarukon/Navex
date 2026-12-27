namespace Navex.Core.World;

public static class WorldCharacterPhysics
{
    public const float MOVE_SPEED = 6f;

    public const float SWIM_SURFACE_MOVE_SPEED = 3.6f;

    public const float WALK_MOVE_SPEED = 2.4f;

    public const float GROUND_ACCELERATION = 30f;

    public const float MOUNT_ACCELERATION = 24f;

    public const float WALK_ACCELERATION = 12f;

    public const float JUMP_WINDUP_SECONDS = 0.0664f;

    // Verified from ffxiv_dx11_7_59.exe (sub_141802700 @ 0x14180289B / sub_141815100):
    // horizontal displacement clamps dt to 0.083s while velocity acceleration uses full dt.
    public const float MAX_HORIZONTAL_MOVE_STEP_SECONDS = 0.083f;

    public const float DEFAULT_FRAME_DELTA_SECONDS = 1f / 60f;

    public const float GRAVITY = 30f;

    public const float JUMP_SPEED = 10.4f;

    public const float JUMP_HEIGHT = JUMP_SPEED * JUMP_SPEED / (2f * GRAVITY);

    // Verified from ffxiv_dx11_7_59.exe (sub_14183B570 @ 0x14183B7D2 / 0x1422DB840):
    // ground height exceeding takeoffY + 1.801m triggers a horizontal block during jumps.
    public const float CLIENT_MAX_JUMP_LANDING_HEIGHT = 1.801f;

    public const float TERMINAL_FALL_SPEED = 25f;

    public const float COLLISION_SPHERE_RADIUS = 0.5f;

    public const float COLLISION_SPHERE_CENTER_Y = 1.01f;

    public const float CHARACTER_HEIGHT = COLLISION_SPHERE_CENTER_Y + COLLISION_SPHERE_RADIUS;

    public const float MAX_CLIMB_HEIGHT = 0.51f;

    public const float MAX_SAFE_JUMP_HEIGHT = 1.60f;

    public const float MAX_WALKABLE_SLOPE_DEG = 55.1f;

    public const float FLIGHT_MIN_AIR_CLEARANCE = 0.35f;

    public const float FLIGHT_NORMAL_AIR_CLEARANCE = JUMP_HEIGHT - 0.05f;

    public const float FLIGHT_CAPSULE_RADIUS = 0.60f;

    public const float FLIGHT_GROUND_CLEARANCE = 0.80f;

    public const float FLIGHT_HEAD_CLEARANCE = 1.55f;

    public const float FLIGHT_SWIM_DEPTH = 0.50f;

    public const float FLIGHT_CAPSULE_BOTTOM_CENTER_Y = -FLIGHT_GROUND_CLEARANCE + FLIGHT_CAPSULE_RADIUS;

    public const float FLIGHT_CAPSULE_TOP_CENTER_Y = FLIGHT_HEAD_CLEARANCE - FLIGHT_CAPSULE_RADIUS;

    public const float FLIGHT_CAPSULE_MID_CENTER_Y = (FLIGHT_CAPSULE_BOTTOM_CENTER_Y + FLIGHT_CAPSULE_TOP_CENTER_Y) * 0.5f;

    public const float FLIGHT_CAPSULE_HALF_SEGMENT_Y = (FLIGHT_CAPSULE_TOP_CENTER_Y - FLIGHT_CAPSULE_BOTTOM_CENTER_Y) * 0.5f;

    public static float EvaluateJumpHeight
    (
        float elapsedTime
    ) =>
        (JUMP_SPEED * elapsedTime) - (0.5f * GRAVITY * elapsedTime * elapsedTime);

    public static bool TryComputeJumpClearanceTimeWindow
    (
        float     deltaY,
        out float minTime,
        out float maxTime
    )
    {
        minTime = 0f;
        maxTime = 0f;

        if (deltaY <= 0f)
            return false;

        var discriminant = (JUMP_SPEED * JUMP_SPEED) - (2f * GRAVITY * deltaY);

        if (discriminant < 0f)
            return false;

        var sqrtDiscriminant = MathF.Sqrt(discriminant);
        minTime = (JUMP_SPEED - sqrtDiscriminant) / GRAVITY;
        maxTime = (JUMP_SPEED + sqrtDiscriminant) / GRAVITY;
        return maxTime > minTime;
    }

    public static bool TryComputeJumpLandingTimeWindow
    (
        float     deltaY,
        out float riseTime,
        out float fallTime
    )
    {
        riseTime = 0f;
        fallTime = 0f;

        if (deltaY > 0f)
            return TryComputeJumpClearanceTimeWindow(deltaY, out riseTime, out fallTime);

        var discriminant = (JUMP_SPEED * JUMP_SPEED) - (2f * GRAVITY * deltaY);

        if (discriminant < 0f)
            return false;

        riseTime = 0f;
        fallTime = (JUMP_SPEED + MathF.Sqrt(discriminant)) / GRAVITY;
        return fallTime > 0f;
    }

    /// <summary>
    ///     Computes the discrete frame-stepped airborne rise and touchdown times matching ffxiv_dx11_7_59.exe
    ///     (sub_141804BB0 -&gt; sub_141802A10 -&gt; sub_141837B00):
    ///     windup transitions on the first tick reaching <see cref="JUMP_WINDUP_SECONDS" />, the apex-crossing tick snaps
    ///     foot height to <see cref="JUMP_HEIGHT" /> with zero vertical velocity, and ground touchdown occurs on the first
    ///     descending tick where foot height drops to or below <paramref name="deltaY" />.
    /// </summary>
    public static bool TryComputeDiscreteJumpLandingTimeWindow
    (
        float     deltaY,
        float     frameDeltaSeconds,
        out float riseTime,
        out float fallTime
    )
    {
        riseTime = 0f;
        fallTime = 0f;

        if (deltaY > CLIENT_MAX_JUMP_LANDING_HEIGHT)
            return false;

        var dt          = Math.Clamp(frameDeltaSeconds, 1f / 240f, 0.25f);
        var moveDt      = MathF.Min(dt, MAX_HORIZONTAL_MOVE_STEP_SECONDS);
        var windupTicks = Math.Max(1, (int)MathF.Ceiling(JUMP_WINDUP_SECONDS / dt));
        var t0          = MathF.Max(0f, (windupTicks * dt) - JUMP_WINDUP_SECONDS);

        var       prevY   = 0f;
        var       vyPrev  = JUMP_SPEED;
        var       hasRise = deltaY <= 0f;
        const int MAX_AIR_TICKS = 600;

        for (var k = 0; k < MAX_AIR_TICKS; ++k)
        {
            var t           = t0 + (k * dt);
            var vyNew       = MathF.Max(-TERMINAL_FALL_SPEED, JUMP_SPEED - (GRAVITY * t));
            var crossedApex = (vyNew * vyPrev) < 0f;

            float y;
            float vyCurr;

            if (crossedApex)
            {
                y      = JUMP_HEIGHT;
                vyCurr = 0f;
            }
            else
            {
                y = (JUMP_SPEED * t) - (0.5f * GRAVITY * t * t);

                if (vyNew <= -TERMINAL_FALL_SPEED)
                {
                    var maxStepDrop = -TERMINAL_FALL_SPEED * moveDt;
                    var rawDy       = y - prevY;

                    if (MathF.Abs(rawDy) > MathF.Abs(maxStepDrop))
                        y = prevY + maxStepDrop;
                }

                vyCurr = vyNew;
            }

            if (!hasRise && y >= deltaY)
            {
                hasRise  = true;
                riseTime = t;
            }

            var dy = y - prevY;

            if (k > 0 && hasRise && dy <= 0f && y <= deltaY)
            {
                fallTime = t;
                return fallTime > 0f;
            }

            prevY  = y;
            vyPrev = vyCurr;
        }

        return false;
    }

    public static bool TryComputeJumpTakeoffDistanceWindow
    (
        float     deltaY,
        float     horizontalSpeed,
        out float minDistance,
        out float maxDistance
    )
    {
        minDistance = 0f;
        maxDistance = 0f;

        if (horizontalSpeed <= 0.1f ||
            !TryComputeJumpClearanceTimeWindow(deltaY, out var minTime, out var maxTime))
            return false;

        minDistance = (horizontalSpeed * minTime) + COLLISION_SPHERE_RADIUS;
        maxDistance = horizontalSpeed * maxTime;
        return maxDistance > minDistance;
    }

    public static float ComputeJumpTakeoffLatency
    (
        float frameDeltaSeconds = DEFAULT_FRAME_DELTA_SECONDS
    )
    {
        var dt = Math.Clamp(frameDeltaSeconds, 1f / 240f, 0.10f);
        return JUMP_WINDUP_SECONDS + (1.5f * dt);
    }

    public static float ComputeGroundAccelerationDistance
    (
        float targetSpeed,
        float acceleration
    ) =>
        targetSpeed <= 0f || acceleration <= 0f ?
            0f :
            (targetSpeed * targetSpeed) / (2f * acceleration);

    public static float EstimateStandingJumpLiftoffSpeed
    (
        float initialSpeed,
        float acceleration,
        float frameDeltaSeconds = DEFAULT_FRAME_DELTA_SECONDS
    )
    {
        var dt         = Math.Clamp(frameDeltaSeconds, 1f / 240f, 0.10f);
        var windupTime = MathF.Ceiling(JUMP_WINDUP_SECONDS / dt) * dt;
        return MathF.Max(0f, initialSpeed) + (MathF.Max(0f, acceleration) * windupTime);
    }

    public static float ComputeControlledJumpTriggerSpeed
    (
        float desiredLiftoffSpeed,
        float acceleration,
        float frameDeltaSeconds = DEFAULT_FRAME_DELTA_SECONDS
    )
    {
        var windupGain = EstimateStandingJumpLiftoffSpeed(0f, acceleration, frameDeltaSeconds);
        return MathF.Max(0f, desiredLiftoffSpeed - windupGain);
    }
}

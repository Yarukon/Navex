using System.Numerics;
using Dalamud.Game.Config;
using Dalamud.Hooking;
using Dalamud.Plugin.Services;
using Dalamud.Utility.Signatures;
using FFXIVClientStructs.FFXIV.Client.Game.Control;
using FFXIVClientStructs.FFXIV.Client.Game.Object;
using Navex.Core.Extensions;
using Navex.Core.Geometry;

namespace Navex.Game;

public sealed unsafe class MovementInputHook : IDisposable
{
    private const float FULL_TURN_INPUT_ANGLE = MathF.PI / 4;

    private const float NATIVE_VERTICAL_INPUT = MathF.PI * 0.25f;

    private const float MAX_FLIGHT_PITCH = 1.52f;

    private const float PURE_VERTICAL_HORIZ_SQ = 0.01f;

    private const int IS_CAMERA_ORIENTATION_ACTIVE_OFFSET = 0x3F;

    private const int TARGET_SYSTEM_LOCK_FLAGS_OFFSET = 0x134;

    // Verified from ffxiv_dx11_7_59.exe (sub_1418276B0 / sub_14182A890):
    // hold-to-walk flag on PlayerMoveControllerWalk (next to WALK_ANALOG_MODE_OFFSET = 0x124).
    private const int HOLD_WALK_FLAG_OFFSET = 0x12A;

    private delegate bool RMIWalkIsInputEnabled
    (
        void* self
    );

    private delegate void RMIWalkDelegate
    (
        void*  self,
        float* sumLeft,
        float* sumForward,
        float* sumTurnLeft,
        byte*  haveBackwardOrStrafe,
        byte*  a6,
        byte   bAdditiveUnk
    );

    private delegate void RMIFlyDelegate
    (
        void*                         self,
        PlayerMoveControllerFlyInput* result
    );

    private readonly IGameConfig        gameConfig;
    private readonly IObjectTable       objectTable;
    private readonly GameWorldState     worldState;
    private readonly GameControlService gameControl;

    [Signature("E8 ?? ?? ?? ?? 84 C0 75 10 38 43 3C")]
    private readonly RMIWalkIsInputEnabled rmiWalkIsInputEnabled1 = null!;

    [Signature("E8 ?? ?? ?? ?? 84 C0 75 03 88 47 3F")]
    private readonly RMIWalkIsInputEnabled rmiWalkIsInputEnabled2 = null!;

    [Signature("E8 ?? ?? ?? ?? 80 7B 3E 00 48 8D 3D", DetourName = nameof(RMIWalkDetour))]
    private readonly Hook<RMIWalkDelegate> rmiWalkHook = null!;

    [Signature("E8 ?? ?? ?? ?? 0F B6 0D ?? ?? ?? ?? B8", DetourName = nameof(RMIFlyDetour))]
    private readonly Hook<RMIFlyDelegate> rmiFlyHook = null!;

    private bool legacyMode;

    public bool Enabled
    {
        get => rmiWalkHook.IsEnabled;
        set
        {
            if (value == rmiWalkHook.IsEnabled)
                return;

            if (value)
            {
                rmiWalkHook.Enable();
                rmiFlyHook.Enable();
            }
            else
            {
                ForceWalk          = false;
                UserInput          = false;
                NativeInputAllowed = true;
                rmiWalkHook.Disable();
                rmiFlyHook.Disable();
            }
        }
    }

    public bool    IgnoreUserInput      { get; set; }
    public bool    AllowVerticalControl { get; set; } = true;
    public bool    EnableFacingAlign    { get; set; }
    public bool    ForceWalk            { get; set; }
    public Vector3 DesiredPosition      { get; set; }
    public Angle   DesiredFacing        { get; set; }
    public float   Precision            { get; set; } = 0.01f;
    public float   FacingPrecisionRad   { get; set; } = 1.Degrees().Rad;
    public bool    UserInput            { get; private set; }
    public bool    NativeInputAllowed   { get; private set; } = true;

    public MovementInputHook
    (
        IGameInteropProvider gameInteropProvider,
        IGameConfig          gameConfig,
        IObjectTable         objectTable,
        GameWorldState       worldState,
        GameControlService   gameControl
    )
    {
        this.gameConfig  = gameConfig;
        this.objectTable = objectTable;
        this.worldState  = worldState;
        this.gameControl = gameControl;

        gameInteropProvider.InitializeFromAttributes(this);
        this.gameConfig.UiControlChanged += OnConfigChanged;
        UpdateLegacyMode();
    }

    public void Dispose()
    {
        gameConfig.UiControlChanged -= OnConfigChanged;
        rmiWalkHook.Dispose();
        rmiFlyHook.Dispose();
    }

    private void RMIWalkDetour
    (
        void*  self,
        float* sumLeft,
        float* sumForward,
        float* sumTurnLeft,
        byte*  haveBackwardOrStrafe,
        byte*  a6,
        byte   bAdditiveUnk
    )
    {
        rmiWalkHook.Original(self, sumLeft, sumForward, sumTurnLeft, haveBackwardOrStrafe, a6, bAdditiveUnk);

        var movementAllowed = bAdditiveUnk == 0            &&
                              rmiWalkIsInputEnabled1(self) &&
                              rmiWalkIsInputEnabled2(self);
        NativeInputAllowed = movementAllowed;

        var autoControl = gameControl.IsAutoControlActive();
        UserInput = !autoControl &&
                    (*sumLeft     != 0f ||
                     *sumForward  != 0f ||
                     *sumTurnLeft != 0f);

        var snapAnglePending = *((byte*)self + GameControlService.WALK_SNAP_ANGLE_FLAG_OFFSET) != 0;

        if (movementAllowed &&
            (IgnoreUserInput || !UserInput))
        {
            // Keep camera-orientation mode from overriding walk+0x2C right after RMIWalk returns.
            if (snapAnglePending)
                *((byte*)self + IS_CAMERA_ORIENTATION_ACTIVE_OFFSET) = 0;

            if (DirectionToDestination(self) is { } relDir)
            {
                var dir = relDir.ToDirection();
                *sumLeft              = dir.X;
                *sumForward           = dir.Y;
                *haveBackwardOrStrafe = 0;

                if (ForceWalk)
                    *((byte*)self + HOLD_WALK_FLAG_OFFSET) = 1;
            }
        }

        if (movementAllowed   &&
            !snapAnglePending &&
            (IgnoreUserInput ||
             *sumTurnLeft == 0f) &&
            ResolveFacingTurnInput() is { } turnInput)
            *sumTurnLeft = turnInput;
    }

    private void RMIFlyDetour
    (
        void*                         self,
        PlayerMoveControllerFlyInput* result
    )
    {
        rmiFlyHook.Original(self, result);

        var movementAllowed = gameControl.CanPlayerMove();
        NativeInputAllowed = movementAllowed;

        var autoControl = gameControl.IsAutoControlActive();
        UserInput = !autoControl &&
                    (result->Forward != 0f ||
                     result->Left    != 0f ||
                     result->Up      != 0f ||
                     result->Turn    != 0f);

        if (movementAllowed                 &&
            (IgnoreUserInput || !UserInput) &&
            TryComputeFlightDirection(out var localDir))
            WriteFlightInput(result, localDir);

        if (movementAllowed &&
            (IgnoreUserInput ||
             result->Turn == 0f) &&
            ResolveFacingTurnInput() is { } turnInput)
            result->Turn = turnInput;
    }

    private Angle? DirectionToDestination
    (
        void* walkController
    )
    {
        var player = objectTable.LocalPlayer;

        if (player == null)
            return null;

        var currentPos = worldState.ReferencePosition;
        var dx         = DesiredPosition.X - currentPos.X;
        var dz         = DesiredPosition.Z - currentPos.Z;

        if ((dx * dx) + (dz * dz) <= Precision * Precision)
            return null;

        var dirH   = Angle.FromDirectionXZ(new(dx, 0f, dz));
        var refDir = ResolveWalkReferenceDirection(walkController, currentPos, player.Rotation);
        return dirH - refDir;
    }

    private Angle ResolveWalkReferenceDirection
    (
        void*   walkController,
        Vector3 currentPos,
        float   playerRotation
    )
    {
        if (TryGetLockedTargetPosition(out var lockedTargetPos))
            return Angle.FromDirectionXZ(lockedTargetPos - currentPos);

        var cameraManager = CameraManager.Instance();
        var activeCamera = cameraManager != null ?
                               (CameraEx*)cameraManager->GetActiveCamera() :
                               null;

        var isCameraOrientationActive = *(byte*)((nint)walkController + IS_CAMERA_ORIENTATION_ACTIVE_OFFSET) != 0;

        if (activeCamera != null &&
            (isCameraOrientationActive ||
             (legacyMode &&
              activeCamera->Mode != 0)))
            return activeCamera->DirH.Radians() + 180.Degrees();

        return playerRotation.Radians();
    }

    private static bool TryGetLockedTargetPosition
    (
        out Vector3 targetPosition
    )
    {
        targetPosition = default;

        var targetSystem = TargetSystem.Instance();

        if (targetSystem == null)
            return false;

        var         lockFlags = *(byte*)((nint)targetSystem + TARGET_SYSTEM_LOCK_FLAGS_OFFSET);
        GameObject* lockedObj = null;

        if (targetSystem->SoftTarget != null)
        {
            if ((lockFlags & 0x80) != 0)
                lockedObj = targetSystem->SoftTarget;
        }
        else if (targetSystem->Target != null &&
                 (lockFlags & 0x40)   != 0)
            lockedObj = targetSystem->Target;

        if (lockedObj == null)
            return false;

        targetPosition = lockedObj->Position;
        return true;
    }

    private bool TryComputeFlightDirection
    (
        out Vector3 localDir
    )
    {
        localDir = default;

        var player = objectTable.LocalPlayer;

        if (player == null)
            return false;

        var dist = DesiredPosition - worldState.ReferencePosition;

        if (!AllowVerticalControl)
            dist.Y = 0f;

        var distSq = dist.LengthSquared();

        if (distSq <= Precision * Precision)
            return false;

        var invLen = 1f     / MathF.Sqrt(distSq);
        var worldX = dist.X * invLen;
        var worldY = dist.Y * invLen;
        var worldZ = dist.Z * invLen;

        var (sinYaw, cosYaw) = MathF.SinCos(player.Rotation);
        var localX = (worldX * cosYaw) - (worldZ * sinYaw);
        var localZ = (worldX * sinYaw) + (worldZ * cosYaw);

        localDir = new(localX, worldY, localZ);
        return true;
    }

    private static void WriteFlightInput
    (
        PlayerMoveControllerFlyInput* result,
        Vector3                       localDir
    )
    {
        result->DirMode              = 0;
        result->HaveBackwardOrStrafe = 0;
        result->Turn                 = 0f;

        var horizSq = (localDir.X * localDir.X) + (localDir.Z * localDir.Z);

        if (horizSq < PURE_VERTICAL_HORIZ_SQ)
        {
            result->Forward       = 0f;
            result->Left          = 0f;
            result->Up            = localDir.Y >= 0f ?
                                        NATIVE_VERTICAL_INPUT :
                                        -NATIVE_VERTICAL_INPUT;
            result->PitchOverride = 0f;
            return;
        }

        var yzLen = MathF.Sqrt((localDir.Y * localDir.Y) + (localDir.Z * localDir.Z));

        if (yzLen <= 1e-5f)
        {
            result->Forward = 0f;
            result->Left = localDir.X >= 0f ?
                               1f :
                               -1f;
            result->Up            = 0f;
            result->PitchOverride = 1e-5f;
            return;
        }

        var forward = localDir.Z >= 0f ?
                          yzLen :
                          -yzLen;
        var pitch = forward > 0f ?
                        MathF.Atan2(-localDir.Y, localDir.Z) :
                        MathF.Atan2(localDir.Y,  -localDir.Z);

        pitch = Math.Clamp(pitch, -MAX_FLIGHT_PITCH, MAX_FLIGHT_PITCH);

        if (MathF.Abs(pitch) < 1e-5f)
            pitch = 1e-5f;

        result->Forward       = forward;
        result->Left          = localDir.X;
        result->Up            = 0f;
        result->PitchOverride = pitch;
    }

    private float? ResolveFacingTurnInput()
    {
        if (!EnableFacingAlign)
            return null;

        var player = objectTable.LocalPlayer;
        if (player == null)
            return null;

        var delta = (DesiredFacing - player.Rotation.Radians()).Normalized().Rad;
        if (MathF.Abs(delta) <= FacingPrecisionRad)
            return 0;

        return Math.Clamp(delta / FULL_TURN_INPUT_ANGLE, -1f, 1f);
    }

    private void OnConfigChanged
    (
        object?           sender,
        ConfigChangeEvent evt
    ) =>
        UpdateLegacyMode();

    private void UpdateLegacyMode() =>
        legacyMode = gameConfig.UiControl.TryGetUInt("MoveMode", out var mode) &&
                     mode == 1;
}

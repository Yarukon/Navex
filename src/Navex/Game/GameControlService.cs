using Dalamud.Game.ClientState.Conditions;
using Dalamud.Plugin.Services;
using Dalamud.Utility.Signatures;
using FFXIVClientStructs.FFXIV.Client.Game;
using FFXIVClientStructs.FFXIV.Client.Game.Control;
using FFXIVClientStructs.FFXIV.Client.Game.UI;
using FFXIVClientStructs.FFXIV.Client.UI;
using Navex.Core.Geometry;
using Navex.Core.World;

namespace Navex.Game;

public sealed unsafe class GameControlService
{
    private const int PLAYER_CONTROLLER_OFFSET = 0x70B0;

    private const int MOVE_CONTROLLER_WALK_OFFSET = 0x10;

    private const int WALK_SNAP_ANGLE_RAD_OFFSET = 0x2C;

    private const int WALK_CURRENT_SPEED_OFFSET = 0x44;

    private const int WALK_MOVE_CONTROL_ROW_OFFSET = 0x50;

    private const int WALK_BASE_MOVE_SPEED_OFFSET = 0x58;

    public const int WALK_SNAP_ANGLE_FLAG_OFFSET = 0x123;

    private const int WALK_ANALOG_MODE_OFFSET = 0x124;

    private const int PLAYER_CONTROLLER_FLY_ACTIVE_OFFSET = 0x1B6;

    private const int CONTROL_MODE_OFFSET = 0x585;

    private const int IS_WALKING_OFFSET = 0x587;

    private const int MOVE_CONTROLLER_OFFSET = 0x1F0;

    private const int JUMP_STATE_OFFSET = 0xD0;

    private const int MOVEMENT_STATE_OFFSET = 0x410;

    private const uint DIVE_UNLOCK_LINK_ID = 340;

    private delegate byte TryStartFlightDelegate();

    private delegate byte TryStartDiveDelegate
    (
        nint playerController
    );

    private delegate byte TrySurfaceDelegate
    (
        nint playerController
    );

    private delegate void CancelAutoControlDelegate
    (
        nint playerController
    );

    private delegate byte CanPlayerMoveDelegate
    (
        nint playerController
    );

    private delegate byte IsControlMovementBlockedDelegate
    (
        nint control
    );

    private delegate float GetTargetMoveSpeedDelegate
    (
        nint moveControllerWalk,
        byte isWalking,
        int  moveDirection
    );

    [Signature("48 83 EC ?? E8 ?? ?? ?? ?? 85 C0 74 ?? 32 C0")]
    private readonly TryStartFlightDelegate tryStartFlight = null!;

    [Signature("48 89 5C 24 ?? 57 48 81 EC ?? ?? ?? ?? 48 8B 05 ?? ?? ?? ?? 48 33 C4 48 89 84 24 ?? ?? ?? ?? 48 8B 1D ?? ?? ?? ?? 48 8D 54 24")]
    private readonly TryStartDiveDelegate tryStartDive = null!;

    [Signature("48 89 5C 24 ?? 48 89 7C 24 ?? 4C 89 74 24 ?? 55 48 8D AC 24")]
    private readonly TrySurfaceDelegate trySurface = null!;

    [Signature("48 89 5C 24 ?? 57 48 83 EC ?? 48 8B D9 BF ?? ?? ?? ?? 0F B6 89")]
    private readonly CancelAutoControlDelegate cancelAutoControl = null!;

    [Signature
    (
        "48 83 EC ?? 83 B9 ?? ?? ?? ?? ?? 76 ?? 32 C0 48 83 C4 ?? C3 48 8D 0D ?? ?? ?? ?? E8 ?? ?? ?? ?? 84 C0 74 ?? F6 05 ?? ?? ?? ?? ?? 48 89 5C 24 ?? 74 ?? 48 8D 0D ?? ?? ?? ?? E8 ?? ?? ?? ?? 84 C0 74 ?? B0 ?? EB ?? 32 C0 F6 D8 48 8D 0D ?? ?? ?? ?? 1B DB 45 33 C9 83 E3 ?? 44 8B C3 41 8D 51 ?? E8 ?? ?? ?? ?? 84 C0 74 ?? 45 33 C9 48 8D 0D ?? ?? ?? ?? 44 8B C3 41 8D 51 ?? E8 ?? ?? ?? ?? 84 C0 74 ?? 48 8B 5C 24 ?? B0 ?? 48 83 C4 ?? C3 48 8B 5C 24 ?? 32 C0 48 83 C4 ?? C3 CC CC CC CC CC CC CC CC CC CC CC CC CC CC CC CC CC CC CC CC CC E9 ?? ?? ?? ?? CC CC CC CC CC CC CC CC CC CC CC 48 83 EC"
    )]
    private readonly CanPlayerMoveDelegate canPlayerMove = null!;

    [Signature("40 53 48 83 EC ?? 48 8B D9 48 8D 0D ?? ?? ?? ?? E8 ?? ?? ?? ?? 84 C0 75 ?? E8")]
    private readonly IsControlMovementBlockedDelegate isControlMovementBlocked = null!;

    [Signature("48 83 EC ?? 80 B9 ?? ?? ?? ?? 00 0F 84 ?? ?? ?? ?? 48 63 15 ?? ?? ?? ?? F3 0F 10 15", Fallibility = Fallibility.Fallible)]
    private readonly GetTargetMoveSpeedDelegate? getTargetMoveSpeed = null;

    private readonly ICondition condition;

    public GameControlService
    (
        IGameInteropProvider gameInteropProvider,
        ICondition           condition
    )
    {
        this.condition = condition;
        gameInteropProvider.InitializeFromAttributes(this);
    }

    public void ResetAFKTime()
    {
        var uiModule = UIModule.Instance();

        if (uiModule == null)
            return;

        var module = uiModule->GetInputTimerModule();

        if (module == null)
            return;

        module->AfkTimer          = 0;
        module->ContentInputTimer = 0;
        module->InputTimer        = 0;
    }

    public static Control.FlightAllowedStatus GetFlightAllowedStatus() =>
        Control.GetFlightAllowedStatus();

    public bool IsFlightZoneAllowed()
    {
        var status = GetFlightAllowedStatus();

        if (status == Control.FlightAllowedStatus.CanFly)
            return true;

        if (status != Control.FlightAllowedStatus.NotMounted)
            return false;

        var uiState = UIState.Instance();

        if (uiState == null                ||
            !uiState->PlayerState.IsLoaded ||
            !uiState->PlayerState.CanFly)
            return false;

        var territoryInfo = TerritoryInfo.Instance();
        return territoryInfo == null ||
               (!territoryInfo->FlyingDisabled             &&
                !territoryInfo->MountsAndOrnamentsDisabled &&
                !territoryInfo->LalafellOnly);
    }

    public bool TryStartFlight() =>
        tryStartFlight() != 0;

    public bool IsDiveUnlocked()
    {
        var uiState = UIState.Instance();
        return uiState != null               &&
               uiState->PlayerState.IsLoaded &&
               uiState->IsUnlockLinkUnlocked(DIVE_UNLOCK_LINK_ID);
    }

    public bool TryStartDive()
    {
        var control = Control.Instance();

        if (control == null)
            return false;

        return tryStartDive((nint)control + PLAYER_CONTROLLER_OFFSET) != 0;
    }

    public bool TrySurface()
    {
        var control = Control.Instance();

        if (control == null)
            return false;

        return trySurface((nint)control + PLAYER_CONTROLLER_OFFSET) != 0;
    }

    public bool IsAutoControlActive()
    {
        var control = Control.Instance();

        if (control == null)
            return false;

        var controlMode = *(byte*)((nint)control + PLAYER_CONTROLLER_OFFSET + CONTROL_MODE_OFFSET);
        return controlMode != 0;
    }

    public void CancelAutoControl()
    {
        var control = Control.Instance();

        if (control == null)
            return;

        var playerController = (nint)control + PLAYER_CONTROLLER_OFFSET;

        if (*(byte*)(playerController + CONTROL_MODE_OFFSET) == 0)
            return;

        cancelAutoControl(playerController);
    }

    public bool CanPlayerMove()
    {
        var control = Control.Instance();

        if (control == null)
            return false;

        var controlPtr = (nint)control;
        return isControlMovementBlocked(controlPtr)                 == 0 &&
               canPlayerMove(controlPtr + PLAYER_CONTROLLER_OFFSET) != 0;
    }

    public PlayerMovementState GetMovementState()
    {
        var localPlayer = Control.GetLocalPlayer();

        if (localPlayer == null)
            return PlayerMovementState.Ground;

        return (PlayerMovementState)(*(byte*)((nint)localPlayer + MOVE_CONTROLLER_OFFSET + MOVEMENT_STATE_OFFSET));
    }

    public bool IsFlying() =>
        condition[ConditionFlag.InFlight] ||
        GetMovementState() == PlayerMovementState.Flying;

    public bool IsDiving() =>
        condition[ConditionFlag.Diving] ||
        GetMovementState() == PlayerMovementState.Diving;

    public bool IsSwimming() =>
        GetMovementState() == PlayerMovementState.Swimming;

    public int GetJumpState()
    {
        var localPlayer = Control.GetLocalPlayer();

        if (localPlayer == null)
            return 0;

        return *(int*)((nint)localPlayer + MOVE_CONTROLLER_OFFSET + JUMP_STATE_OFFSET);
    }

    public bool IsJumping() =>
        GetJumpState() != 0;

    public bool IsMidAirJump() =>
        GetJumpState() is >= 2 and <= 4;

    public bool CanJump()
    {
        var actionManager = ActionManager.Instance();
        return actionManager                                               != null &&
               actionManager->GetActionStatus(ActionType.GeneralAction, 2) == 0;
    }

    public float GetCurrentMoveSpeed()
    {
        var control = Control.Instance();

        if (control == null)
            return 0f;

        var speed = *(float*)((nint)control + PLAYER_CONTROLLER_OFFSET + MOVE_CONTROLLER_WALK_OFFSET + WALK_CURRENT_SPEED_OFFSET);
        return float.IsFinite(speed) &&
               speed > 0f ?
                   speed :
                   0f;
    }

    public float GetBaseMoveSpeed()
    {
        var control = Control.Instance();

        if (control == null)
            return WorldCharacterPhysics.MOVE_SPEED;

        var speed = *(float*)((nint)control + PLAYER_CONTROLLER_OFFSET + MOVE_CONTROLLER_WALK_OFFSET + WALK_BASE_MOVE_SPEED_OFFSET);
        return float.IsFinite(speed) &&
               speed > 0.5f ?
                   speed :
                   WorldCharacterPhysics.MOVE_SPEED;
    }

    public bool IsWalking()
    {
        var control = Control.Instance();
        return control != null &&
               *(byte*)((nint)control + PLAYER_CONTROLLER_OFFSET + IS_WALKING_OFFSET) != 0;
    }

    public float GetEffectiveMaxMoveSpeed()
    {
        var control = Control.Instance();

        if (control != null &&
            getTargetMoveSpeed != null)
        {
            var walkPtr = (nint)control + PLAYER_CONTROLLER_OFFSET + MOVE_CONTROLLER_WALK_OFFSET;

            if (*(byte*)(walkPtr + WALK_ANALOG_MODE_OFFSET) == 0)
            {
                var speed = getTargetMoveSpeed(walkPtr, IsWalking() ? (byte)1 : (byte)0, 1);

                if (float.IsFinite(speed) &&
                    speed >= 0.5f         &&
                    speed <= 30f)
                    return speed;
            }
        }

        return GetBaseMoveSpeed();
    }

    public float GetGroundAcceleration()
    {
        var control = Control.Instance();

        if (control != null)
        {
            var walkPtr = (nint)control + PLAYER_CONTROLLER_OFFSET + MOVE_CONTROLLER_WALK_OFFSET;
            var rowPtr  = *(nint*)(walkPtr + WALK_MOVE_CONTROL_ROW_OFFSET);

            if (rowPtr != 0)
            {
                var accel = *(float*)(rowPtr + (IsWalking() ? 4 : 0));

                if (float.IsFinite(accel) &&
                    accel >= 2f           &&
                    accel <= 100f)
                    return accel;
            }
        }

        return condition[ConditionFlag.Mounted] ?
                   WorldCharacterPhysics.MOUNT_ACCELERATION :
                   (IsWalking() ?
                        WorldCharacterPhysics.WALK_ACCELERATION :
                        WorldCharacterPhysics.GROUND_ACCELERATION);
    }

    public bool TryRequestWalkSnapAngle
    (
        Angle desiredFacing,
        float minDeltaRad = 0.005f
    )
    {
        var control     = Control.Instance();
        var localPlayer = Control.GetLocalPlayer();

        if (control     == null ||
            localPlayer == null ||
            IsFlying()          ||
            IsDiving()          ||
            IsMidAirJump()      ||
            !CanPlayerMove())
            return false;

        var playerController = (nint)control + PLAYER_CONTROLLER_OFFSET;

        if (*(byte*)(playerController + PLAYER_CONTROLLER_FLY_ACTIVE_OFFSET) != 0 ||
            *(byte*)(playerController + CONTROL_MODE_OFFSET)                 != 0)
            return false;

        var normalized = desiredFacing.Normalized();

        if (!float.IsFinite(normalized.Rad))
            return false;

        var delta = (normalized - new Angle(localPlayer->Rotation)).Normalized().Rad;

        if (MathF.Abs(delta) <= MathF.Max(0.0015f, minDeltaRad))
            return true;

        var walkPtr = playerController + MOVE_CONTROLLER_WALK_OFFSET;
        *(float*)(walkPtr + WALK_SNAP_ANGLE_RAD_OFFSET) = normalized.Rad;
        *(byte*)(walkPtr + WALK_SNAP_ANGLE_FLAG_OFFSET) = 1;
        return true;
    }

    public void ClearWalkSnapAngle()
    {
        var control = Control.Instance();

        if (control == null)
            return;

        var walkPtr = (nint)control + PLAYER_CONTROLLER_OFFSET + MOVE_CONTROLLER_WALK_OFFSET;
        *(byte*)(walkPtr + WALK_SNAP_ANGLE_FLAG_OFFSET) = 0;
    }

    public void ExecuteJump()
    {
        var actionManager = ActionManager.Instance();

        if (actionManager == null)
            return;

        actionManager->UseAction(ActionType.GeneralAction, 2);
    }
}

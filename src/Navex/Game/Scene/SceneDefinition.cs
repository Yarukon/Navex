using System.Numerics;
using FFXIVClientStructs.FFXIV.Client.LayoutEngine;
using FFXIVClientStructs.FFXIV.Client.LayoutEngine.Group;
using FFXIVClientStructs.FFXIV.Client.LayoutEngine.Layer;
using Lumina.Excel.Sheets;
using Navex.Core.Build;
using Navex.Core.Build.Ground;
using LayoutPathInstance = Navex.UI.Debug.Layout.PathLayoutInstance;

namespace Navex.Game.Scene;

public class SceneDefinition
{
    public uint TerritoryID;
    public uint TerritoryIntendedUse;
    public uint TerritoryContentFinderConditionID;
    public uint ContentsFinderConditionID;
    public SortedSet<uint> FestivalLayers = [];
    public Dictionary<ushort, ushort> ActiveFestivals = new();
    public List<uint> ZoneSGs = [];
    public List<string> Terrains = [];
    public Dictionary<uint, (Transform transform, Vector3 bbMin, Vector3 bbMax)> AnalyticShapes = new(); // key = crc; used by bgparts
    public Dictionary<uint, string> MeshPaths = new(); // key = crc, value = pcb path; used by all colliders
    public List<(ulong key, Transform transform, uint crc, ulong matId, ulong matMask, bool analytic)> BgParts = [];
    public List<(ulong key, Transform transform, uint crc, ulong matId, ulong matMask, ColliderType type)> Colliders = [];
    public List<(ulong key, Transform transform)> ExitRanges = [];
    public List<LayoutClientPath> ClientPaths = [];
    public List<LayoutEventRange> EventRanges = [];
    public List<LayoutPopRange> PopRanges = [];

    public LayoutClientPathSceneData ToClientPathSceneData() =>
        new
        (
            TerritoryIntendedUse,
            ActiveFestivals,
            FestivalLayers,
            ClientPaths,
            EventRanges,
            PopRanges
        );

    public unsafe void FillFromActiveLayout
    (
        GameLayoutService layoutService,
        GameWorldState    worldState
    )
    {
        FillFromLayout(LayoutWorld.Instance()->GlobalLayout, layoutService, worldState);
        FillFromLayout(LayoutWorld.Instance()->ActiveLayout, layoutService, worldState);
    }

    public unsafe void FillFromLayout
    (
        LayoutManager*    layout,
        GameLayoutService layoutService,
        GameWorldState    worldState
    )
    {
        if (layout            == null ||
            layout->InitState != 7    ||
            layout->FestivalStatus is > 0 and < 5)
            return;

        var filter = GameLayoutService.FindFilter(layout);
        TerritoryID = filter != null ?
                          filter->TerritoryTypeId :
                          layout->TerritoryTypeId;
        ContentsFinderConditionID = filter != null ?
                                        filter->CfcId :
                                        layout->CfcId;
        ZoneSGs.AddRange(layoutService.GetZoneSharedGroupsEnabled(TerritoryID));

        var territoryRow = worldState.GetLuminaRow<TerritoryType>(TerritoryID);
        TerritoryIntendedUse              = territoryRow?.TerritoryIntendedUse.RowId   ?? 0;
        TerritoryContentFinderConditionID = territoryRow?.ContentFinderCondition.RowId ?? 0;
        var isDeepDungeon = TerritoryIntendedUse == 31;
        var (passableInstances, closedDoorInstances, encounterArenaInstances) = CollectDynamicInstances(layout, TerritoryID);

        foreach (var (_, v) in layout->Layers)
        {
            if (v.Value->FestivalId != 0)
                FestivalLayers.Add(((uint)v.Value->FestivalSubId << 16) | v.Value->FestivalId);
        }

        foreach (var festival in layout->ActiveFestivals)
        {
            if (festival.Id == 0)
                continue;

            if (!ActiveFestivals.TryGetValue(festival.Id, out var existingPhase) ||
                festival.Phase > existingPhase)
                ActiveFestivals[festival.Id] = festival.Phase;
        }

        foreach (var (k, v) in layout->CrcToAnalyticShapeData)
            AnalyticShapes[k.Key] = (v.Transform, v.BoundsMin, v.BoundsMax);

        foreach (var (_, v) in layout->Terrains)
            Terrains.Add($"{v.Value->PathString}/collision");

        var bgParts = layout->InstancesByType.FindPtr(InstanceType.BgPart);

        if (bgParts != null)
        {
            foreach (var (k, v) in *bgParts)
            {
                var cast = (BgPartsLayoutInstance*)v.Value;
                if (passableInstances.Contains((nint)cast))
                    continue;

                if (!isDeepDungeon &&
                    (cast->Flags3 & 0x10) == 0)
                    continue;

                if (cast->AnalyticShapeDataCrc != 0)
                {
                    BgParts.Add
                    (
                        (k, *v.Value->GetTransformImpl(), cast->AnalyticShapeDataCrc, ((ulong)cast->CollisionMaterialIdHigh << 32) | cast->CollisionMaterialIdLow,
                            ((ulong)cast->CollisionMaterialMaskHigh << 32) | cast->CollisionMaterialMaskLow, true)
                    );
                }
                else if (cast->CollisionMeshPathCrc != 0)
                {
                    if (!MeshPaths.ContainsKey(cast->CollisionMeshPathCrc))
                        MeshPaths[cast->CollisionMeshPathCrc] = GameLayoutService.ReadString(layout->CrcToPath.FindPtr(cast->CollisionMeshPathCrc));
                    BgParts.Add
                    (
                        (k, *v.Value->GetTransformImpl(), cast->CollisionMeshPathCrc, ((ulong)cast->CollisionMaterialIdHigh << 32) | cast->CollisionMaterialIdLow,
                            ((ulong)cast->CollisionMaterialMaskHigh << 32) | cast->CollisionMaterialMaskLow, false)
                    );
                }
            }
        }

        var colliders = layout->InstancesByType.FindPtr(InstanceType.CollisionBox);

        if (colliders != null)
        {
            foreach (var (k, v) in *colliders)
            {
                var cast = (CollisionBoxLayoutInstance*)v.Value;
                if (passableInstances.Contains((nint)cast))
                    continue;

                if ((cast->Flags3 & 0x10) == 0)
                    continue;

                var matId   = ((ulong)cast->MaterialIdHigh   << 32) | cast->MaterialIdLow;
                var matMask = ((ulong)cast->MaterialMaskHigh << 32) | cast->MaterialMaskLow;

                var isLoaded   = v.Value->IsColliderLoaded();
                var isActive   = isLoaded && v.Value->IsColliderActive();
                var layerMask  = isLoaded ? cast->TriggerBoxLayoutInstance.GetLayerMask() : 0UL;
                var isIncluded = CollisionMaterial.ShouldIncludeCollisionBox
                (
                    matId,
                    isLoaded,
                    isActive,
                    layerMask,
                    cast->TriggerBoxLayoutInstance.ActiveByDefault,
                    closedDoorInstances.Contains((nint)cast),
                    encounterArenaInstances.Contains((nint)cast)
                );

                if (!isIncluded)
                    continue;

                if (cast->PcbPathCrc != 0 && !MeshPaths.ContainsKey(cast->PcbPathCrc))
                    MeshPaths[cast->PcbPathCrc] = GameLayoutService.ReadString(layout->CrcToPath.FindPtr(cast->PcbPathCrc));
                Colliders.Add
                (
                    (k, cast->Transform, cast->PcbPathCrc, matId, matMask, cast->TriggerBoxLayoutInstance.Type)
                );
            }
        }

        var exitRanges = layout->InstancesByType.FindPtr(InstanceType.ExitRange);

        if (exitRanges != null)
        {
            foreach (var (k, v) in *exitRanges)
                ExitRanges.Add((k, *v.Value->GetTransformImpl()));
        }

        var clientPaths = layout->InstancesByType.FindPtr(InstanceType.ClientPath);

        if (clientPaths != null)
        {
            foreach (var (k, v) in *clientPaths)
            {
                var instPath = (LayoutPathInstance*)v.Value;
                var def      = instPath->Definition;
                if (def == null || def->SegmentsArray == null || def->NumSegments < 2)
                    continue;

                var segments = def->Segments;
                var points   = new Vector3[segments.Length];
                for (var i = 0; i < segments.Length; ++i)
                    points[i] = segments[i].Position;

                var instanceId = v.Value->Id.InstanceKey != 0 ?
                                     v.Value->Id.InstanceKey :
                                     (uint)(k >> 32);
                ClientPaths.Add(new(instanceId, points));
            }
        }

        var eventRanges = layout->InstancesByType.FindPtr(InstanceType.EventRange);

        if (eventRanges != null)
        {
            foreach (var (k, v) in *eventRanges)
            {
                var cast      = (TriggerBoxLayoutInstance*)v.Value;
                var transform = *v.Value->GetTransformImpl();
                var shape = cast->Type switch
                {
                    ColliderType.Box      => LayoutRangeShape.Box,
                    ColliderType.Sphere   => LayoutRangeShape.Sphere,
                    ColliderType.Cylinder => LayoutRangeShape.Cylinder,
                    ColliderType.Plane    => LayoutRangeShape.Plane,
                    _                     => LayoutRangeShape.None
                };
                var instanceId = v.Value->Id.InstanceKey != 0 ?
                                     v.Value->Id.InstanceKey :
                                     (uint)(k >> 32);
                EventRanges.Add(new(instanceId, transform.Translation, transform.Rotation, transform.Scale, shape));
            }
        }

        var popRanges = layout->InstancesByType.FindPtr(InstanceType.PopRange);

        if (popRanges != null)
        {
            foreach (var (k, v) in *popRanges)
            {
                var transform = *v.Value->GetTransformImpl();
                var instanceId = v.Value->Id.InstanceKey != 0 ?
                                     v.Value->Id.InstanceKey :
                                     (uint)(k >> 32);
                PopRanges.Add(new(instanceId, transform.Translation));
            }
        }
    }

    private static unsafe (HashSet<nint> Passable, HashSet<nint> ClosedDoors, HashSet<nint> EncounterArenas) CollectDynamicInstances
    (
        LayoutManager* layout,
        uint           territoryId
    )
    {
        HashSet<nint> passable        = [];
        HashSet<nint> closedDoors     = [];
        HashSet<nint> encounterArenas = [];
        var           groups          = layout->InstancesByType.FindPtr(InstanceType.SharedGroup);
        if (groups == null)
            return (passable, closedDoors, encounterArenas);

        var isOccultCrescent = territoryId is 1252 or 1346;

        foreach (var (_, entry) in *groups)
        {
            var group = (SharedGroupLayoutInstance*)entry.Value;

            if (FollowsMovePath(group->ActionController1) ||
                FollowsMovePath(group->ActionController2))
            {
                passable.Add((nint)group);
                CollectGroupDescendants(group, passable);
                continue;
            }

            if (isOccultCrescent &&
                group->NestingLevel == 0 &&
                IsOccultCrescentEncounterArena(group))
                CollectGroupCollisionBoxes(group, encounterArenas);

            var controller = group->ActionController1;
            if (controller == null || controller->AnimationType is < 1 or > 3)
                continue;

            var door           = (SGDoorActionController*)controller;
            var hasActiveRange = door->Range != null && (door->Range->Flags3 & 0x10) != 0;

            switch (door->State)
            {
                case SGDoorActionController.DoorState.Open:
                case SGDoorActionController.DoorState.Opening:
                    // 门已开启时，门扇停留在开启后的实体位置，属于静态障碍物；仅忽略门洞阻挡碰撞体
                    foreach (var collision in new ReadOnlySpan<nint>(&door->Collision, 4))
                    {
                        if (collision != 0)
                            passable.Add(collision);
                    }
                    break;

                case SGDoorActionController.DoorState.Closed:
                case SGDoorActionController.DoorState.Closing:
                    // 仅当存在激活的自动感应门范围时才视为可通行；事件/锁定门保持实体碰撞
                    if (!hasActiveRange)
                    {
                        foreach (var collision in new ReadOnlySpan<nint>(&door->Collision, 4))
                        {
                            if (collision != 0)
                                closedDoors.Add(collision);
                        }
                        break;
                    }

                    foreach (var doorObject in door->DoorObjects)
                    {
                        if (doorObject.Value != null)
                            passable.Add((nint)doorObject.Value);
                    }

                    foreach (var collision in new ReadOnlySpan<nint>(&door->Collision, 4))
                    {
                        if (collision != 0)
                            passable.Add(collision);
                    }
                    break;
            }
        }

        foreach (var (_, entry) in *groups)
        {
            var group = (SharedGroupLayoutInstance*)entry.Value;
            if (group->NestingLevel == 0)
                SceneTimelineGeometry.Collect(group, passable);
        }

        return (passable, closedDoors, encounterArenas);
    }

    private static unsafe bool FollowsMovePath
    (
        SGActionController* action
    ) =>
        action != null && action->AnimationType is 8 or 9;

    private static unsafe bool IsOccultCrescentEncounterArena
    (
        SharedGroupLayoutInstance* group
    )
    {
        var handle = group->ResourceHandle;
        if (handle == null)
            return false;

        var path = handle->FileName.ToString();
        return path.StartsWith("bgcommon/world/mkd/shared/for_bg/sgbg_w_mkd_col", StringComparison.OrdinalIgnoreCase);
    }

    private static unsafe void CollectGroupDescendants
    (
        SharedGroupLayoutInstance* group,
        HashSet<nint>              target
    )
    {
        foreach (var child in group->Instances.Instances)
        {
            var instance = child.Value->Instance;
            if (instance == null)
                continue;

            target.Add((nint)instance);
            if (instance->Id.Type == InstanceType.SharedGroup)
                CollectGroupDescendants((SharedGroupLayoutInstance*)instance, target);
        }
    }

    private static unsafe void CollectGroupCollisionBoxes
    (
        SharedGroupLayoutInstance* group,
        HashSet<nint>              target
    )
    {
        foreach (var child in group->Instances.Instances)
        {
            var instance = child.Value->Instance;
            if (instance == null)
                continue;

            if (instance->Id.Type == InstanceType.CollisionBox)
                target.Add((nint)instance);
            else if (instance->Id.Type == InstanceType.SharedGroup)
                CollectGroupCollisionBoxes((SharedGroupLayoutInstance*)instance, target);
        }
    }
}

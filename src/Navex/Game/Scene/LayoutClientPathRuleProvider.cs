using Dalamud.Plugin.Services;
using Lumina.Excel.Sheets;
using Navex.Core.Build.Ground;

namespace Navex.Game.Scene;

/// <summary>
///     从游戏 Excel 表延迟加载 ClientPath 位移规则（EventGimmickPathMove / EventMountGimmickPathMove）。
/// </summary>
public sealed class LayoutClientPathRuleProvider
(
    IDataManager dataManager,
    IPluginLog   log
)
{
    private readonly Lock                     gate = new();
    private          LayoutClientPathRuleSet? cached;

    public LayoutClientPathRuleSet GetRules()
    {
        if (cached is { } existing)
            return existing;

        lock (gate)
        {
            if (cached is { } lockedExisting)
                return lockedExisting;

            cached = LoadRules();
            return cached;
        }
    }

    private LayoutClientPathRuleSet LoadRules()
    {
        var whitelistedRanges = new HashSet<uint>();
        var mountRules        = new List<LayoutMountPathMoveRule>();

        try
        {
            var gimmickSheet = dataManager.GameData.GetExcelSheet<EventGimmickPathMove>();
            if (gimmickSheet != null)
            {
                foreach (var row in gimmickSheet)
                {
                    if (row.EventRange != 0)
                        whitelistedRanges.Add(row.EventRange);
                }
            }
        }
        catch (Exception ex)
        {
            log.Warning($"[LayoutClientPathRuleProvider] 读取 EventGimmickPathMove 失败，将跳过该白名单: {ex.Message}");
        }

        try
        {
            var mountSheet = dataManager.GameData.GetExcelSheet<EventMountGimmickPathMove>();
            var condSheet  = dataManager.GameData.GetExcelSheet<EventExtraConditionSet>();
            var gradeSheet = dataManager.GameData.GetExcelSheet<WKSDevGrade>();

            if (mountSheet != null)
            {
                foreach (var row in mountSheet)
                {
                    // 仅采纳踏入触发的固定飞线（Unknown6=true 且 Unknown8=true），排除机甲等非固定单线事件
                    if (row.Unknown0 <= 0 ||
                        row.Unknown1 <= 0 ||
                        !row.Unknown6     ||
                        !row.Unknown8)
                        continue;

                    ushort requiredFestivalId    = 0;
                    ushort requiredFestivalPhase = 0;

                    if (row.Unknown4 != 0)
                    {
                        var cond = condSheet?.GetRowOrDefault(row.Unknown4);
                        if (cond == null || cond.Value.Unknown1 != 1)
                            continue;

                        var grade = gradeSheet?.GetRowOrDefault(cond.Value.Unknown0);
                        if (grade == null || grade.Value.FestivalId == 0)
                            continue;

                        requiredFestivalId    = grade.Value.FestivalId;
                        requiredFestivalPhase = grade.Value.FestivalPhase;
                    }

                    mountRules.Add
                    (
                        new
                        (
                            (uint)row.Unknown0,
                            (uint)row.Unknown1,
                            requiredFestivalId,
                            requiredFestivalPhase
                        )
                    );
                }
            }
        }
        catch (Exception ex)
        {
            log.Warning($"[LayoutClientPathRuleProvider] 读取 EventMountGimmickPathMove 失败，将跳过该规则表: {ex.Message}");
        }

        log.Debug($"[LayoutClientPathRuleProvider] 已加载 ClientPath 规则: EventGimmickPathMove={whitelistedRanges.Count}, EventMountGimmickPathMove={mountRules.Count}");
        return new(whitelistedRanges, mountRules);
    }
}

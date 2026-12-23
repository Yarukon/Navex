using System.Numerics;
using Navex.Core.Data;
using Navex.UI.Debug.Common;
using Navex.UI.Debug.Common.Components;

namespace Navex.UI.Debug.Mesh;

public sealed class DebugLinks
(
    LogicalLinkSet linkSet,
    DebugDrawer    dd
)
{
    private readonly UITree tree = new();

    public void DrawOverlay
    (
        bool showDrop,
        bool showJump,
        bool showShortcut,
        bool showTeleport,
        bool showClientPath
    )
    {
        foreach (var link in linkSet.Links)
        {
            var visible = link.Kind switch
            {
                LogicalLinkKind.Drop       => showDrop,
                LogicalLinkKind.Jump       => showJump,
                LogicalLinkKind.Shortcut   => showShortcut,
                LogicalLinkKind.Teleport   => showTeleport,
                LogicalLinkKind.ClientPath => showClientPath,
                _                          => true
            };

            if (visible)
                DrawLink(link.Start, link.End, LinkColor(link.Kind), link.Bidirectional);
        }
    }

    public void Draw()
    {
        using var n = tree.Node($"逻辑连接 ({linkSet.Count})###links", linkSet.Count == 0);

        if (n.Opened)
        {
            for (var i = 0; i < linkSet.Count; ++i)
            {
                var       link = linkSet.Links[i];
                using var nt   = tree.Node($"{DescribeLink(link)}###link{i}", true);

                if (nt.SelectedOrHovered)
                    DrawLink(link.Start, link.End, LinkColor(link.Kind), link.Bidirectional);
            }
        }
    }

    private void DrawLink
    (
        Vector3 from,
        Vector3 to,
        uint    color,
        bool    bidirectional
    )
    {
        dd.DrawWorldPointFilled(from, 5, color);
        dd.DrawWorldPointFilled(to,   5, color);
        dd.DrawWorldLine(from, to, color, 2);
        dd.DrawWorldArrowPoint(to, from, 40, color, 2);

        if (bidirectional)
            dd.DrawWorldArrowPoint(from, to, 40, color, 2);
    }

    private static string DescribeLink
    (
        LogicalLink link
    ) =>
        $"{link.Kind}: {link.Start} -> {link.End}，双向 = {(link.Bidirectional ? "是" : "否")}，ID = {link.ID}，距离系数 = {link.DistanceScale:f2}，固定代价 = {link.FixedPenalty:f2}";

    private static uint LinkColor
    (
        LogicalLinkKind kind
    ) =>
        kind switch
        {
            LogicalLinkKind.Drop       => 0xFF2ECC71,
            LogicalLinkKind.Jump       => 0xFF3498DB,
            LogicalLinkKind.Shortcut   => 0xFF1ABC9C,
            LogicalLinkKind.Teleport   => 0xFFE74C3C,
            LogicalLinkKind.ClientPath => 0xFF9B59B6,
            _                          => 0xFFFFFFFF
        };
}

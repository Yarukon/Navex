using Navex.Customization.Abstractions;
using Navex.Customization.Attributes;

namespace Navex.Customization.Implementations.Territory.Dungeon;

[CustomizationTerritory(1194)]
internal class Z1194神圣禁地深空天坑 : NavmeshCustomization
{
    public override int Version => 2;

    public override void CustomizeOffMeshConnections
    (
        OffMeshConnectionBuilder builder
    )
    {
        // 该处跳崖触发范围位于崖外悬空处，需手动保留崖边起跳连接；其余两处地面跳台由 ClientPath 自动解析
        builder.AddOffMeshConnection(new(-159.43634f, -51.62309f, -209.07713f), new(-169.7469f, -201.3f, -208.59708f));
    }
}

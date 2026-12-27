using Navex.Customization.Abstractions;
using Navex.Customization.Attributes;
using Navex.Game.Scene;

namespace Navex.Customization.Implementations.Territory.Dungeon;

[CustomizationTerritory(1193)]
internal class Z1193通天绝壁沃刻佐莫山 : NavmeshCustomization
{
    public override int Version => 3;

    public override void CustomizeScene
    (
        SceneExtractor scene
    ) =>
        // remove large crystal blocking initial path, which is destroyed after first pack dies
        scene.Meshes.Remove("bg/ex5/02_ykt_y6/dun/y6d2/collision/y6d2_a1_cry03.pcb");
}

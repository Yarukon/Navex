using Navex.Core.Build.Enums;
using Navex.Customization.Abstractions;
using Navex.Customization.Attributes;
using Navex.Customization.Extensions;
using Navex.Game.Scene;
using AABB = Navex.Core.Geometry.AABB;

namespace Navex.Customization.Implementations.Territory.FieldOperation;

[CustomizationTerritory(1252)]
internal class Z1252蜃景幻界新月岛南征之章 : NavmeshCustomization
{
    public override int Version => 5;

    public override void CustomizeScene
    (
        SceneExtractor scene
    )
    {
        if (scene.Meshes.TryGetValue("bg/ex5/03_ocn_o6/btl/o6b1/collision/o6b1_a5_stc02.pcb", out var mesh0) &&
            221 < mesh0.Parts.Count)
        {
            var part = mesh0.Parts[221];

            if (16 < part.Vertices.Count)
            {
                part.Vertices[8]  = new(57.90417f, 1.3432799E-11f, 19.401207f);
                part.Vertices[16] = new(57.903984f, -2.2888169E-05f, 9.997324f);
                mesh0.RecalculateBounds();
            }
        }

        if (scene.Meshes.TryGetValue("bg/ex5/03_ocn_o6/btl/o6b1/collision/o6b1_a2_deb04.pcb", out var mesh1) &&
            mesh1.ResolveInstance(0xAA71A500000000ul, 246) is { } instance0)
        {
            mesh1.UpdateInstanceTransform
            (
                instance0,
                new()
                {
                    Row0 = new(-0.9668053f, 8.452079E-08f, -0.2130441f),
                    Row1 = new(0f, 0f, 0f),
                    Row2 = new(0.2130441f, 6.792364E-08f, -0.9668053f),
                    Row3 = new(-392.812f, 2.6f, -589.9389f)
                }
            );
        }

        scene.InsertAABoxCollider
        (
            new AABB
            {
                Min = new(-300.31873f, -2.6500006f, -572.4582f),
                Max = new(-271.1427f, 5.6499996f, -549.54425f)
            },
            PrimitiveFlags.ForceUnwalkable
        );
        scene.InsertAABoxCollider
        (
            new AABB
            {
                Min = new(-466.953f, -2.95f, -577.3929f),
                Max = new(-422.05298f, 2.95f, -575.09283f)
            },
            PrimitiveFlags.ForceUnwalkable
        );
    }

    public override void CustomizeOffMeshConnections
    (
        OffMeshConnectionBuilder builder
    )
    {
        // 大落差跳崖（超出自动跳崖 9m 上限）
        builder.AddOffMeshConnection(new(295.64f, 101.79f, 322.61f),          new(293.91f, 82.02f, 355.45f));
        builder.AddOffMeshConnection(new(307.39f, 102.88f, 311.06f),          new(339.73f, 69.75f, 321.51f));
        builder.AddOffMeshConnection(new(309.04f, 102.88f, 314.5f),           new(321.17f, 76.74f, 335.64f));
        builder.AddOffMeshConnection(new(-337.27f, 47.34f, -419.95f),         new(-333.29f, 7.06f, -451.97f));
        builder.AddOffMeshConnection(new(5.23f, 106.65f, -390.92f),           new(16.14f, 25.44f, -437.46f));
        builder.AddOffMeshConnection(new(778.16f, 110f, 533.72f),             new(770.54f, 80.3f, 534.08f));
        builder.AddOffMeshConnection(new(831.25f, 98f, 722.47f),              new(822.42f, 80f, 722.53f));
        builder.AddOffMeshConnection(new(823.90704f, 75.62795f, -550.06836f), new(825.151f, 80.922905f, -538.5888f), bidirectional: true);

        // 传送与强制路径
        builder.AddTeleportConnection(new(831.99677f, 81.74532f, -523.0471f),      new(851.94464f, 95.71663f, -395.07745f));
        builder.AddTeleportConnection(new(-278.95834f, 3.4371157f, -590.45953f),   new(-401.257f, 3.8000011f, -589.865f));
        builder.AddTeleportConnection(new(-174.0232f, 6.247839f, -598.4698f),      new(-277.58643f, 3.8000011f, -590.52466f));
        builder.AddTeleportConnection(new(-510.286f, 3.791191f, -605.326f),        new(-492.67465f, 3.4225364f, -596.591f));
        builder.AddTeleportConnection(new(-405.04636f, 5.000005f, -590.0774f),     new(-423.07913f, 3f, -594.1107f),          bidirectional: true);
        builder.AddTeleportConnection(new(-437.25473f, 0f, -592.455f),             new(-453.648f, 0f, -590.415f),             bidirectional: true);
        builder.AddTeleportConnection(new(-453.55493f, 9.536743E-07f, -589.9885f), new(-461.67087f, 3.4977527f, -590.97705f), bidirectional: true);
        builder.AddClientPathConnection(new(-461.95148f, 3.4977527f, -591.0292f), new(-492.27936f, 3.4977572f, -596.4955f));
    }
}

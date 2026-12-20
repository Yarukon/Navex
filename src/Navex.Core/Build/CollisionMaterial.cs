using Navex.Core.Build.Enums;

namespace Navex.Core.Build;

public static class CollisionMaterial
{
    public static PrimitiveFlags GetFlags
    (
        ulong material
    )
    {
        var mat             = (CollisionMaterialFlags)material;
        var isWaterSurface  = (mat & CollisionMaterialFlags.WaterSurface)       != 0;
        var isCharCollision = (mat & CollisionMaterialFlags.CharacterCollision) != 0;

        if (isWaterSurface)
            return PrimitiveFlags.WaterSurface | PrimitiveFlags.FlyThrough;

        if (!isCharCollision)
            return PrimitiveFlags.Ignore;

        var flags = PrimitiveFlags.None;

        if (!MatchesFilter
            (
                material,
                CollisionMaterialFlags.CharacterCollision |
                CollisionMaterialFlags.WaterSurface       |
                CollisionMaterialFlags.FlightBoundary     |
                CollisionMaterialFlags.DiveEntry          |
                CollisionMaterialFlags.DiveExit,
                CollisionMaterialFlags.CharacterCollision
            ))
            flags |= PrimitiveFlags.FlyThrough;

        if ((mat & CollisionMaterialFlags.Unlandable) != 0)
            flags |= PrimitiveFlags.Unlandable;

        if ((material & 0x1F) == 0x11)
            flags |= PrimitiveFlags.Unlandable | PrimitiveFlags.ForceUnwalkable;

        return flags;
    }

    public static bool MatchesFilter
    (
        ulong                  material,
        CollisionMaterialFlags mask,
        CollisionMaterialFlags expected
    )
    {
        var selected = (CollisionMaterialFlags)material & mask;

        return expected     != CollisionMaterialFlags.None ?
                   selected == expected :
                   selected != CollisionMaterialFlags.None;
    }
}

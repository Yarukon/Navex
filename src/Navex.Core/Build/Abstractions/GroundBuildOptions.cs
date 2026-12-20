namespace Navex.Core.Build.Abstractions;

public sealed record GroundBuildOptions
{
    public bool GenerateUpwardJumpLinks { get; init; } = true;

    public bool GenerateDropDownLinks { get; init; } = true;

    public int CustomizationVersion { get; init; }

    public string ComputeBuildSignature()
    {
        var up = GenerateUpwardJumpLinks ?
                     '1' :
                     '0';
        var drop = GenerateDropDownLinks ?
                       '1' :
                       '0';
        return $"v=11;up={up};drop={drop};";
    }
}

using System.Runtime.CompilerServices;
using Navex.Core.Build.Enums;
using Navex.Core.Build.Flight;
using Navex.Core.Build.Ground;
using Navex.Core.Build.Models;
using Navex.Core.Geometry;
using Navex.Core.World;

namespace Navex.Core.Build;

public static class SceneGeometryHasher
{
    private const ulong SEED_LO = 0x9E3779B97F4A7C15UL;
    private const ulong SEED_HI = 0xD1B54A32D192ED03UL;

    private struct Hasher128
    {
        private ulong lo;
        private ulong hi;

        public Hasher128(ulong seedLo, ulong seedHi)
        {
            lo = seedLo;
            hi = seedHi;
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void MixU64(ulong value)
        {
            lo = SplitMix64(lo ^ value);
            hi = SplitMix64(hi ^ (value + 0x9E3779B97F4A7C15UL));
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void MixI32(int value) =>
            MixU64((uint)value);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void MixU32(uint value) =>
            MixU64(value);

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void MixF32(float value)
        {
            uint bits;

            if (float.IsNaN(value))
                bits = 0x7FC00000u;
            else if (value == 0f)
                bits = 0u;
            else
                bits = BitConverter.SingleToUInt32Bits(value);

            MixU64(bits);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public void MixHash(GeometryHash128 hash)
        {
            MixU64(hash.Lo);
            MixU64(hash.Hi);
        }

        public readonly GeometryHash128 Finish()
        {
            var outLo = SplitMix64(lo ^ (hi + 0xBF58476D1CE4E5B9UL));
            var outHi = SplitMix64(hi ^ (outLo + 0x94D049BB133111EBUL));
            return outLo == 0UL && outHi == 0UL ?
                       new(1UL, 0UL) :
                       new(outLo, outHi);
        }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        private static ulong SplitMix64(ulong z)
        {
            z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9UL;
            z = (z ^ (z >> 27)) * 0x94D049BB133111EBUL;
            return z ^ (z >> 31);
        }
    }

    public static GroundSceneFingerprint ComputeGroundFingerprint
    (
        BuildScene scene
    )
    {
        ArgumentNullException.ThrowIfNull(scene);

        var spec    = GroundNavBuilder.CreateGridSpec();
        var buckets = GroundNavBuilder.BucketScene(scene, spec);
        return ComputeGroundFingerprint(scene, buckets, spec.TilesPerAxis);
    }

    internal static GroundSceneFingerprint ComputeGroundFingerprint
    (
        BuildScene                        scene,
        List<GroundRasterizer.TileJob>?[] buckets,
        int                               tilesPerAxis
    )
    {
        var partHashes     = new Dictionary<MeshPart, GeometryHash128>();
        var instanceHashes = new Dictionary<MeshInstance, GeometryHash128>();
        var jobHashes      = new Dictionary<(MeshPart Part, MeshInstance Instance), GeometryHash128>();
        var tileHashes     = new GeometryHash128[tilesPerAxis * tilesPerAxis];
        var scratch        = new List<GeometryHash128>();

        for (var tileIndex = 0; tileIndex < buckets.Length; ++tileIndex)
        {
            var jobs = buckets[tileIndex];

            if (jobs is not { Count: > 0 })
                continue;

            var hasWalkable = false;

            foreach (var job in jobs)
            {
                if (job.HasWalkableCandidate)
                {
                    hasWalkable = true;
                    break;
                }
            }

            if (!hasWalkable)
                continue;

            scratch.Clear();

            if (scratch.Capacity < jobs.Count)
                scratch.Capacity = jobs.Count;

            foreach (var job in jobs)
                scratch.Add(GetJobHash(job.Part, job.Instance, partHashes, instanceHashes, jobHashes));

            scratch.Sort();

            var tileHasher = new Hasher128(SEED_LO, SEED_HI);
            tileHasher.MixI32(tileIndex);
            tileHasher.MixI32(scratch.Count);

            foreach (var h in scratch)
                tileHasher.MixHash(h);

            tileHashes[tileIndex] = tileHasher.Finish();
        }

        var diveHash    = ComputeDiveHash(scene, partHashes, instanceHashes, jobHashes, scratch);
        var sceneHasher = new Hasher128(SEED_LO ^ 0x47524E44UL, SEED_HI ^ 0x4E415658UL);
        sceneHasher.MixI32(tilesPerAxis);
        sceneHasher.MixHash(diveHash);

        var nonEmptyCount = 0;

        for (var i = 0; i < tileHashes.Length; ++i)
        {
            if (tileHashes[i].IsZero)
                continue;

            sceneHasher.MixI32(i);
            sceneHasher.MixHash(tileHashes[i]);
            nonEmptyCount++;
        }

        sceneHasher.MixI32(nonEmptyCount);
        return new(sceneHasher.Finish(), diveHash, tilesPerAxis, tileHashes);
    }

    public static FlightSceneFingerprint ComputeFlightFingerprint
    (
        BuildScene scene
    )
    {
        ArgumentNullException.ThrowIfNull(scene);

        var spec    = FlightVoxelizer.CreateGridSpec();
        var l0Total = spec.L0CountX * spec.L0CountY * spec.L0CountZ;
        var buckets = FlightVoxelizer.BucketScene(scene, spec, l0Total);
        return ComputeFlightFingerprint(buckets, spec.L0CountX, spec.L0CountY, spec.L0CountZ);
    }

    internal static FlightSceneFingerprint ComputeFlightFingerprint
    (
        List<FlightVoxelizer.RegionJob>?[] buckets,
        int                                l0CountX,
        int                                l0CountY,
        int                                l0CountZ
    )
    {
        var partHashes     = new Dictionary<MeshPart, GeometryHash128>();
        var instanceHashes = new Dictionary<MeshInstance, GeometryHash128>();
        var jobHashes      = new Dictionary<(MeshPart Part, MeshInstance Instance), GeometryHash128>();
        var activeRegions  = new List<FlightRegionHash>();
        var scratch        = new List<GeometryHash128>();

        for (var l0Index = 0; l0Index < buckets.Length; ++l0Index)
        {
            var jobs = buckets[l0Index];

            if (jobs is not { Count: > 0 })
                continue;

            scratch.Clear();

            if (scratch.Capacity < jobs.Count)
                scratch.Capacity = jobs.Count;

            foreach (var job in jobs)
                scratch.Add(GetJobHash(job.Part, job.Instance, partHashes, instanceHashes, jobHashes));

            scratch.Sort();

            var regionHasher = new Hasher128(SEED_LO, SEED_HI);
            regionHasher.MixI32(l0Index);
            regionHasher.MixI32(scratch.Count);

            foreach (var h in scratch)
                regionHasher.MixHash(h);

            activeRegions.Add(new(l0Index, regionHasher.Finish()));
        }

        var sceneHasher = new Hasher128(SEED_LO ^ 0x464C4954UL, SEED_HI ^ 0x4E415658UL);
        sceneHasher.MixI32(l0CountX);
        sceneHasher.MixI32(l0CountY);
        sceneHasher.MixI32(l0CountZ);
        sceneHasher.MixI32(activeRegions.Count);

        foreach (var region in activeRegions)
        {
            sceneHasher.MixI32(region.L0Index);
            sceneHasher.MixHash(region.Hash);
        }

        return new(sceneHasher.Finish(), l0CountX, l0CountY, l0CountZ, [.. activeRegions]);
    }

    private static GeometryHash128 ComputeDiveHash
    (
        BuildScene                                                     scene,
        Dictionary<MeshPart, GeometryHash128>                          partHashes,
        Dictionary<MeshInstance, GeometryHash128>                      instanceHashes,
        Dictionary<(MeshPart Part, MeshInstance Instance), GeometryHash128> jobHashes,
        List<GeometryHash128>                                          scratch
    )
    {
        scratch.Clear();

        foreach (var mesh in scene.Meshes.Values)
        {
            foreach (var instance in mesh.Instances)
            {
                foreach (var part in mesh.Parts)
                {
                    if (part.Vertices.Count   == 0 ||
                        part.Primitives.Count == 0)
                        continue;

                    var worldBounds = GroundRasterizer.TransformBounds(instance.WorldTransform, part.LocalBounds);

                    if (worldBounds.Max.X < WorldBounds.MIN ||
                        worldBounds.Min.X > WorldBounds.MAX ||
                        worldBounds.Max.Z < WorldBounds.MIN ||
                        worldBounds.Min.Z > WorldBounds.MAX)
                        continue;

                    var hasDive = false;

                    foreach (ref readonly var prim in part.PrimitiveSpan)
                    {
                        var mat = (CollisionMaterialFlags)instance.GetEffectiveMaterial(prim);

                        if ((mat & (CollisionMaterialFlags.DiveEntry | CollisionMaterialFlags.DiveExit)) != 0)
                        {
                            hasDive = true;
                            break;
                        }
                    }

                    if (!hasDive)
                        continue;

                    scratch.Add(GetJobHash(part, instance, partHashes, instanceHashes, jobHashes));
                }
            }
        }

        if (scratch.Count == 0)
            return GeometryHash128.Zero;

        scratch.Sort();

        var hasher = new Hasher128(SEED_LO ^ 0x44495645UL, SEED_HI ^ 0x4C415952UL);
        hasher.MixI32(scratch.Count);

        foreach (var h in scratch)
            hasher.MixHash(h);

        return hasher.Finish();
    }

    private static GeometryHash128 GetJobHash
    (
        MeshPart                                                            part,
        MeshInstance                                                        instance,
        Dictionary<MeshPart, GeometryHash128>                               partHashes,
        Dictionary<MeshInstance, GeometryHash128>                           instanceHashes,
        Dictionary<(MeshPart Part, MeshInstance Instance), GeometryHash128> jobHashes
    )
    {
        var key = (part, instance);

        if (jobHashes.TryGetValue(key, out var existing))
            return existing;

        var partHash     = GetPartHash(part, partHashes);
        var instanceHash = GetInstanceHash(instance, instanceHashes);
        var hasher       = new Hasher128(SEED_LO ^ 0x4A4F4231UL, SEED_HI ^ 0x48415348UL);
        hasher.MixHash(partHash);
        hasher.MixHash(instanceHash);
        var computed = hasher.Finish();
        jobHashes[key] = computed;
        return computed;
    }

    private static GeometryHash128 GetPartHash
    (
        MeshPart                              part,
        Dictionary<MeshPart, GeometryHash128> cache
    )
    {
        if (cache.TryGetValue(part, out var existing))
            return existing;

        var hasher = new Hasher128(SEED_LO ^ 0x50415254UL, SEED_HI ^ 0x4D455348UL);
        var verts  = part.VertexSpan;
        hasher.MixI32(verts.Length);

        foreach (ref readonly var v in verts)
        {
            hasher.MixF32(v.X);
            hasher.MixF32(v.Y);
            hasher.MixF32(v.Z);
        }

        var prims = part.PrimitiveSpan;
        hasher.MixI32(prims.Length);

        foreach (ref readonly var p in prims)
        {
            hasher.MixI32(p.V1);
            hasher.MixI32(p.V2);
            hasher.MixI32(p.V3);
            hasher.MixU32((uint)p.Flags);
            hasher.MixU64(p.Material);
        }

        var computed = hasher.Finish();
        cache[part] = computed;
        return computed;
    }

    private static GeometryHash128 GetInstanceHash
    (
        MeshInstance                              instance,
        Dictionary<MeshInstance, GeometryHash128> cache
    )
    {
        if (cache.TryGetValue(instance, out var existing))
            return existing;

        // 刻意忽略 MeshInstance.ID，避免仅实例编号变化导致缓存失效
        var hasher = new Hasher128(SEED_LO ^ 0x494E5354UL, SEED_HI ^ 0x58464D30UL);
        var t      = instance.WorldTransform;
        hasher.MixF32(t.Row0.X);
        hasher.MixF32(t.Row0.Y);
        hasher.MixF32(t.Row0.Z);
        hasher.MixF32(t.Row1.X);
        hasher.MixF32(t.Row1.Y);
        hasher.MixF32(t.Row1.Z);
        hasher.MixF32(t.Row2.X);
        hasher.MixF32(t.Row2.Y);
        hasher.MixF32(t.Row2.Z);
        hasher.MixF32(t.Row3.X);
        hasher.MixF32(t.Row3.Y);
        hasher.MixF32(t.Row3.Z);
        hasher.MixU64(instance.Material);
        hasher.MixU64(instance.MaterialMask);
        hasher.MixU32((uint)instance.ForceSetPrimFlags);
        hasher.MixU32((uint)instance.ForceClearPrimFlags);

        var computed = hasher.Finish();
        cache[instance] = computed;
        return computed;
    }
}

using BenchmarkDotNet.Attributes;
using BulletSharp.Math;
using BulletSharp.SoftBody;

namespace SoftBodyBenchmarks;

[MemoryDiagnoser]
public class TopologyBenchmarks
{
    private SoftBodyWorldInfo info;
    private SoftBody patch;

    [Params(16, 50)]
    public int Size { get; set; }

    [GlobalSetup]
    public void Setup() => info = new SoftBodyWorldInfo();

    // GenerateBendingConstraints mutates the graph. Each measurement needs a
    // fresh patch, and patch construction should stay outside the timed region.
    [IterationSetup]
    public void CreatePatch()
    {
        patch = SoftBodyHelpers.CreatePatch(info,
            new Vector3(-2, 6, -2), new Vector3(2, 6, -2),
            new Vector3(-2, 6, 2), new Vector3(2, 6, 2), Size, Size, 15, true);
    }

    [Benchmark]
    public int BendingDistanceTwo() => patch.GenerateBendingConstraints(2);

    [Benchmark]
    public int BendingDistanceThree() => patch.GenerateBendingConstraints(3);

    [Benchmark]
    public void InitializeFaceTree() => patch.InitializeFaceTree();

    [IterationCleanup]
    public void DisposePatch() => patch.Dispose();

    [GlobalCleanup]
    public void Cleanup() => info.Dispose();
}

using System.Runtime.InteropServices;

namespace BulletSharp;

/// <summary>btGetConstraintIslandId</summary>
internal readonly struct ConstraintIslandId : IBtLessComparer<TypedConstraint>
{
    public bool Less(in TypedConstraint a, in TypedConstraint b) =>
        GetConstraintIslandId(a) < GetConstraintIslandId(b);

    public static int GetConstraintIslandId(TypedConstraint lhs)
    {
        CollisionObject rcolObj0 = lhs.rigidBodyA;
        CollisionObject rcolObj1 = lhs.rigidBodyB;
        return rcolObj0.islandTag1 >= 0 ? rcolObj0.islandTag1 : rcolObj1.islandTag1;
    }
}

/// <summary>
/// Ported from InplaceSolverIslandCallback (inside btDiscreteDynamicsWorld.cpp):
/// feeds the ready bodies/manifolds/constraints of each island to the solver.
/// </summary>
internal sealed class InplaceSolverIslandCallback : ISimulationIslandCallback
{

    internal ContactSolverInfo solverInfo;
    internal ConstraintSolver solver;
    internal List<TypedConstraint> sortedConstraints;
    internal int numConstraints;
    private int nextConstraint;
    internal IDebugDraw debugDrawer;
    internal Dispatcher dispatcher;

    internal readonly List<CollisionObject> bodies = new();
    internal readonly List<PersistentManifold> manifolds = new();
    internal readonly List<TypedConstraint> constraints = new();

    /// <summary>Reusable sub-list for an island's manifolds</summary>
    private readonly List<PersistentManifold> islandManifolds = new();

    public InplaceSolverIslandCallback(ConstraintSolver solver, Dispatcher dispatcher)
    {
        this.solver = solver;
        this.dispatcher = dispatcher;
    }

    /// <summary>InplaceSolverIslandCallback::setup</summary>
    public void Setup(ContactSolverInfo solverInfo, List<TypedConstraint> sortedConstraints, int numConstraints, IDebugDraw debugDrawer)
    {
        this.solverInfo = solverInfo;
        this.sortedConstraints = sortedConstraints;
        this.numConstraints = numConstraints;
        nextConstraint = 0;
        this.debugDrawer = debugDrawer;
        bodies.Clear();
        manifolds.Clear();
        constraints.Clear();
    }

    /// <summary>InplaceSolverIslandCallback::processIsland</summary>
    public void ProcessIsland(List<CollisionObject> islandBodies, int numBodies,
        List<PersistentManifold> islandmanifold, int startManifoldIndex, int numManifolds, int islandId)
    {
        if (islandId < 0)
        {
            // No island splitting. The caller already assembled the full manifold list.
            solver.SolveGroup(islandBodies, numBodies, islandmanifold, numManifolds,
                sortedConstraints, numConstraints, solverInfo, debugDrawer, dispatcher);
            return;
        }

        // Both islands and constraints are sorted by island id. Skip sleeping
        // islands and consume each active island's contiguous range only once.
        while (nextConstraint < numConstraints &&
               ConstraintIslandId.GetConstraintIslandId(sortedConstraints[nextConstraint]) < islandId)
            nextConstraint++;
        int startConstraint = nextConstraint;
        while (nextConstraint < numConstraints &&
               ConstraintIslandId.GetConstraintIslandId(sortedConstraints[nextConstraint]) == islandId)
            nextConstraint++;

        ReadOnlySpan<TypedConstraint> jointRange = CollectionsMarshal.AsSpan(sortedConstraints)
            .Slice(startConstraint, nextConstraint - startConstraint);
        ReadOnlySpan<PersistentManifold> contactRange = numManifolds == 0
            ? default
            : CollectionsMarshal.AsSpan(islandmanifold).Slice(startManifoldIndex, numManifolds);

        if (solverInfo.minimumSolverBatchSize <= 1)
        {
            islandManifolds.Clear();
            islandManifolds.AddRange(contactRange);
            islandConstraints.Clear();
            islandConstraints.AddRange(jointRange);
            solver.SolveGroup(islandBodies, numBodies, islandManifolds, numManifolds,
                islandConstraints, jointRange.Length, solverInfo, debugDrawer, dispatcher);
        }
        else
        {
            bodies.AddRange(islandBodies);
            manifolds.AddRange(contactRange);
            constraints.AddRange(jointRange);
            if (constraints.Count + manifolds.Count > solverInfo.minimumSolverBatchSize)
            {
                ProcessConstraints();
            }
        }
    }

    private readonly List<TypedConstraint> islandConstraints = new();

    /// <summary>InplaceSolverIslandCallback::processConstraints</summary>
    public void ProcessConstraints()
    {
        solver.SolveGroup(bodies, bodies.Count, manifolds, manifolds.Count,
            constraints, constraints.Count, solverInfo, debugDrawer, dispatcher);
        bodies.Clear();
        manifolds.Clear();
        constraints.Clear();
    }
}

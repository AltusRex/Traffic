using System.Collections.Generic;
using Colossal.Mathematics;
using Game;
using Game.City;
using Game.Common;
using Game.Net;
using Game.Prefabs;
using Game.Tools;
using Traffic.Components;
using Unity.Collections;
using Unity.Entities;
using Unity.Mathematics;

namespace Traffic.Systems.JunctionlessRamps
{
    /// <summary>
    /// NON-STOCK: sets up junctionless ramp nodes. A ramp node joins two divided two-way road edges (any road types) and
    /// one or two one-way roads on the traffic side at a shallow angle, flowing with the carriageway they join or leave,
    /// two ramps on opposite sides (same rule as
    /// Traffic_LaneSystem.IsJunctionlessRampNode). On those nodes it removes the traffic lights and crosswalks with the
    /// vanilla upgrade flags, and undoes its own changes when the node stops qualifying.
    /// A traffic light or all-way stop upgrade placed by the player opts the node out.
    /// Runs after composition selection (Modification4, before the lane system); changes are picked up on the next frame
    /// through <see cref="RampNodeRefreshSystem"/>.
    /// </summary>
    public partial class RampNodeSystem : GameSystemBase
    {
        // cos(40 degrees), keep in sync with Traffic_LaneSystem.kJunctionlessRampMinCos
        private const float kMinCos = 0.766f;

        private EntityQuery _updatedNodes;
        private CityConfigurationSystem _cityConfigurationSystem;
        private RampNodeRefreshSystem _refreshSystem;
        private readonly List<(Entity edge, bool isEnd)> _ends = new List<(Entity, bool)>(4);

        protected override void OnCreate() {
            base.OnCreate();
            _cityConfigurationSystem = World.GetOrCreateSystemManaged<CityConfigurationSystem>();
            _refreshSystem = World.GetOrCreateSystemManaged<RampNodeRefreshSystem>();
            _updatedNodes = SystemAPI.QueryBuilder()
                .WithAll<Node, ConnectedEdge, Updated>()
                .WithNone<Temp, Deleted>()
                .Build();
            RequireForUpdate(_updatedNodes);
        }

        protected override void OnUpdate() {
            NativeArray<Entity> nodes = _updatedNodes.ToEntityArray(Allocator.Temp);
            try
            {
                for (int i = 0; i < nodes.Length; i++)
                {
                    ProcessNode(nodes[i]);
                }
            }
            finally
            {
                nodes.Dispose();
            }
        }

        private void ProcessNode(Entity node) {
            bool hasMarker = EntityManager.HasComponent<JunctionlessRampNode>(node);
            bool collected = CollectEnds(node);
            bool eligible = collected && IsRampNode(node);
            if (collected && (_ends.Count == 3 || _ends.Count == 4))
            {
                LogNode(node, eligible);
            }
            if (eligible)
            {
                Apply(node, hasMarker);
            }
            else if (hasMarker)
            {
                Undo(node);
            }
        }

        /// <summary>Diagnostics: one line per 3-4 way node so ramp detection can be checked in Traffic.Mod.log.</summary>
        private void LogNode(Entity node, bool eligible) {
            var sb = new System.Text.StringBuilder();
            sb.Append($"[JunctionlessRamps] node {node} eligible={eligible} edges={_ends.Count}");
            if (EntityManager.TryGetComponent(node, out Upgraded nu))
            {
                sb.Append($" nodeUpgraded={nu.m_Flags.m_General}");
            }
            foreach ((Entity edge, bool isEnd) in _ends)
            {
                sb.Append($" | {edge} end={isEnd}");
                if (EntityManager.TryGetComponent(edge, out Composition c) && EntityManager.TryGetComponent(c.m_Edge, out NetCompositionData d))
                {
                    sb.Append($" state={d.m_State} road={EntityManager.HasComponent<RoadComposition>(c.m_Edge)}");
                    if (EntityManager.TryGetComponent(isEnd ? c.m_EndNode : c.m_StartNode, out NetCompositionData nd))
                    {
                        sb.Append($" nodeFlags={nd.m_Flags.m_General}");
                    }
                }
                else
                {
                    sb.Append(" noComposition");
                }
                float2 dir = AwayFromNode((edge, isEnd));
                sb.Append($" dir=({dir.x:F2},{dir.y:F2})");
            }
            Logger.Info(sb.ToString());
        }

        private bool CollectEnds(Entity node) {
            _ends.Clear();
            DynamicBuffer<ConnectedEdge> edges = EntityManager.GetBuffer<ConnectedEdge>(node, true);
            for (int i = 0; i < edges.Length; i++)
            {
                Entity edge = edges[i].m_Edge;
                if (EntityManager.HasComponent<Deleted>(edge) || EntityManager.HasComponent<Temp>(edge) || !EntityManager.HasComponent<Edge>(edge))
                {
                    continue;
                }
                Edge e = EntityManager.GetComponentData<Edge>(edge);
                if (e.m_Start == node)
                {
                    _ends.Add((edge, false));
                }
                else if (e.m_End == node)
                {
                    _ends.Add((edge, true));
                }
                else
                {
                    // middle connection (e.g. a road attached to the middle of another edge)
                    return false;
                }
            }
            return true;
        }

        private bool IsRampNode(Entity node) {
            if (RampJoinMode == (int)JunctionlessRampMode.Off || _ends.Count < 3 || _ends.Count > 4)
            {
                return false;
            }
            if (EntityManager.TryGetComponent(node, out Upgraded nodeUpgraded) &&
                (nodeUpgraded.m_Flags.m_General & (CompositionFlags.General.TrafficLights | CompositionFlags.General.AllWayStop)) != 0)
            {
                return false; // player asked for signals here
            }
            int main0 = -1, main1 = -1, ramp0 = -1, ramp1 = -1; bool main0Divided = false, main1Divided = false;
            bool ramp0FlowsIn = false, ramp1FlowsIn = false;
            for (int i = 0; i < _ends.Count; i++)
            {
                (Entity edge, bool isEnd) = _ends[i];
                if (!EntityManager.TryGetComponent(edge, out Composition composition) || !EntityManager.HasComponent<RoadComposition>(composition.m_Edge))
                {
                    return false;
                }
                NetCompositionData edgeData = EntityManager.GetComponentData<NetCompositionData>(composition.m_Edge);
                Entity nodeComposition = isEnd ? composition.m_EndNode : composition.m_StartNode;
                if (EntityManager.TryGetComponent(nodeComposition, out NetCompositionData nodeData) &&
                    (nodeData.m_Flags.m_General & (CompositionFlags.General.Roundabout | CompositionFlags.General.LevelCrossing)) != 0)
                {
                    return false;
                }
                bool forward = (edgeData.m_State & CompositionState.HasForwardRoadLanes) != 0;
                bool backward = (edgeData.m_State & CompositionState.HasBackwardRoadLanes) != 0;
                // classify by direction first: plain one-way roads also carry SeparatedCarriageways
                if (forward && backward)
                {
                    bool divided = (edgeData.m_State & CompositionState.SeparatedCarriageways) != 0;
                    if (!divided && RampJoinMode < (int)JunctionlessRampMode.MultiLaneNeckDown)
                    {
                        return false; // undivided two-way road
                    }
                    if (main0 == -1) { main0 = i; main0Divided = divided; }
                    else if (main1 == -1) { main1 = i; main1Divided = divided; }
                    else return false;
                }
                else
                {
                    if (!forward && !backward)
                    {
                        return false;
                    }
                    bool flowsIn = forward == isEnd;
                    if (ramp0 == -1) { ramp0 = i; ramp0FlowsIn = flowsIn; }
                    else if (ramp1 == -1) { ramp1 = i; ramp1FlowsIn = flowsIn; }
                    else return false;
                }
            }
            if (main1 == -1 || ramp0 == -1)
            {
                return false;
            }
            if (main0Divided != main1Divided)
            {
                return false; // main roads must be of a similar type
            }
            if (!main0Divided && !UndividedMainsQualify(_ends[main0].edge, _ends[main1].edge))
            {
                return false;
            }
            float2 referenceDir = AwayFromNode(_ends[main0]);
            if (!CheckRamp(ramp0, ramp0FlowsIn, main0, main1, referenceDir, out float lateral0))
            {
                return false;
            }
            if (ramp1 != -1 && (!CheckRamp(ramp1, ramp1FlowsIn, main0, main1, referenceDir, out float lateral1) || lateral0 * lateral1 >= 0f))
            {
                return false; // second ramp must be on the other side of the road
            }
            return true;
        }

        private int RampJoinMode => (int)(ModSettings.Instance?.JunctionlessRamps ?? JunctionlessRampMode.MultiLaneNeckDown);

        private bool UndividedMainsQualify(Entity edge0, Entity edge1) {
            CountRoadLanes(edge0, out int f0, out int b0);
            CountRoadLanes(edge1, out int f1, out int b1);
            if (math.max(math.max(f0, b0), math.max(f1, b1)) < 2)
            {
                return false;
            }
            return RampJoinMode != (int)JunctionlessRampMode.MultiLaneNeckDown || f0 + b0 != f1 + b1;
        }

        private void CountRoadLanes(Entity edge, out int forward, out int backward) {
            forward = 0;
            backward = 0;
            Entity composition = EntityManager.GetComponentData<Composition>(edge).m_Edge;
            if (!EntityManager.HasBuffer<NetCompositionLane>(composition))
            {
                return;
            }
            DynamicBuffer<NetCompositionLane> lanes = EntityManager.GetBuffer<NetCompositionLane>(composition, true);
            for (int i = 0; i < lanes.Length; i++)
            {
                LaneFlags flags = lanes[i].m_Flags;
                if ((flags & LaneFlags.Road) == 0 || (flags & LaneFlags.Slave) != 0)
                {
                    continue;
                }
                if ((flags & LaneFlags.Invert) != 0) backward++;
                else forward++;
            }
        }

        private bool CheckRamp(int ramp, bool rampFlowsIn, int main0, int main1, float2 referenceDir, out float lateral) {
            float2 rampDir = AwayFromNode(_ends[ramp]);
            float2 dir0 = AwayFromNode(_ends[main0]);
            float2 dir1 = AwayFromNode(_ends[main1]);
            float dot0 = math.dot(rampDir, dir0);
            float dot1 = math.dot(rampDir, dir1);
            bool useFirst = dot0 <= dot1;
            float2 mainDir = useFirst ? dir0 : dir1;
            float bestDot = useFirst ? dot0 : dot1;
            lateral = math.dot(rampDir, new float2(referenceDir.y, -referenceDir.x));
            if (bestDot > -kMinCos)
            {
                return false;
            }
            float side = math.dot(rampDir, new float2(mainDir.y, -mainDir.x));
            if (_cityConfigurationSystem.leftHandTraffic)
            {
                side = -side;
            }
            return rampFlowsIn ? side > 0.01f : side < -0.01f;
        }

        private float2 AwayFromNode((Entity edge, bool isEnd) end) {
            Bezier4x3 bezier = EntityManager.GetComponentData<Curve>(end.edge).m_Bezier;
            float2 dir = end.isEnd ? -MathUtils.EndTangent(bezier).xz : MathUtils.StartTangent(bezier).xz;
            return math.normalizesafe(dir);
        }

        private void Apply(Entity node, bool hasMarker) {
            bool changed = false;
            JunctionlessRampNode marker = hasMarker ? EntityManager.GetComponentData<JunctionlessRampNode>(node) : default;
            Upgraded nodeUpgraded = EntityManager.TryGetComponent(node, out Upgraded u) ? u : default;
            // Only add a removal flag where it removes something right now. Vanilla strips removal flags that have no
            // effect (e.g. RemoveCrosswalk on a plain-join end made by RampMedian) as obsolete, and re-adding them would
            // loop the node through recomposition every few frames.
            if ((nodeUpgraded.m_Flags.m_General & CompositionFlags.General.RemoveTrafficLights) == 0 && AnyEndHas(CompositionFlags.General.TrafficLights))
            {
                nodeUpgraded.m_Flags.m_General |= CompositionFlags.General.RemoveTrafficLights;
                SetUpgraded(node, nodeUpgraded);
                marker.removedTrafficLights = true;
                changed = true;
            }
            foreach ((Entity edge, bool isEnd) in _ends)
            {
                Upgraded edgeUpgraded = EntityManager.TryGetComponent(edge, out Upgraded eu) ? eu : default;
                ref CompositionFlags.Side side = ref (CrosswalkSideIsLeft(edge, isEnd) ? ref edgeUpgraded.m_Flags.m_Left : ref edgeUpgraded.m_Flags.m_Right);
                if ((side & CompositionFlags.Side.RemoveCrosswalk) != 0 || !EndHas(edge, isEnd, CompositionFlags.General.Crosswalk))
                {
                    continue;
                }
                side |= CompositionFlags.Side.RemoveCrosswalk;
                SetUpgraded(edge, edgeUpgraded);
                JunctionlessRampEdge edgeMarker = EntityManager.TryGetComponent(edge, out JunctionlessRampEdge em) ? em : default;
                if (isEnd)
                {
                    edgeMarker.removedEndCrosswalk = true;
                }
                else
                {
                    edgeMarker.removedStartCrosswalk = true;
                }
                SetMarker(edge, edgeMarker);
                changed = true;
            }
            if (!hasMarker || changed)
            {
                SetMarker(node, marker);
            }
            if (changed)
            {
                QueueRefresh(node);
            }
        }

        private void Undo(Entity node) {
            JunctionlessRampNode marker = EntityManager.GetComponentData<JunctionlessRampNode>(node);
            if (marker.removedTrafficLights && EntityManager.TryGetComponent(node, out Upgraded nodeUpgraded))
            {
                nodeUpgraded.m_Flags.m_General &= ~CompositionFlags.General.RemoveTrafficLights;
                SetUpgraded(node, nodeUpgraded);
            }
            EntityManager.RemoveComponent<JunctionlessRampNode>(node);
            // _ends may be incomplete when CollectEnds bailed out, so walk the buffer again
            DynamicBuffer<ConnectedEdge> edges = EntityManager.GetBuffer<ConnectedEdge>(node, true);
            NativeArray<ConnectedEdge> edgeArray = edges.ToNativeArray(Allocator.Temp);
            try
            {
                for (int i = 0; i < edgeArray.Length; i++)
                {
                    Entity edge = edgeArray[i].m_Edge;
                    if (!EntityManager.TryGetComponent(edge, out JunctionlessRampEdge edgeMarker) || !EntityManager.TryGetComponent(edge, out Edge e))
                    {
                        continue;
                    }
                    bool isEnd = e.m_End == node;
                    bool isStart = e.m_Start == node;
                    Upgraded edgeUpgraded = EntityManager.TryGetComponent(edge, out Upgraded eu) ? eu : default;
                    if (isEnd && edgeMarker.removedEndCrosswalk)
                    {
                        ClearCrosswalkFlag(ref edgeUpgraded, CrosswalkSideIsLeft(edge, true));
                        edgeMarker.removedEndCrosswalk = false;
                    }
                    if (isStart && edgeMarker.removedStartCrosswalk)
                    {
                        ClearCrosswalkFlag(ref edgeUpgraded, CrosswalkSideIsLeft(edge, false));
                        edgeMarker.removedStartCrosswalk = false;
                    }
                    SetUpgraded(edge, edgeUpgraded);
                    if (edgeMarker.removedStartCrosswalk || edgeMarker.removedEndCrosswalk)
                    {
                        EntityManager.SetComponentData(edge, edgeMarker);
                    }
                    else
                    {
                        EntityManager.RemoveComponent<JunctionlessRampEdge>(edge);
                    }
                }
            }
            finally
            {
                edgeArray.Dispose();
            }
            QueueRefresh(node);
        }

        /// <summary>
        /// Which side flag of the edge's Upgraded holds the crosswalk for this end. Same rule as Node Controller:
        /// the node composition's Invert flag (handedness XOR start), falling back to start = left.
        /// </summary>
        private bool CrosswalkSideIsLeft(Entity edge, bool isEnd) {
            if (EntityManager.TryGetComponent(edge, out Composition composition) &&
                EntityManager.TryGetComponent(isEnd ? composition.m_EndNode : composition.m_StartNode, out NetCompositionData nodeData))
            {
                return (nodeData.m_Flags.m_General & CompositionFlags.General.Invert) != 0;
            }
            return !isEnd;
        }

        private bool AnyEndHas(CompositionFlags.General flag) {
            foreach ((Entity edge, bool isEnd) in _ends)
            {
                if (EndHas(edge, isEnd, flag))
                {
                    return true;
                }
            }
            return false;
        }

        private bool EndHas(Entity edge, bool isEnd, CompositionFlags.General flag) {
            return EntityManager.TryGetComponent(edge, out Composition composition) &&
                EntityManager.TryGetComponent(isEnd ? composition.m_EndNode : composition.m_StartNode, out NetCompositionData nodeData) &&
                (nodeData.m_Flags.m_General & flag) != 0;
        }

        private static void ClearCrosswalkFlag(ref Upgraded upgraded, bool left) {
            if (left)
            {
                upgraded.m_Flags.m_Left &= ~CompositionFlags.Side.RemoveCrosswalk;
            }
            else
            {
                upgraded.m_Flags.m_Right &= ~CompositionFlags.Side.RemoveCrosswalk;
            }
        }

        private void SetUpgraded(Entity entity, Upgraded upgraded) {
            bool empty = upgraded.m_Flags.m_General == 0 && upgraded.m_Flags.m_Left == 0 && upgraded.m_Flags.m_Right == 0;
            if (empty)
            {
                if (EntityManager.HasComponent<Upgraded>(entity))
                {
                    EntityManager.RemoveComponent<Upgraded>(entity);
                }
            }
            else if (EntityManager.HasComponent<Upgraded>(entity))
            {
                EntityManager.SetComponentData(entity, upgraded);
            }
            else
            {
                EntityManager.AddComponentData(entity, upgraded);
            }
        }

        private void SetMarker<T>(Entity entity, T marker) where T : unmanaged, IComponentData {
            if (EntityManager.HasComponent<T>(entity))
            {
                EntityManager.SetComponentData(entity, marker);
            }
            else
            {
                EntityManager.AddComponentData(entity, marker);
            }
        }

        private void QueueRefresh(Entity node) {
            _refreshSystem.Queue(node);
            DynamicBuffer<ConnectedEdge> edges = EntityManager.GetBuffer<ConnectedEdge>(node, true);
            for (int i = 0; i < edges.Length; i++)
            {
                _refreshSystem.Queue(edges[i].m_Edge);
            }
        }
    }

    /// <summary>
    /// NON-STOCK: tags entities changed by <see cref="RampNodeSystem"/> as Updated at the start of the next frame's
    /// modification pipeline, so compositions, geometry and lanes are rebuilt with the new upgrade flags.
    /// </summary>
    public partial class RampNodeRefreshSystem : GameSystemBase
    {
        private readonly HashSet<Entity> _pending = new HashSet<Entity>();

        public void Queue(Entity entity) {
            _pending.Add(entity);
        }

        protected override void OnUpdate() {
            if (_pending.Count == 0)
            {
                return;
            }
            foreach (Entity entity in _pending)
            {
                if (EntityManager.Exists(entity) && !EntityManager.HasComponent<Deleted>(entity) && !EntityManager.HasComponent<Updated>(entity))
                {
                    EntityManager.AddComponent<Updated>(entity);
                }
            }
            _pending.Clear();
        }
    }

    internal static class RampEntityManagerExtensions
    {
        // EntityManager has no TryGetComponent in the game's Entities version
        public static bool TryGetComponent<T>(this EntityManager entityManager, Entity entity, out T component) where T : unmanaged, IComponentData {
            if (entityManager.HasComponent<T>(entity))
            {
                component = entityManager.GetComponentData<T>(entity);
                return true;
            }
            component = default;
            return false;
        }
    }
}

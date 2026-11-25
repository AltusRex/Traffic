﻿using Game.Common;
using Game.Net;
using Game.Prefabs;
using Traffic.Components;
using Traffic.Components.LaneConnections;
using Traffic.Components.PrioritySigns;
using Unity.Burst;
using Unity.Burst.Intrinsics;
using Unity.Collections;
using Unity.Entities;
using Unity.Mathematics;

namespace Traffic.Systems.ModCompatibility
{
    public partial class RoadBuilderCompatibilitySystem
    {
        /// <summary>
        /// Road Builder flags every instance of a road while its editor is open, and changes the
        /// road's composition outside the vanilla tool pipeline, so the usual connection sync
        /// never runs. Custom settings are only reset when they no longer match the current
        /// composition (lane missing, moved, or regrouped). Settings on roads whose lanes are
        /// unchanged, e.g. only props or decorations were edited, are kept. While the flag
        /// remains, the check repeats each frame, so a later lane change is still caught.
        /// </summary>
#if WITH_BURST
        [BurstCompile]
#endif
        private struct ResetTrafficSettings : IJobChunk
        {
            /// <summary>Lane position drift (m) still treated as the same lane.</summary>
            private const float PositionTolerance = 0.1f;

            [ReadOnly] public EntityTypeHandle entityTypeHandle;
            [ReadOnly] public ComponentTypeHandle<Node> nodeTypeHandle;
            [ReadOnly] public ComponentTypeHandle<Edge> edgeTypeHandle;
            [ReadOnly] public ComponentTypeHandle<ModifiedConnections> modifiedConnectionsTypeHandle;
            [ReadOnly] public ComponentTypeHandle<ModifiedPriorities> modifiedPrioritiesTypeHandle;
            [ReadOnly] public BufferTypeHandle<ModifiedLaneConnections> laneConnectionsTypeHandle;
            [ReadOnly] public BufferTypeHandle<LanePriority> lanePriorityTypeHandle;
            [ReadOnly] public ComponentLookup<Edge> edgeData;
            [ReadOnly] public ComponentLookup<Composition> compositionData;
            [ReadOnly] public ComponentLookup<NetCompositionData> netCompositionData;
            [ReadOnly] public BufferLookup<NetCompositionLane> netCompositionLaneBuffer;
            [ReadOnly] public BufferLookup<GeneratedConnection> generatedConnectionBuffer;

            public EntityCommandBuffer commandBuffer;

            public void Execute(in ArchetypeChunk chunk, int unfilteredChunkIndex, bool useEnabledMask, in v128 chunkEnabledMask)
            {
                NativeArray<Entity> entities = chunk.GetNativeArray(entityTypeHandle);

                if (chunk.Has(ref nodeTypeHandle))
                {
                    bool hasConnectionsTag = chunk.Has(ref modifiedConnectionsTypeHandle);
                    bool hasConnections = chunk.Has(ref laneConnectionsTypeHandle);
                    BufferAccessor<ModifiedLaneConnections> connectionsAccessor = hasConnections ? chunk.GetBufferAccessor(ref laneConnectionsTypeHandle) : default;

                    for (int i = 0; i < entities.Length; i++)
                    {
                        Entity entity = entities[i];
                        if (hasConnections && ConnectionsStillValid(entity, connectionsAccessor[i]))
                        {
                            continue;
                        }

                        Logger.Debug($"Resetting lane connections on node {entity}");
                        if (hasConnections)
                        {
                            commandBuffer.RemoveComponent<ModifiedLaneConnections>(entity);
                            commandBuffer.AddComponent<Updated>(entity);
                        }
                        if (hasConnectionsTag)
                        {
                            commandBuffer.RemoveComponent<ModifiedConnections>(entity);
                        }
                    }
                }
                else if (chunk.Has(ref edgeTypeHandle))
                {
                    bool hasPrioritiesTag = chunk.Has(ref modifiedPrioritiesTypeHandle);
                    bool hasPriorities = chunk.Has(ref lanePriorityTypeHandle);
                    NativeArray<Edge> edges = chunk.GetNativeArray(ref edgeTypeHandle);
                    BufferAccessor<LanePriority> prioritiesAccessor = hasPriorities ? chunk.GetBufferAccessor(ref lanePriorityTypeHandle) : default;

                    for (int i = 0; i < entities.Length; i++)
                    {
                        Entity entity = entities[i];
                        if (hasPriorities && PrioritiesStillValid(entity, prioritiesAccessor[i]))
                        {
                            continue;
                        }

                        Logger.Debug($"Resetting lane priorities on edge {entity}");
                        if (hasPriorities)
                        {
                            commandBuffer.RemoveComponent<LanePriority>(entity);
                            commandBuffer.AddComponent<Updated>(edges[i].m_Start);
                            commandBuffer.AddComponent<Updated>(edges[i].m_End);
                            commandBuffer.AddComponent<Updated>(entity);
                        }
                        if (hasPrioritiesTag)
                        {
                            commandBuffer.RemoveComponent<ModifiedPriorities>(entity);
                        }
                    }
                }
                else
                {
                    Logger.Debug("Unsupported chunk type!");
                }
            }

            private bool ConnectionsStillValid(Entity node, DynamicBuffer<ModifiedLaneConnections> connections)
            {
                if (connections.Length == 0)
                {
                    return false;
                }

                for (int i = 0; i < connections.Length; i++)
                {
                    ModifiedLaneConnections connection = connections[i];
                    if (IsRoundaboutAt(connection.edgeEntity, node) ||
                        !LaneMatches(connection.edgeEntity, connection.laneIndex, connection.carriagewayAndGroup, connection.lanePosition))
                    {
                        return false;
                    }

                    if (connection.modifiedConnections == Entity.Null ||
                        !generatedConnectionBuffer.TryGetBuffer(connection.modifiedConnections, out DynamicBuffer<GeneratedConnection> generated))
                    {
                        return false;
                    }

                    for (int j = 0; j < generated.Length; j++)
                    {
                        GeneratedConnection g = generated[j];
                        if (!LaneMatches(g.sourceEntity, g.laneIndexMap.x, g.carriagewayAndGroupIndexMap.xy, g.lanePositionMap.c0) ||
                            !LaneMatches(g.targetEntity, g.laneIndexMap.y, g.carriagewayAndGroupIndexMap.zw, g.lanePositionMap.c1))
                        {
                            return false;
                        }
                    }
                }
                return true;
            }

            /// <summary>
            /// Lane indices index the edge composition's NetCompositionLane buffer, matching
            /// TrafficDataMigrationSystem.ValidateLoadedDataJob.
            /// </summary>
            private bool LaneMatches(Entity edge, int laneIndex, int2 carriagewayAndGroup, float3 lanePosition)
            {
                if (!edgeData.HasComponent(edge) ||
                    !compositionData.TryGetComponent(edge, out Composition composition) ||
                    !netCompositionLaneBuffer.TryGetBuffer(composition.m_Edge, out DynamicBuffer<NetCompositionLane> lanes) ||
                    laneIndex < 0 || laneIndex >= lanes.Length)
                {
                    return false;
                }

                NetCompositionLane lane = lanes[laneIndex];
                if ((lane.m_Flags & (LaneFlags.Road | LaneFlags.BicyclesOnly | LaneFlags.Slave | LaneFlags.Track)) == 0)
                {
                    return false;
                }
                if (lane.m_Carriageway != carriagewayAndGroup.x || lane.m_Group != carriagewayAndGroup.y)
                {
                    return false;
                }
                return math.distancesq(lane.m_Position, lanePosition) <= PositionTolerance * PositionTolerance;
            }

            private bool IsRoundaboutAt(Entity edge, Entity node)
            {
                if (!edgeData.TryGetComponent(edge, out Edge edgeValue) || !compositionData.TryGetComponent(edge, out Composition composition))
                {
                    return false;
                }
                Entity nodeComposition = edgeValue.m_End.Equals(node) ? composition.m_EndNode : composition.m_StartNode;
                return netCompositionData.TryGetComponent(nodeComposition, out NetCompositionData data) &&
                    (data.m_Flags.m_General & CompositionFlags.General.Roundabout) != 0;
            }

            /// <summary>
            /// LanePriority.laneIndex is (NetCompositionLane.m_Index, m_Group, m_Carriageway),
            /// see GenerateHandles.GenerateLaneHandlesJob.
            /// </summary>
            private bool PrioritiesStillValid(Entity edge, DynamicBuffer<LanePriority> priorities)
            {
                if (priorities.Length == 0 ||
                    !compositionData.TryGetComponent(edge, out Composition composition) ||
                    !netCompositionLaneBuffer.TryGetBuffer(composition.m_Edge, out DynamicBuffer<NetCompositionLane> lanes))
                {
                    return false;
                }

                for (int i = 0; i < priorities.Length; i++)
                {
                    int3 index = priorities[i].laneIndex;
                    bool found = false;
                    for (int j = 0; j < lanes.Length; j++)
                    {
                        NetCompositionLane lane = lanes[j];
                        if (lane.m_Index == index.x && lane.m_Group == index.y && lane.m_Carriageway == index.z &&
                            (lane.m_Flags & LaneFlags.Road) != 0)
                        {
                            found = true;
                            break;
                        }
                    }
                    if (!found)
                    {
                        return false;
                    }
                }
                return true;
            }
        }
    }
}

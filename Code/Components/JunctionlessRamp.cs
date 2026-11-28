using Colossal.Serialization.Entities;
using Unity.Entities;

namespace Traffic.Components
{
    /// <summary>
    /// NON-STOCK: marks a node that the junctionless ramp system has set up, and what it changed there,
    /// so the change can be undone when the node stops qualifying.
    /// </summary>
    public struct JunctionlessRampNode : IComponentData, ISerializable
    {
        public bool removedTrafficLights;

        public void Serialize<TWriter>(TWriter writer) where TWriter : IWriter
        {
            writer.Write(1);//data version
            writer.Write(removedTrafficLights);
        }

        public void Deserialize<TReader>(TReader reader) where TReader : IReader
        {
            reader.Read(out int _);
            reader.Read(out removedTrafficLights);
        }
    }

    /// <summary>
    /// NON-STOCK: crosswalks the junctionless ramp system removed at this edge's start or end node.
    /// </summary>
    public struct JunctionlessRampEdge : IComponentData, ISerializable
    {
        public bool removedStartCrosswalk;
        public bool removedEndCrosswalk;

        public void Serialize<TWriter>(TWriter writer) where TWriter : IWriter
        {
            writer.Write(1);//data version
            writer.Write(removedStartCrosswalk);
            writer.Write(removedEndCrosswalk);
        }

        public void Deserialize<TReader>(TReader reader) where TReader : IReader
        {
            reader.Read(out int _);
            reader.Read(out removedStartCrosswalk);
            reader.Read(out removedEndCrosswalk);
        }
    }
}

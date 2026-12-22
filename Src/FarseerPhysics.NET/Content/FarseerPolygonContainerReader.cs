using System.IO;
using Ssit.CrossX2.FarseerPhysics.Common;

namespace Ssit.CrossX2.FarseerPhysics.Content
{
    /// <summary>
    /// Reads a <see cref="PolygonContainer"/> from the binary layout used by the Farseer content pipeline.
    /// </summary>
    public static class FarseerPolygonContainerReader
    {
        public static PolygonContainer Read(BinaryReader input, PolygonContainer existingInstance = null)
        {
            PolygonContainer paths = existingInstance ?? new PolygonContainer();

            int count = input.ReadInt32();
            for (int i = 0; i < count; i++)
            {
                string name = input.ReadString();
                bool closed = input.ReadBoolean();
                int vertsCount = input.ReadInt32();
                Vertices verts = new Vertices();
                for (int j = 0; j < vertsCount; j++)
                {
                    verts.Add(input.ReadVector2());
                }
                paths[name] = new Polygon(verts, closed);
            }

            return paths;
        }
    }
}

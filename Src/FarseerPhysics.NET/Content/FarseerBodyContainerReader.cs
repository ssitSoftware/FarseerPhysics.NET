using System.IO;
using Ssit.CrossX2.FarseerPhysics.Collision.Shapes;
using Ssit.CrossX2.FarseerPhysics.Common;
using Ssit.CrossX2.FarseerPhysics.Dynamics;

namespace Ssit.CrossX2.FarseerPhysics.Content
{
    /// <summary>
    /// Reads a <see cref="BodyContainer"/> from the binary layout used by the Farseer content pipeline.
    /// </summary>
    public static class FarseerBodyContainerReader
    {
        public static BodyContainer Read(BinaryReader input, BodyContainer existingInstance = null)
        {
            BodyContainer bodies = existingInstance ?? new BodyContainer();

            int count = input.ReadInt32();
            for (int i = 0; i < count; i++)
            {
                string name = input.ReadString();
                BodyTemplate body = new BodyTemplate
                    {
                    Mass = input.ReadSingle(),
                    BodyType = (BodyType)input.ReadInt32()
                };
                int fixtureCount = input.ReadInt32();
                for (int j = 0; j < fixtureCount; j++)
                {
                    FixtureTemplate fixture = new FixtureTemplate
                        {
                        Name = input.ReadString(),
                        Restitution = input.ReadSingle(),
                        Friction = input.ReadSingle()
                    };
                    ShapeType type = (ShapeType)input.ReadInt32();
                    switch (type)
                    {
                        case ShapeType.Circle:
                            {
                                float density = input.ReadSingle();
                                float radius = input.ReadSingle();
                                CircleShape circle = new CircleShape(radius, density);
                                circle.Position = input.ReadVector2();
                                fixture.Shape = circle;
                            } break;
                        case ShapeType.Polygon:
                            {
                                Vertices verts = new Vertices(Settings.MaxPolygonVertices);
                                float density = input.ReadSingle();
                                int verticeCount = input.ReadInt32();
                                for (int k = 0; k < verticeCount; k++)
                                {
                                    verts.Add(input.ReadVector2());
                                }
                                PolygonShape poly = new PolygonShape(verts, density);
                                poly.MassData.Centroid = input.ReadVector2();
                                fixture.Shape = poly;
                            } break;
                        case ShapeType.Edge:
                            {
                                EdgeShape edge = new EdgeShape(input.ReadVector2(), input.ReadVector2());
                                edge.HasVertex0 = input.ReadBoolean();
                                if (edge.HasVertex0)
                                {
                                    edge.Vertex0 = input.ReadVector2();
                                }
                                edge.HasVertex3 = input.ReadBoolean();
                                if (edge.HasVertex3)
                                {
                                    edge.Vertex3 = input.ReadVector2();
                                }
                                fixture.Shape = edge;
                            } break;
                        case ShapeType.Chain:
                            {
                                Vertices verts = new Vertices();
                                int verticeCount = input.ReadInt32();
                                for (int k = 0; k < verticeCount; k++)
                                {
                                    verts.Add(input.ReadVector2());
                                }
                                fixture.Shape = new ChainShape(verts);
                            } break;
                    }
                    body.Fixtures.Add(fixture);
                }
                bodies[name] = body;
            }
            return bodies;
        }
    }
}
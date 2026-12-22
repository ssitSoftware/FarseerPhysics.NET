using System.IO;
using System.Numerics;

namespace Ssit.CrossX2.FarseerPhysics.Content
{
    internal static class BinaryReaderExtensions
    {
        public static Vector2 ReadVector2(this BinaryReader input)
        {
            float x = input.ReadSingle();
            float y = input.ReadSingle();
            return new Vector2(x, y);
        }
    }
}

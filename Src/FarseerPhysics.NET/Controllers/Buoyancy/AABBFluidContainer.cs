using System.Numerics;
using Ssit.CrossX2.FarseerPhysics.Collision;

namespace Ssit.CrossX2.FarseerPhysics.Controllers.Buoyancy
{
    /// <summary>
    /// A still, rectangular area of fluid.
    /// </summary>
    public class AABBFluidContainer : IFluidContainer
    {
        public AABB AABB;

        public AABBFluidContainer(AABB aabb)
        {
            AABB = aabb;
        }

        public AABBFluidContainer(Vector2 min, Vector2 max)
        {
            AABB = new AABB(ref min, ref max);
        }

        public AABBFluidContainer(Vector2 center, float width, float height)
        {
            AABB = new AABB(center, width, height);
        }

        #region IFluidContainer Members

        public bool IsMoving
        {
            get { return false; }
        }

        public void GetAABB(out AABB aabb)
        {
            aabb = AABB;
        }

        public bool Contains(ref Vector2 point)
        {
            return AABB.Contains(ref point);
        }

        public void Update(float dt)
        {
            //do nothing
        }

        #endregion
    }
}

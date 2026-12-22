using System.Numerics;
using Ssit.CrossX2.FarseerPhysics.Collision;

namespace Ssit.CrossX2.FarseerPhysics.Controllers.Buoyancy
{
    /// <summary>
    /// Describes an area filled with fluid. Used by <see cref="FluidDragController"/>.
    /// </summary>
    public interface IFluidContainer
    {
        /// <summary>
        /// True while the surface of the fluid is moving. Sleeping bodies are woken up by a moving fluid.
        /// </summary>
        bool IsMoving { get; }

        /// <summary>
        /// Gets the bounds of the fluid. Only fixtures overlapping them are tested against the fluid.
        /// </summary>
        void GetAABB(out AABB aabb);

        /// <summary>
        /// Returns true if the world point is inside the fluid.
        /// </summary>
        bool Contains(ref Vector2 point);

        /// <summary>
        /// Advances the fluid. Called by <see cref="FluidDragController"/> once per world step.
        /// </summary>
        void Update(float dt);
    }
}

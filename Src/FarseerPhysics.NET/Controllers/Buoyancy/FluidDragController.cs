using System;
using System.Collections.Generic;
using System.Numerics;
using Ssit.CrossX2.FarseerPhysics.Collision;
using Ssit.CrossX2.FarseerPhysics.Collision.Shapes;
using Ssit.CrossX2.FarseerPhysics.Common;
using Ssit.CrossX2.FarseerPhysics.Dynamics;

namespace Ssit.CrossX2.FarseerPhysics.Controllers.Buoyancy
{
    /// <summary>
    /// FluidDragController applies fluid physics to the bodies within it.  Things like fluid drag and fluid density
    /// can be adjusted to give semi-realistic motion for bodies in fluid.
    /// 
    /// The FluidDragController does nothing to define or control the MOTION of the fluid itself. It simply knows
    /// how to apply fluid forces to the bodies it contains. The fluid is defined by an <see cref="IFluidContainer"/>.
    /// 
    /// For a very simple example of a fluid container see <see cref="AABBFluidContainer"/>. It represents still fluid
    /// in the shape of an AABB. The <see cref="WaveContainer"/> has a surface with moving waves.
    /// 
    /// All dynamic bodies that touch the fluid are affected. Use the category and group filters of the controller, or
    /// the ControllerFilter of a body, to exclude some of them. Only polygon and circle fixtures displace fluid, and
    /// sensors are ignored.
    /// </summary>
    public sealed class FluidDragController : Controller
    {
        private const int CircleSegments = 16;
        private const int EdgeSamples = 4;
        private const int SurfaceSearchIterations = 12;

        private static readonly Vector2[] _unitCircle = CreateUnitCircle();

        private readonly List<KeyValuePair<Fixture, Vertices>> _entered = new List<KeyValuePair<Fixture, Vertices>>();
        private readonly HashSet<Body> _bodies = new HashSet<Body>();
        private readonly Vertices _outline = new Vertices();
        private readonly Vertices _submerged = new Vertices();
        private HashSet<Fixture> _inFluid = new HashSet<Fixture>();
        private HashSet<Fixture> _nextInFluid = new HashSet<Fixture>();

        /// <summary>
        /// Initializes a new instance of the <see cref="FluidDragController"/> class.
        /// </summary>
        /// <param name="fluidContainer">An object that implements <see cref="IFluidContainer"/></param>
        /// <param name="density">Density of the fluid</param>
        /// <param name="linearDragCoefficient">Linear drag coefficient of the fluid</param>
        /// <param name="rotationalDragCoefficient">Rotational drag coefficient of the fluid</param>
        /// <param name="gravity">The direction gravity acts. Buoyancy force will act in opposite direction of gravity.</param>
        public FluidDragController(IFluidContainer fluidContainer, float density, float linearDragCoefficient,
                                   float rotationalDragCoefficient, Vector2 gravity)
            : base(ControllerType.FluidDragController)
        {
            FluidContainer = fluidContainer;
            Density = density;
            LinearDragCoefficient = linearDragCoefficient;
            AngularDragCoefficient = rotationalDragCoefficient;
            Gravity = gravity;
        }

        public delegate void EntryEventHandler(Fixture fixture, Vertices submergedVertices);

        /// <summary>
        /// Raised when a fixture enters the fluid. The vertices are the submerged part of the fixture in world space.
        /// </summary>
        public event EntryEventHandler? Entry;

        /// <summary>
        /// The fluid. It is updated by this controller, so don't share it between controllers.
        /// </summary>
        public IFluidContainer FluidContainer { get; private set; }

        /// <summary>
        /// Density of the fluid, in the same units as the density of shapes. Bodies with a lower density float, bodies with
        /// a higher density sink.
        /// </summary>
        public float Density { get; set; }

        /// <summary>
        /// Controls the linear drag that the fluid exerts on the bodies within it.  Use higher values will simulate thick fluid, like honey, lower values to
        /// simulate water-like fluids.
        /// </summary>
        public float LinearDragCoefficient { get; set; }

        /// <summary>
        /// Controls the rotational drag that the fluid exerts on the bodies within it. Use higher values will simulate thick fluid, like honey, lower values to
        /// simulate water-like fluids. 
        /// </summary>
        public float AngularDragCoefficient { get; set; }

        /// <summary>
        /// The gravity used to calculate buoyancy. Normally the same as the gravity of the world.
        /// </summary>
        public Vector2 Gravity { get; set; }

        public override void Update(float dt)
        {
            FluidContainer.Update(dt);

            _bodies.Clear();
            _nextInFluid.Clear();

            AABB aabb;
            FluidContainer.GetAABB(out aabb);
            World.QueryAABB(fixture =>
                                {
                                    _bodies.Add(fixture.Body);
                                    return true;
                                }, ref aabb);

            foreach (Body body in _bodies)
            {
                if (body.BodyType != BodyType.Dynamic || !IsActiveOn(body))
                    continue;

                if (!body.Awake && !FluidContainer.IsMoving)
                {
                    //Sleeping bodies stay in the fluid, so they don't enter it again when they wake up
                    foreach (Fixture fixture in body.FixtureList)
                    {
                        if (_inFluid.Contains(fixture))
                            _nextInFluid.Add(fixture);
                    }
                    continue;
                }

                ApplyFluid(body);
            }

            HashSet<Fixture> last = _inFluid;
            _inFluid = _nextInFluid;
            _nextInFluid = last;

            //Raised last, so handlers can safely change bodies and the fluid
            for (int i = 0; i < _entered.Count; i++)
            {
                if (Entry != null)
                    Entry(_entered[i].Key, _entered[i].Value);
            }
            _entered.Clear();
        }

        private void ApplyFluid(Body body)
        {
            Vector2 origin = body.Position;

            foreach (Fixture fixture in body.FixtureList)
            {
                if (!GetOutline(fixture))
                    continue;

                FindSubmergedPart(origin);

                float area = _submerged.GetArea();
                if (_submerged.Count < 3 || area < Settings.Epsilon)
                    continue;

                _nextInFluid.Add(fixture);
                if (Entry != null && !_inFluid.Contains(fixture))
                {
                    Vertices worldVertices = new Vertices(_submerged);
                    worldVertices.Translate(ref origin);
                    _entered.Add(new KeyValuePair<Fixture, Vertices>(fixture, worldVertices));
                }

                Vector2 centroid = origin + _submerged.GetCentroid();

                //Buoyancy
                if (!body.IgnoreGravity)
                    body.ApplyForce(-Gravity * body.GravityScale * Density * area, centroid);

                //Linear drag
                Vector2 velocity = body.GetLinearVelocityFromWorldPoint(centroid);
                body.ApplyForce(-LinearDragCoefficient * area * velocity, centroid);

                //Angular drag
                body.ApplyTorque(-body.Inertia / body.Mass * area * body.AngularVelocity * AngularDragCoefficient);
            }
        }

        /// <summary>
        /// Fills _outline with the outline of the fixture, relative to the position of the body.
        /// </summary>
        private bool GetOutline(Fixture fixture)
        {
            _outline.Clear();

            if (fixture.IsSensor)
                return false;

            Rot rotation = fixture.Body._xf.q;

            if (fixture.Shape.ShapeType == ShapeType.Polygon)
            {
                Vertices vertices = ((PolygonShape)fixture.Shape).Vertices;

                //Long edges are split so waves smaller than the edge are found
                for (int i = 0; i < vertices.Count; i++)
                {
                    Vector2 start = MathUtils.Mul(rotation, vertices[i]);
                    Vector2 end = MathUtils.Mul(rotation, vertices[vertices.NextIndex(i)]);

                    for (int j = 0; j < EdgeSamples; j++)
                        _outline.Add(Vector2.Lerp(start, end, (float)j / EdgeSamples));
                }
                return true;
            }

            if (fixture.Shape.ShapeType == ShapeType.Circle)
            {
                CircleShape circle = (CircleShape)fixture.Shape;
                Vector2 center = MathUtils.Mul(rotation, circle.Position);

                for (int i = 0; i < CircleSegments; i++)
                    _outline.Add(center + _unitCircle[i] * circle.Radius);
                return true;
            }

            return false;
        }

        /// <summary>
        /// Fills _submerged with the part of _outline that is in the fluid.
        /// </summary>
        private void FindSubmergedPart(Vector2 origin)
        {
            _submerged.Clear();

            Vector2 current = _outline[_outline.Count - 1];
            bool currentInFluid = IsInFluid(origin, current);

            for (int i = 0; i < _outline.Count; i++)
            {
                Vector2 next = _outline[i];
                bool nextInFluid = IsInFluid(origin, next);

                if (currentInFluid != nextInFluid)
                    _submerged.Add(FindSurface(origin, current, next, currentInFluid));

                if (nextInFluid)
                    _submerged.Add(next);

                current = next;
                currentInFluid = nextInFluid;
            }
        }

        private Vector2 FindSurface(Vector2 origin, Vector2 start, Vector2 end, bool startInFluid)
        {
            for (int i = 0; i < SurfaceSearchIterations; i++)
            {
                Vector2 middle = (start + end) * 0.5f;
                if (IsInFluid(origin, middle) == startInFluid)
                    start = middle;
                else
                    end = middle;
            }

            return (start + end) * 0.5f;
        }

        private bool IsInFluid(Vector2 origin, Vector2 point)
        {
            point += origin;
            return FluidContainer.Contains(ref point);
        }

        /// <summary>
        /// Creates a polygon with the same area as the unit circle.
        /// </summary>
        private static Vector2[] CreateUnitCircle()
        {
            Vector2[] points = new Vector2[CircleSegments];
            double step = 2 * Math.PI / CircleSegments;
            double radius = Math.Sqrt(step / Math.Sin(step));

            for (int i = 0; i < CircleSegments; i++)
                points[i] = new Vector2((float)(radius * Math.Cos(i * step)), (float)(radius * Math.Sin(i * step)));

            return points;
        }
    }
}

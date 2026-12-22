using System;
using System.Numerics;
using Ssit.CrossX2.FarseerPhysics.Collision;
using Ssit.CrossX2.FarseerPhysics.Common;

namespace Ssit.CrossX2.FarseerPhysics.Controllers.Buoyancy
{
    /// <summary>
    /// The WaveContainer simulates wave motion. It's driven by a mathematical algorithm (not physics) which dynamically 
    /// alters a polygonal shape to mimic waves.
    /// 
    /// The WaveContainer can be viewed as a rectangle shape but with the top of the rectangle broken into 
    /// multiple segments defined by a set of vertices. When the algorithm is operating, any disturbance in 
    /// the y-position of one of these vertices will cause a wave to ripple across the other vertices.
    /// 
    /// The Y axis points down: the surface is at Position.Y and the bottom at Position.Y + Height.
    /// 
    /// The speed and shape of the wave depend on a number of parameters and on the number of vertices used
    /// to define the surface of the water.
    /// 
    /// Use it with a <see cref="FluidDragController"/> to have fluid physics applied to any body that falls within the
    /// area. The controller updates the container. For water without physics call <see cref="Update"/> yourself.
    /// 
    /// The WaveContainer also implements some wave generator functionality. By default, the WaveContainer will
    /// just sit still until it is disturbed. The wave generator is simply a controlled means of disturbing the
    /// surface. It acts by moving the right-most vertex up and down at a rate defined by a combination of
    /// WaveGeneratorMax, WaveGeneratorMin, and WaveGeneratorStep.
    /// 
    /// You can visualize the wave generator by imagining a person holding a string that is attached to a wall. If 
    /// the person were to move their arm holding the string up and down to create a wave like motion in the string, they
    /// would be acting very similar to how the wave generator works.
    /// </summary>
    public class WaveContainer : IFluidContainer
    {
        private const float MovingThreshold = 0.001f;

        private AABB _aabb;
        private bool _goingUp = true;
        private float[] _currentWave;
        private float[] _previousWave;
        private float[] _resultWave;
        private float _nodeSpacing;
        private float _timePassed;
        private float _waveGeneratorOffset;

        /// <param name="position">Top left corner of the water at rest.</param>
        /// <param name="width">The width of the water.</param>
        /// <param name="height">The depth of the water.</param>
        /// <param name="nodeCount">Number of surface vertices. Zero or less uses four per unit of width.</param>
        public WaveContainer(Vector2 position, float width, float height, int nodeCount = 0)
        {
            if (nodeCount <= 0)
                nodeCount = (int)Math.Ceiling(width * 4) + 1;

            NodeCount = Math.Max(nodeCount, 3);
            Position = position;
            Width = width;
            Height = height;

            UpdateInterval = 1f / 30f;
            DampingCoefficient = .98f;

            XPosition = new float[NodeCount];
            _currentWave = new float[NodeCount];
            _previousWave = new float[NodeCount];
            _resultWave = new float[NodeCount];

            for (int i = 0; i < NodeCount; i++)
                XPosition[i] = MathHelper.Lerp(position.X, position.X + width, (float)i / (NodeCount - 1));

            _aabb = new AABB(position, position + new Vector2(width, height));
            _nodeSpacing = width / (NodeCount - 1);
        }

        /// <summary>
        /// The width of the wave area.
        /// </summary>
        public float Width { get; private set; }

        /// <summary>
        /// The height of the wave area. Best thought of as the depth of the water.
        /// </summary>
        public float Height { get; private set; }

        /// <summary>
        /// Top left position of wave area
        /// </summary>
        public Vector2 Position { get; private set; }

        /// <summary>
        /// How many vertices are used for the surface of the water. Determines, along with other parameters, the shape of the waves.
        /// </summary>
        public int NodeCount { get; private set; }

        /// <summary>
        /// The part of the wave height that is kept in each step of the algorithm. A value of 1 will cause any disturbance
        /// in the water surface to ripple forever. Lower values will cause the waves to smooth out more quickly.
        /// </summary>
        public float DampingCoefficient { get; set; }

        /// <summary>
        /// An array representing the current y-offset of each vertex from its rest position. The "rest" position is the same as the
        /// y-component of the "Position" property. Negative values are above it. These values can be used to visually represent the wave.
        /// The array instance changes from step to step, so read the property every time.
        /// </summary>
        public float[] YPosition
        {
            get { return _currentWave; }
        }

        /// <summary>
        /// An array of x positions of the vertices that make up the wave.
        /// This can be used to create the visuals for your wave.
        /// </summary>
        public float[] XPosition { get; private set; }

        /// <summary>
        /// The max offset that you want the wave generator to move the control vertex
        /// </summary>
        public float WaveGeneratorMax { get; set; }

        /// <summary>
        /// The min offset that you want the wave generator to move the control vertex
        /// </summary>
        public float WaveGeneratorMin { get; set; }

        /// <summary>
        /// How far the wave generator moves the control vertex in each step of the wave algorithm. Zero turns the generator off.
        /// </summary>
        public float WaveGeneratorStep { get; set; }

        /// <summary>
        /// Time in seconds between two steps of the wave algorithm. A wave travels one vertex per step, so lower values make faster waves.
        /// </summary>
        public float UpdateInterval { get; set; }

        /// <summary>
        /// Gets the world y-position of the water surface at the given world x-position.
        /// </summary>
        public float GetSurfaceY(float x)
        {
            float node = MathHelper.Clamp((x - Position.X) / _nodeSpacing, 0, NodeCount - 1);
            int index = Math.Min((int)node, NodeCount - 2);

            return Position.Y + MathHelper.Lerp(_currentWave[index], _currentWave[index + 1], node - index);
        }

        /// <summary>
        /// Create a disturbance in the water surface that will create waves. The disturbance created will "ripple" across
        /// the surface of the water based on the parameters that define the <see cref="WaveContainer"/>.
        /// Call it from <see cref="FluidDragController.Entry"/> to create waves when something falls in the water.
        /// </summary>
        /// <param name="x">The world x-position of the disturbance</param>
        /// <param name="offset">The amount to move the surface (negative values move it up, positive move it down)</param>
        /// <param name="radius">Distance from x where the disturbance fades to zero. It is never narrower than two vertices.</param>
        public void Disturb(float x, float offset, float radius = 0)
        {
            radius = Math.Max(radius, _nodeSpacing * 2);

            //The end vertices are fixed
            for (int i = 1; i < NodeCount - 1; i++)
            {
                float distance = Math.Abs(XPosition[i] - x);
                if (distance >= radius)
                    continue;

                float nodeOffset = offset * 0.5f * (1 + (float)Math.Cos(Math.PI * distance / radius));

                //Moving both states displaces the surface without giving it a velocity
                _currentWave[i] += nodeOffset;
                _previousWave[i] += nodeOffset;
            }

            IsMoving = true;
            UpdateAABB();
        }

        #region IFluidContainer Members

        public bool IsMoving { get; private set; }

        public void GetAABB(out AABB aabb)
        {
            aabb = _aabb;
        }

        public bool Contains(ref Vector2 point)
        {
            if (point.X < Position.X || point.X > Position.X + Width || point.Y > Position.Y + Height)
                return false;

            return point.Y >= GetSurfaceY(point.X);
        }

        /// <summary>
        /// Advances the wave algorithm. It does not run at the same speed as the physics simulator, but at its
        /// own speed set by <see cref="UpdateInterval"/>.
        /// </summary>
        public void Update(float dt)
        {
            if (UpdateInterval <= 0)
            {
                StepWave();
                return;
            }

            _timePassed += dt;
            while (_timePassed >= UpdateInterval)
            {
                _timePassed -= UpdateInterval;
                StepWave();
            }
        }

        #endregion

        private void StepWave()
        {
            for (int i = 1; i < NodeCount - 1; i++)
                _resultWave[i] = (_currentWave[i - 1] + _currentWave[i + 1] - _previousWave[i]) * DampingCoefficient;

            StepWaveGenerator();
            _resultWave[NodeCount - 1] = _waveGeneratorOffset;

            float[] oldest = _previousWave;
            _previousWave = _currentWave;
            _currentWave = _resultWave;
            _resultWave = oldest;

            IsMoving = false;
            for (int i = 0; i < NodeCount; i++)
            {
                if (Math.Abs(_currentWave[i] - _previousWave[i]) > MovingThreshold)
                {
                    IsMoving = true;
                    break;
                }
            }

            UpdateAABB();
        }

        private void StepWaveGenerator()
        {
            if (_goingUp)
            {
                if (_waveGeneratorOffset >= WaveGeneratorMax)
                    _goingUp = false;
                else
                    _waveGeneratorOffset += WaveGeneratorStep;
            }
            else
            {
                if (_waveGeneratorOffset <= WaveGeneratorMin)
                    _goingUp = true;
                else
                    _waveGeneratorOffset -= WaveGeneratorStep;
            }
        }

        private void UpdateAABB()
        {
            float min = float.MaxValue;
            for (int i = 0; i < NodeCount; i++)
                min = Math.Min(min, _currentWave[i]);

            _aabb.LowerBound.Y = Position.Y + min;
        }
    }
}

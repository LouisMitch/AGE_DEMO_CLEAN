using System;
using System.Collections.Generic;

namespace Ballistic.MSS
{
    // step bodies together in the same sim space
    public class SurfaceEnvironment
    {
        // proj and tgt in the same sim coords
        readonly List<SurfaceBody> m_Bodies = new List<SurfaceBody>();
        readonly SurfaceMassSpringSolver m_Solver;

        public IList<SurfaceBody> Bodies
        {
            get
            {
                return m_Bodies;
            }
        }
        public SurfaceMassSpringSolver Solver
        {
            get
            {
                return m_Solver;
            }
        }

        // use the supplied solver or make one
        public SurfaceEnvironment(SurfaceMassSpringSolver solver = null)
        {
            this.m_Solver = solver ?? new SurfaceMassSpringSolver();
        }

        // register a body once so all bodies step together
        public void AddBody(SurfaceBody body)
        {
            if (body == null)
            {
                throw new ArgumentNullException("body");
            }

            if (m_Bodies.Contains(body))
            {
                throw new ArgumentException("body is already in the sim", "body");
            }

            m_Bodies.Add(body);
        }

        // drop one body from the next solve
        public bool RemoveBody(SurfaceBody body)
        {
            return m_Bodies.Remove(body);
        }

        // remove all bodies from the env
        public void Clear()
        {
            m_Bodies.Clear();
        }

        // advance the shared solver by dt sim secs
        public void Step(double dt)
        {
            if (m_Bodies.Count == 0)
            {
                throw new InvalidOperationException("MSS sim has no bodies");
            }

            m_Solver.Step(m_Bodies, dt);
        }
    }
}

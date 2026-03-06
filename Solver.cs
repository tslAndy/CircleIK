using System.Numerics;

class Solver
{
    public Vector2[] points;
    public float[] seg_lens;

    private float[] cur_angles, targ_angles;
    private float ang_vel;

    private float max_rad;
    private Vector2 orig;

    public Solver(Vector2 orig, int n, float ang_vel)
    {
        this.orig = orig;
        this.ang_vel = ang_vel;

        float step_delta = 10.0f;
        float step = 50.0f + step_delta * n;

        points = new Vector2[n];
        for (int i = 0; i < n; i++)
            points[i] = orig + new Vector2(i * step - i * step_delta, 0);

        seg_lens = new float[n - 1];
        for (int i = 0; i < seg_lens.Length; i++)
            seg_lens[i] = step - i * step_delta;

        max_rad = seg_lens.Sum();

        cur_angles = new float[n - 1];
        targ_angles = new float[n - 1];
    }

    public void Set_Endpoint(Vector2 pos)
    {
        if (Vector2.DistanceSquared(points[0], pos) > max_rad * max_rad)
            pos = points[0] + Vector2.Normalize(pos - points[0]) * max_rad;
        points[^1] = pos;

        Fill_Angles(cur_angles);

        // one iteration sometimes not enough because of errors
        Solve();
        Solve();

        Fill_Angles(targ_angles);
    }

    private void Solve()
    {
        Resolve_Circles();
        Resolve_Errors();
        Resolve_Convex();
    }

    public void Update(float dt)
    {
        const float ang_threshold = 0.001f;

        for (int i = 0; i < targ_angles.Length; i++)
        {
            float delta = targ_angles[i] - cur_angles[i];

            if (MathF.Abs(delta) <= ang_threshold)
                continue;

            if (dt * ang_vel > MathF.Abs(delta))
                cur_angles[i] = targ_angles[i];
            else
                cur_angles[i] += dt * ang_vel * Math.Sign(delta);
        }

        Vector2 pos = orig;
        float ang = 0.0f;

        for (int i = 1; i < points.Length; i++)
        {
            ang += cur_angles[i - 1];
            points[i] = pos + Rotate(new Vector2(seg_lens[i - 1], 0.0f), ang);
            pos = points[i];
        }
    }

    private void Fill_Angles(float[] result)
    {
        Vector2 vec = new Vector2(1.0f, 0.0f);

        for (int i = 0; i < points.Length - 1; i++)
        {
            Vector2 dir = Vector2.Normalize(points[i + 1] - points[i]);
            float ang = Get_Angle(vec, dir);
            result[i] = ang;
            vec = dir;
        }
    }

    private static float Get_Angle(Vector2 a, Vector2 b)
    {
        float dot = Vector2.Dot(a, b);
        float cross = Vector2.Cross(a, b);
        float ang = MathF.Atan2(cross, dot);

        // Atan(y, x)
        // y = sin = cross 
        // x = cos = dot
        // направление определяется cross, т. к. только кросс зависит от порядка 
        return ang;
    }

    private static Vector2 Rotate(Vector2 vec, float ang)
    {
        float sin = MathF.Sin(ang);
        float cos = MathF.Cos(ang);
        return new Vector2(vec.X * cos - vec.Y * sin, vec.X * sin + vec.Y * cos);
    }


    private void Resolve_Circles()
    {
        bool sel_p1 = points[^1].X < points[0].X;

        for (int i = points.Length - 2; i >= 1; i--)
        {
            float rad_big = Vector2.Distance(points[0], points[i]);
            float rad_small = seg_lens[i];

            Intersection ist = Checker.Get_Intersection(points[0], rad_big, points[i + 1], rad_small);

            if (ist.count == 1)
            {
                points[i] = ist.p1;
                continue;
            }
            if (ist.count == 2)
            {
                // choosing first or second point defines right or left hand look for arm 
                points[i] = sel_p1 ? ist.p1 : ist.p2;
                continue;
            }

            // if big and small circles don't intersect, choose closest point to current on small circle 
            if (Vector2.DistanceSquared(points[0], points[i + 1]) > (rad_big + rad_small) * (rad_big + rad_small))
                points[i] = points[i + 1] - rad_small * Vector2.Normalize(points[i + 1] - points[i]);
            // if small circle inside of big one, choose most far point from current on small circle
            else
                points[i] = points[i + 1] + rad_small * Vector2.Normalize(points[i + 1] - points[i]);
        }
    }

    private void Resolve_Errors()
    {
        // there can be small errors, fix by reducing length 
        // first attempt was to choose intersection point closest to some point space (effector)
        // but this approach lead to self intersections
        for (int i = 0; i < points.Length - 1; i++)
        {
            float dst_sqr = Vector2.DistanceSquared(points[i], points[i + 1]);
            if (MathF.Abs(dst_sqr - seg_lens[i] * seg_lens[i]) > 0.01f)
                points[i + 1] = points[i] + Vector2.Normalize(points[i + 1] - points[i]) * seg_lens[i];
        }
    }

    private void Resolve_Convex()
    {
        bool sel_p1 = points[^1].X < points[0].X;

        // make arm look "convex" like
        // select sign for cross check (so right hand will be prefered on right from origin, and left on left)
        float t_sign = sel_p1 ? +1 : -1;
        for (int i = 1; i < points.Length - 1; i++)
        {
            Vector2 a = points[i - 1];
            Vector2 b = points[i];
            Vector2 c = points[i + 1];

            if (Vector2.Cross(b - a, c - a) * t_sign < 0)
                continue;

            Vector2 norm = Vector2.Normalize(c - a);
            norm = new Vector2(-norm.Y, norm.X);
            points[i] = a + Vector2.Reflect(b - a, norm);
        }
    }
}

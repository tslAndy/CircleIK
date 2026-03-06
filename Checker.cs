using System.Numerics;

static class Checker
{
    public static Intersection Get_Intersection(Vector2 pos_1, float rad_1, Vector2 pos_2, float rad_2)
    {
        Vector2 delta = pos_2 - pos_1;

        float a = -2 * delta.X;
        float b = -2 * delta.Y;
        float c = delta.X * delta.X + delta.Y * delta.Y + rad_1 * rad_1 - rad_2 * rad_2;

        Vector2 t = new Vector2(a, b);
        Vector2 om = t * c / (a * a + b * b);
        float om_len = MathF.Abs(c) / MathF.Sqrt(a * a + b * b);

        Intersection result = new Intersection { count = 0 };
        if (om_len > rad_1)
            return result;

        Vector2 n = t / MathF.Sqrt(a * a + b * b);
        Vector2 tang = new Vector2(-n.Y, n.X);

        float d = MathF.Sqrt(rad_1 * rad_1 - om_len * om_len);
        Vector2 p1 = om + tang * d;
        Vector2 p2 = om - tang * d;

        if (d < 0.001f)
            result.count = 1;
        else
            result.count = 2;

        // from equatations made on paper here should be plus sign 
        // but it works only if minus 
        // no idea why the fuck it happens
        result.p1 = pos_1 - p1;
        result.p2 = pos_1 - p2;
        return result;
    }
}


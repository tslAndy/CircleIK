using System.Numerics;
using Raylib_cs;

class Program
{

    public static void Main()
    {
        // // init values
        // Vector2 orig = new Vector2(600, 400);
        // int n = 6;
        // float step_delta = 10.0f;
        // float step = 50.0f + step_delta * n;
        //
        // Vector2[] points = new Vector2[n];
        // for (int i = 0; i < n; i++)
        //     points[i] = orig + new Vector2(i * step - i * step_delta, 0);
        //
        // float[] seg_lens = new float[n - 1];
        // for (int i = 0; i < seg_lens.Length; i++)
        //     seg_lens[i] = step - i * step_delta;
        //
        // float max_rad = seg_lens.Sum();

        const float DEG_2_RAD = 0.0174533f;

        int n = 6;
        float ang_vel = 180.0f * DEG_2_RAD;

        Solver solver = new Solver(new Vector2(600, 400), n, ang_vel);

        Raylib.InitWindow(1200, 800, "hello");
        while (!Raylib.WindowShouldClose())
        {
            if (Raylib.IsMouseButtonDown(MouseButton.Left))
                solver.Set_Endpoint(Raylib.GetMousePosition());
            solver.Update(Raylib.GetFrameTime());

            Raylib.BeginDrawing();
            Raylib.ClearBackground(Color.Black);

            for (int i = 0; i < solver.points.Length - 1; i++)
                Raylib.DrawCircleLinesV(solver.points[i], solver.seg_lens[i], Color.Gray);

            for (int i = 1; i < solver.points.Length - 1; i++)
                Raylib.DrawCircleLinesV(solver.points[0], Vector2.Distance(solver.points[i], solver.points[0]), Color.DarkGreen);

            for (int i = 0; i < solver.points.Length - 1; i++)
                Raylib.DrawLineEx(solver.points[i], solver.points[i + 1], 4.0f, Color.Red);

            for (int i = 0; i < solver.points.Length; i++)
                Raylib.DrawCircleV(solver.points[i], 5.0f, Color.Blue);

            Raylib.EndDrawing();
        }

        Raylib.CloseWindow();

    }
}

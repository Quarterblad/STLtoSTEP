using System;

namespace StlToStep
{
    internal static class EllipticalProfile
    {
        internal static bool Fit(double[] radii, double[] heights, out double centerR, out double centerZ,
            out double radialRadius, out double axialRadius)
        {
            centerR = centerZ = radialRadius = axialRadius = 0;
            double scaleR = 0, scaleZ = 0;
            for (int i = 1; i < radii.Length; ++i)
            {
                scaleR = Math.Max(scaleR, Math.Abs(radii[i] - radii[0]));
                scaleZ = Math.Max(scaleZ, Math.Abs(heights[i] - heights[0]));
            }
            if (scaleR == 0 || scaleZ == 0) return false;
            var system = new double[4, 5];
            var row = new double[4];
            for (int i = 0; i < radii.Length; ++i)
            {
                double x = (radii[i] - radii[0]) / scaleR, y = (heights[i] - heights[0]) / scaleZ;
                // Fit x² + A y² + B x + C y + D = 0 in scaled meridian coordinates.
                row[0] = y * y;
                row[1] = x;
                row[2] = y;
                row[3] = 1;
                for (int r = 0; r < 4; ++r)
                {
                    for (int c = 0; c < 4; ++c) system[r, c] += row[r] * row[c];
                    system[r, 4] -= row[r] * x * x;
                }
            }
            for (int c = 0; c < 4; ++c)
            {
                int pivot = c;
                for (int r = c + 1; r < 4; ++r)
                    if (Math.Abs(system[r, c]) > Math.Abs(system[pivot, c])) pivot = r;
                if (Math.Abs(system[pivot, c]) < 1e-10) return false;
                for (int k = c; k < 5; ++k)
                {
                    double swap = system[pivot, k];
                    system[pivot, k] = system[c, k];
                    system[c, k] = swap;
                }
                double diagonal = system[c, c];
                for (int k = c; k < 5; ++k) system[c, k] /= diagonal;
                for (int r = 0; r < 4; ++r)
                {
                    if (r == c) continue;
                    double factor = system[r, c];
                    for (int k = c; k < 5; ++k) system[r, k] -= factor * system[c, k];
                }
            }
            double a = system[0, 4], b = system[1, 4], z = system[2, 4], d = system[3, 4];
            if (!(a > 0)) return false;
            double x0 = -.5 * b, z0 = -.5 * z / a;
            double constant = x0 * x0 + a * z0 * z0 - d;
            if (!(constant > 0)) return false;
            centerR = radii[0] + x0 * scaleR;
            centerZ = heights[0] + z0 * scaleZ;
            radialRadius = Math.Sqrt(constant) * scaleR;
            axialRadius = Math.Sqrt(constant / a) * scaleZ;
            return centerR > radialRadius && radialRadius > 0 && axialRadius > 0;
        }
    }
}

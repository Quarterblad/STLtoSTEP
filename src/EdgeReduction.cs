using System;
using System.Collections.Generic;
using System.Threading;

namespace StlToStep
{
    internal static class EdgeReduction
    {
        internal static int Apply(Mesh mesh, List<Face>[] shells, FeatureGeometry geometry, CancellationToken token)
        {
            var owner = new int[mesh.Vertices.Length];
            int loopId = 0;
            foreach (var shell in shells)
                foreach (Face face in shell)
                {
                    if (face.Loops == null || face.Cylinder != null || face.Surface != null) continue;
                    foreach (int[] loop in face.Loops)
                    {
                        ++loopId;
                        foreach (int slot in loop)
                            if (slot < owner.Length) owner[slot] = loopId;
                    }
                }

            var ids = new Dictionary<int, int>();
            int removed = 0;
            foreach (var shell in shells)
                foreach (Face face in shell)
                {
                    if (face.Loops == null || face.Cylinder != null || face.Surface != null) continue;
                    token.ThrowIfCancellationRequested();
                    for (int i = 0; i < face.Loops.Count; ++i)
                    {
                        int[] loop = face.Loops[i];
                        int start = 0;
                        while (start < loop.Length &&
                            Join(mesh, owner, loop[(start + loop.Length - 1) % loop.Length], loop[start])) ++start;
                        if (start == loop.Length) continue;
                        List<int> reduced = null;
                        for (int j = 0; j < loop.Length;)
                        {
                            int first = loop[(start + j) % loop.Length];
                            int last = first, size = 1, key = first;
                            while (j + size < loop.Length)
                            {
                                int next = loop[(start + j + size) % loop.Length];
                                if (!Join(mesh, owner, last, next)) break;
                                last = next;
                                key = Math.Min(key, next);
                                ++size;
                            }
                            if (size > 1)
                            {
                                if (reduced == null)
                                {
                                    reduced = new List<int>();
                                    for (int k = 0; k < j; ++k) reduced.Add(loop[(start + k) % loop.Length]);
                                }
                                if (mesh.Twins[first] >= 0)
                                    for (int k = 0; k < size; ++k)
                                        key = Math.Min(key, mesh.Twins[loop[(start + j + k) % loop.Length]]);
                                int a = mesh.Start(first), b = mesh.End(last);
                                int edge;
                                if (!ids.TryGetValue(key, out edge))
                                {
                                    int[] path = MakePolyline(mesh, loop, start + j, size, a, b);
                                    edge = geometry.AddEdge(Math.Min(a, b), Math.Max(a, b), null, path);
                                    ids.Add(key, edge);
                                    removed += size - 1;
                                }
                                reduced.Add(geometry.Use(edge, a < b));
                            }
                            else if (reduced != null) reduced.Add(first);
                            j += size;
                        }
                        if (reduced != null) face.Loops[i] = reduced.ToArray();
                    }
                }
            return removed;
        }

        private static bool Join(Mesh mesh, int[] owner, int a, int b)
        {
            if (a >= owner.Length || b >= owner.Length) return false;
            int ta = mesh.Twins[a], tb = mesh.Twins[b];
            if (ta == -2 || tb == -2 || ((ta < 0) != (tb < 0))) return false;
            if (ta >= 0 && (owner[ta] == 0 || owner[ta] != owner[tb])) return false;
            Vec middle = mesh.Points[mesh.End(a)];
            Vec u = middle - mesh.Points[mesh.Start(a)], v = mesh.Points[mesh.End(b)] - middle;
            if (ta >= 0) return u.Dot(v) > -.5 * u.Length * v.Length;
            return u.Dot(v) > 0 && u.Cross(v).LengthSquared <= 1e-20 * u.LengthSquared * v.LengthSquared;
        }

        private static int[] MakePolyline(Mesh mesh, int[] loop, int start, int size, int a, int b)
        {
            Vec origin = mesh.Points[a], direction = mesh.Points[b] - origin;
            double lengthSquared = direction.LengthSquared, progress = 0;
            bool straight = true;
            for (int i = 0; i < size - 1; ++i)
            {
                Vec offset = mesh.Points[mesh.End(loop[(start + i) % loop.Length])] - origin;
                double along = offset.Dot(direction);
                if (along <= progress || along >= lengthSquared ||
                    offset.Cross(direction).LengthSquared > 1e-20 * lengthSquared * lengthSquared)
                {
                    straight = false;
                    break;
                }
                progress = along;
            }
            if (straight) return null;
            var points = new int[size + 1];
            points[0] = a;
            for (int i = 0; i < size; ++i) points[i + 1] = mesh.End(loop[(start + i) % loop.Length]);
            if (a > b) Array.Reverse(points);
            return points;
        }
    }
}

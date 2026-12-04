using System;
using System.Collections.Generic;
using System.Threading;

namespace StlToStep
{
    internal static class CollinearSeams
    {
        private struct Incident
        {
            internal int First, Second, Count;
        }

        private struct Triangle
        {
            internal int A, B, C;
            internal Triangle(int a, int b, int c) { A = a; B = b; C = c; }
            internal bool RotateTo(int a, int b, out int opposite)
            {
                if (A == a && B == b) { opposite = C; return true; }
                if (B == a && C == b) { opposite = A; return true; }
                if (C == a && A == b) { opposite = B; return true; }
                opposite = 0;
                return false;
            }
        }

        internal static Dictionary<int, int[]> Find(Mesh mesh, CancellationToken token)
        {
            var incident = new Dictionary<int, Incident>();
            var repairs = new Dictionary<int, int[]>();
            for (int slot = 0; slot < mesh.Twins.Length; ++slot)
            {
                if ((slot & 65535) == 0) token.ThrowIfCancellationRequested();
                if (mesh.Twins[slot] != -1) continue;
                Add(incident, mesh.Vertices[slot], slot);
                Add(incident, mesh.Vertices[Mesh.Next(slot)], slot);
            }
            var visited = new HashSet<int>();
            var vertices = new List<int>();
            var slots = new List<int>();
            foreach (var item in incident)
            {
                if (item.Value.Count != 2 || visited.Contains(item.Value.First) || visited.Contains(item.Value.Second)) continue;
                token.ThrowIfCancellationRequested();
                vertices.Clear();
                slots.Clear();
                int first = item.Key, vertex = first, slot = item.Value.First;
                bool closed = false;
                while (visited.Add(slot))
                {
                    vertices.Add(vertex);
                    slots.Add(slot);
                    int a = mesh.Vertices[slot], b = mesh.Vertices[Mesh.Next(slot)];
                    vertex = a == vertex ? b : a;
                    if (vertex == first) { closed = true; break; }
                    var next = incident[vertex];
                    if (next.Count != 2) break;
                    slot = next.First == slot ? next.Second : next.First;
                }
                if (closed && vertices.Count >= 3)
                    OfferRepair(mesh, vertices, slots, repairs);
            }
            return repairs;
        }

        private static void Add(Dictionary<int, Incident> map, int vertex, int slot)
        {
            Incident value;
            map.TryGetValue(vertex, out value);
            if (value.Count == 0) value.First = slot;
            else if (value.Count == 1) value.Second = slot;
            ++value.Count;
            map[vertex] = value;
        }

        private static void OfferRepair(Mesh mesh, List<int> vertices, List<int> slots,
            Dictionary<int, int[]> repairs)
        {
            int count = vertices.Count;
            int longest = 0;
            double lengthSquared = 0;
            for (int i = 0; i < count; ++i)
            {
                double length = (mesh.Points[vertices[(i + 1) % count]] - mesh.Points[vertices[i]]).LengthSquared;
                if (length <= lengthSquared) continue;
                longest = i;
                lengthSquared = length;
            }
            if (lengthSquared == 0) return;
            int first = vertices[(longest + 1) % count];
            Vec start = mesh.Points[first];
            Vec direction = mesh.Points[vertices[longest]] - start;
            double before = 0;
            for (int i = 0; i < count - 2; ++i)
            {
                Vec point = mesh.Points[vertices[(longest + 2 + i) % count]] - start;
                double along = point.Dot(direction) / lengthSquared;
                if (along <= before || along >= 1 ||
                    point.Cross(direction).LengthSquared > lengthSquared * lengthSquared * 1e-26) return;
                before = along;
            }
            var middle = new int[count - 2];
            for (int i = 0; i < middle.Length; ++i) middle[i] = vertices[(longest + 2 + i) % count];
            int slot = slots[longest];
            if (mesh.Vertices[slot] != first) Array.Reverse(middle);
            repairs.Add(slot, middle);
        }

        internal static void Split(Mesh mesh, Dictionary<int, int[]> repairs, CancellationToken token)
        {
            int total = mesh.Count;
            foreach (int[] middle in repairs.Values) total = checked(total + middle.Length);
            var indices = new int[checked(total * 3)];
            var normals = new Vec[total];
            var pieces = new List<Triangle>();
            int destination = 0;
            for (int i = 0; i < mesh.Count; ++i)
            {
                if ((i & 16383) == 0) token.ThrowIfCancellationRequested();
                int slot = i * 3;
                pieces.Clear();
                pieces.Add(new Triangle(mesh.Vertices[slot], mesh.Vertices[slot + 1], mesh.Vertices[slot + 2]));
                for (int side = slot; side < slot + 3; ++side)
                {
                    int[] middle;
                    if (!repairs.TryGetValue(side, out middle)) continue;
                    int a = mesh.Vertices[side], b = mesh.Vertices[Mesh.Next(side)];
                    for (int j = 0; j < pieces.Count; ++j)
                    {
                        int opposite;
                        if (!pieces[j].RotateTo(a, b, out opposite)) continue;
                        pieces[j] = new Triangle(a, middle[0], opposite);
                        for (int k = 1; k < middle.Length; ++k)
                            pieces.Add(new Triangle(middle[k - 1], middle[k], opposite));
                        pieces.Add(new Triangle(middle[middle.Length - 1], b, opposite));
                        break;
                    }
                }
                foreach (Triangle part in pieces)
                {
                    int d = destination * 3;
                    indices[d] = part.A;
                    indices[d + 1] = part.B;
                    indices[d + 2] = part.C;
                    normals[destination++] = mesh.Normals[i];
                }
            }
            if (destination != total) throw new InvalidOperationException("Не удалось согласовать рёбра STL.");
            mesh.Vertices = indices;
            mesh.Normals = normals;
        }
    }
}

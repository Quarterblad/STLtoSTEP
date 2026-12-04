using System;
using System.Collections.Generic;
using System.Threading;

namespace StlToStep
{
    internal sealed class RevolutionFitter
    {
        private struct Slab
        {
            internal double Low, High;
            internal bool Valid;
        }

        private sealed class Ring
        {
            internal Vec Center;
            internal double Height, Radius;
            internal Band Below, Above;
            internal bool Branch;
            internal int PointA, PointB, EdgeA, EdgeB;
            internal bool Written;
            internal Face Planar;
            internal int PlanarLoop;
            internal bool PlaneForward;
        }

        private sealed class Band
        {
            internal Ring Low, High;
            internal int[] Triangles;
            internal bool LowForward;
            internal Candidate Candidate;
        }

        private sealed class Candidate
        {
            internal FittedSurface Surface;
            internal List<Band> Chain;
            internal int First, Last;
            internal bool Enabled = true;
            internal Band Bottom { get { return Chain[First]; } }
            internal Band Top { get { return Chain[Last]; } }
        }

        private readonly Mesh mesh;
        private readonly List<Face>[] faces;
        private readonly int[] patch;
        private readonly bool[] covered;
        private readonly FeatureGeometry geometry;
        private readonly double tolerance, fitPrecision;
        private readonly bool continuous;
        private readonly CancellationToken token;
        private Vec axis, radial, tangent;

        internal RevolutionFitter(Mesh mesh, List<Face>[] faces, int[] patch, bool[] covered,
            FeatureGeometry geometry, double tolerance, bool continuous, CancellationToken token)
        {
            this.mesh = mesh;
            this.faces = faces;
            this.patch = patch;
            this.covered = covered;
            this.geometry = geometry;
            this.tolerance = tolerance;
            this.continuous = continuous;
            this.fitPrecision = Math.Min(.0002, tolerance * .2);
            this.token = token;
        }

        internal void Fit()
        {
            FitAxis(new Vec(0, 0, 1));
            FitAxis(new Vec(1, 0, 0));
            FitAxis(new Vec(0, 1, 0));
        }

        private void FitAxis(Vec direction)
        {
            axis = direction;
            radial = axis.Perpendicular();
            tangent = axis.Cross(radial);
            var slabs = new Slab[mesh.Count];
            Work.Blocks(mesh.Count, 16384, token, (first, last) =>
            {
                for (int t = first; t < last; ++t)
                {
                    if (covered[t] || !mesh.Shells[mesh.ShellOf[t] - 1].Orientable) continue;
                    int slot = t * 3;
                    double a = mesh.Points[mesh.Vertices[slot]].Dot(axis);
                    double b = mesh.Points[mesh.Vertices[slot + 1]].Dot(axis);
                    double c = mesh.Points[mesh.Vertices[slot + 2]].Dot(axis);
                    double low = Math.Min(a, Math.Min(b, c)), high = Math.Max(a, Math.Max(b, c));
                    slabs[t] = new Slab { Low = low, High = high, Valid = high > low && (a == b || a == c || b == c) };
                }
            });
            var bands = new List<Band>();
            var rings = new Dictionary<int, Ring>();
            var seen = new bool[mesh.Count];
            var triangles = new List<int>();
            var lowEdges = new List<int>();
            var highEdges = new List<int>();
            for (int t = 0; t < mesh.Count; ++t)
            {
                if ((t & 8191) == 0) token.ThrowIfCancellationRequested();
                if (seen[t] || !slabs[t].Valid) continue;
                Slab slab = slabs[t];
                triangles.Clear();
                lowEdges.Clear();
                highEdges.Clear();
                triangles.Add(t);
                seen[t] = true;
                bool open = false;
                for (int j = 0; j < triangles.Count; ++j)
                {
                    int slot = triangles[j] * 3;
                    for (int e = slot; e < slot + 3; ++e)
                    {
                        int twin = mesh.Twins[e];
                        if (twin >= 0)
                        {
                            int neighbor = twin / 3;
                            Slab other = slabs[neighbor];
                            if (other.Valid && other.Low == slab.Low && other.High == slab.High)
                            {
                                if (!seen[neighbor]) { seen[neighbor] = true; triangles.Add(neighbor); }
                                continue;
                            }
                        }
                        double a = mesh.Points[mesh.Start(e)].Dot(axis), b = mesh.Points[mesh.End(e)].Dot(axis);
                        if (a == slab.Low && b == slab.Low) lowEdges.Add(e);
                        else if (a == slab.High && b == slab.High) highEdges.Add(e);
                        else open = true;
                    }
                }
                if (open || lowEdges.Count < 12 || highEdges.Count < 12) continue;
                Ring low = GetRing(lowEdges, slab.Low, rings, slabs, false);
                Ring high = GetRing(highEdges, slab.High, rings, slabs, true);
                if (low == null || high == null || !Coaxial(low, high)) continue;
                var band = new Band { Low = low, High = high, Triangles = triangles.ToArray(), LowForward = Forward(low, lowEdges) };
                if (low.Above != null) low.Branch = true;
                else low.Above = band;
                if (high.Below != null) high.Branch = true;
                else high.Below = band;
                bands.Add(band);
            }
            if (bands.Count == 0) return;
            FindPlanarBounds(rings);
            var candidates = new List<Candidate>();
            foreach (Band band in bands)
            {
                if (band.Low.Branch || band.High.Branch ||
                    (band.Low.Below != null && !band.Low.Below.Low.Branch)) continue;
                var chain = new List<Band>();
                Band next = band;
                while (next != null && !next.High.Branch)
                {
                    chain.Add(next);
                    next = next.High.Above;
                }
                FitChain(chain, candidates);
            }
            Select(candidates);
            Apply(candidates);
        }

        private static bool Coaxial(Ring a, Ring b, double error, Vec direction)
        {
            return (b.Center - a.Center - direction * (b.Height - a.Height)).Length <= error;
        }

        private bool Coaxial(Ring a, Ring b) { return Coaxial(a, b, fitPrecision, axis); }

        private Ring GetRing(List<int> edges, double height, Dictionary<int, Ring> rings, Slab[] slabs, bool high)
        {
            int key = RingKey(edges);
            if (key < 0) return null;
            Ring result;
            if (rings.TryGetValue(key, out result)) return result;
            // A band boundary must face a planar cap or the next axial slab, without mixed side contacts.
            foreach (int edge in edges)
            {
                int twin = mesh.Twins[edge];
                if (twin < 0) return null;
                Slab other = slabs[twin / 3];
                if (other.Valid && (high ? other.Low != height : other.High != height)) return null;
            }
            result = FitRing(edges, height);
            rings.Add(key, result);
            return result;
        }

        private Ring FitRing(List<int> edges, double height)
        {
            Vec anchor = mesh.Points[mesh.Start(edges[0])];
            Vec mean = new Vec();
            foreach (int edge in edges) mean += mesh.Points[mesh.Start(edge)] - anchor;
            mean = anchor + mean * (1.0 / edges.Count);
            double xx = 0, yy = 0, xy = 0, xr = 0, yr = 0;
            var successor = new Dictionary<int, int>(edges.Count);
            foreach (int edge in edges)
            {
                int start = mesh.Start(edge);
                if (successor.ContainsKey(start)) return null;
                successor.Add(start, mesh.End(edge));
                Vec delta = mesh.Points[start] - mean;
                double x = delta.Dot(radial), y = delta.Dot(tangent), r = .5 * (x * x + y * y);
                xx += x * x;
                yy += y * y;
                xy += x * y;
                xr += x * r;
                yr += y * r;
            }
            double determinant = xx * yy - xy * xy;
            if (determinant <= 1e-8 * xx * yy) return null;
            Vec center = mean + radial * ((xr * yy - yr * xy) / determinant)
                + tangent * ((yr * xx - xr * xy) / determinant);
            double radius = 0;
            foreach (int vertex in successor.Keys) radius += (mesh.Points[vertex] - center).Length;
            radius /= successor.Count;
            if (radius <= 4 * fitPrecision) return null;
            double error = Math.Min(fitPrecision, radius * .001);
            double winding = 0;
            double sign = 0;
            int first = mesh.Start(edges[0]), current = first;
            for (int i = 0; i < edges.Count; ++i)
            {
                int next;
                if (!successor.TryGetValue(current, out next) || (next == first && i != edges.Count - 1)) return null;
                Vec a = mesh.Points[current] - center, b = mesh.Points[next] - center;
                if (Math.Abs(a.Length - radius) > error) return null;
                double turn = Math.Atan2(axis.Dot(a.Cross(b)), a.Dot(b));
                if (sign == 0) sign = Math.Sign(turn);
                if (turn * sign <= 1e-9 || Math.Abs(turn) >= Math.PI * .5) return null;
                winding += turn;
                current = next;
            }
            if (current != first || Math.Abs(Math.Abs(winding) - 2 * Math.PI) > 1e-6) return null;
            return new Ring { Center = center, Height = height, Radius = radius };
        }

        private int RingKey(IEnumerable<int> loop)
        {
            int key = int.MaxValue;
            foreach (int edge in loop)
            {
                if (edge >= mesh.Twins.Length || mesh.Twins[edge] < 0) return -1;
                key = Math.Min(key, Math.Min(edge, mesh.Twins[edge]));
            }
            return key;
        }

        private bool Forward(Ring ring, IEnumerable<int> edges)
        {
            double signed = 0;
            foreach (int edge in edges)
                signed += axis.Dot((mesh.Points[mesh.Start(edge)] - ring.Center).Cross(mesh.Points[mesh.End(edge)] - ring.Center));
            return signed > 0;
        }

        private void FindPlanarBounds(Dictionary<int, Ring> rings)
        {
            foreach (var shell in faces)
                foreach (Face face in shell)
                {
                    if (face.Loops == null || face.Cylinder != null || face.Surface != null ||
                        Math.Abs(mesh.Normal(face.Seed).Dot(axis)) < 1 - 1e-10) continue;
                    for (int i = 0; i < face.Loops.Count; ++i)
                    {
                        int[] loop = face.Loops[i];
                        Ring ring;
                        if (loop.Length < 12 || !rings.TryGetValue(RingKey(loop), out ring) || ring == null) continue;
                        bool onRing = true;
                        foreach (int slot in loop)
                        {
                            Vec point = mesh.Points[mesh.Start(slot)];
                            if (Math.Abs(point.Dot(axis) - ring.Height) > fitPrecision ||
                                Math.Abs((point - ring.Center).Length - ring.Radius) > fitPrecision)
                            { onRing = false; break; }
                        }
                        if (!onRing) continue;
                        ring.Planar = face;
                        ring.PlanarLoop = i;
                        ring.PlaneForward = Forward(ring, loop);
                    }
                }
        }

        private void FitChain(List<Band> chain, List<Candidate> candidates)
        {
            int first = 0;
            while (first < chain.Count)
            {
                token.ThrowIfCancellationRequested();
                Ring a = chain[first].Low, b = chain[first].High;
                FittedSurface line = FitLine(a, b);
                int last = Extend(chain, first, first - 1, line);
                var best = new Candidate { Surface = line, Chain = chain, First = first, Last = last };
                if (last < first || !MatchesMesh(best)) best = null;

                int available = chain.Count - first;
                for (int length = 2; length <= available; length *= 2)
                {
                    int end = first + length - 1;
                    FittedSurface torus = FitTorus(a, chain[first + (length - 1) / 2].High, chain[end].High);
                    if (torus == null) continue;
                    int fit = Extend(chain, first, first - 1, torus);
                    if (fit < end || (best != null && fit <= best.Last)) continue;
                    var candidate = new Candidate { Surface = torus, Chain = chain, First = first, Last = fit };
                    if (!MatchesMesh(candidate)) continue;
                    best = candidate;
                    if (fit == chain.Count - 1) break;
                }
                if (continuous && (best == null || best.Last != chain.Count - 1))
                {
                    for (int length = 4; length <= available; length = Math.Min(available, length * 2))
                    {
                        FittedSurface ellipse = FitEllipse(chain, first, length);
                        if (ellipse != null)
                        {
                            int lastEllipse = Extend(chain, first, first - 1, ellipse);
                            if (lastEllipse >= first + length - 1 && (best == null || lastEllipse > best.Last))
                            {
                                var candidate = new Candidate { Surface = ellipse, Chain = chain, First = first, Last = lastEllipse };
                                if (MatchesMesh(candidate)) best = candidate;
                                if (best != null && best.Last == chain.Count - 1) break;
                            }
                        }
                        if (length == available) break;
                    }
                }
                if (best == null) { ++first; continue; }
                for (int i = first; i <= best.Last; ++i) chain[i].Candidate = best;
                candidates.Add(best);
                first = best.Last + 1;
            }
        }

        private int Extend(List<Band> chain, int first, int through, FittedSurface surface)
        {
            Ring origin = chain[first].Low;
            int last = through;
            while (last + 1 < chain.Count && Matches(chain[last + 1], surface, origin)) ++last;
            return last;
        }

        private bool Matches(Band band, FittedSurface surface, Ring origin)
        {
            Ring end = band.High;
            return Coaxial(origin, end) && surface.Error(end.Center + radial * end.Radius) <= fitPrecision;
        }

        private FittedSurface FitLine(Ring a, Ring b)
        {
            double change = b.Radius - a.Radius;
            double slope = Math.Abs(change) <= fitPrecision ? 0 : change / (b.Height - a.Height);
            return new FittedSurface { Kind = slope == 0 ? SurfaceKind.Cylinder : SurfaceKind.Cone,
                Center = a.Center, Axis = slope < 0 ? axis * -1 : axis, Radial = radial,
                Radius = a.Radius, Parameter = Math.Abs(slope) };
        }

        private FittedSurface FitTorus(Ring a, Ring b, Ring c)
        {
            if (!Coaxial(a, b) || !Coaxial(a, c)) return null;
            double bx = b.Radius - a.Radius, by = b.Height - a.Height;
            double cx = c.Radius - a.Radius, cy = c.Height - a.Height;
            double determinant = bx * cy - by * cx;
            double bb = bx * bx + by * by, cc = cx * cx + cy * cy;
            if (Math.Abs(determinant) <= .005 * Math.Sqrt(bb * cc)) return null;
            double x = .5 * (bb * cy - cc * by) / determinant;
            double y = .5 * (bx * cc - cx * bb) / determinant;
            double major = a.Radius + x, minor = Math.Sqrt(x * x + y * y);
            if (minor <= 4 * fitPrecision || major <= minor || minor > 100 * Math.Sqrt(cc)) return null;
            return new FittedSurface { Kind = SurfaceKind.Torus, Center = a.Center + axis * y,
                Axis = axis, Radial = radial, Radius = major, Parameter = minor };
        }

        private FittedSurface FitEllipse(List<Band> chain, int first, int length)
        {
            Ring start = chain[first].Low;
            int samples = Math.Min(9, length + 1);
            var radii = new double[samples];
            var heights = new double[samples];
            radii[0] = start.Radius;
            heights[0] = start.Height;
            for (int i = 1; i < samples; ++i)
            {
                Ring ring = chain[first + i * length / (samples - 1) - 1].High;
                if (!Coaxial(start, ring)) return null;
                radii[i] = ring.Radius;
                heights[i] = ring.Height;
            }
            double radius, height, radialRadius, axialRadius;
            if (!EllipticalProfile.Fit(radii, heights, out radius, out height, out radialRadius, out axialRadius) ||
                Math.Min(radialRadius, axialRadius) <= 4 * fitPrecision ||
                radialRadius > axialRadius * 20 || axialRadius > radialRadius * 20) return null;
            var surface = new FittedSurface { Kind = SurfaceKind.Ellipse, Center = start.Center + axis * (height - start.Height),
                Axis = axis, Radial = radial, Radius = radius, Parameter = radialRadius, AxialRadius = axialRadius };
            double arc = surface.MeridianParameter(chain[first + length - 1].High.Center +
                radial * chain[first + length - 1].High.Radius) - surface.MeridianParameter(start.Center + radial * start.Radius);
            arc = Math.Atan2(Math.Sin(arc), Math.Cos(arc));
            return Math.Abs(arc) >= .25 ? surface : null;
        }

        private bool MatchesMesh(Candidate candidate)
        {
            FittedSurface surface = candidate.Surface;
            int sign = 0;
            for (int i = candidate.First; i <= candidate.Last; ++i)
            {
                foreach (int t in candidate.Chain[i].Triangles)
                {
                    int slot = t * 3;
                    Vec a = mesh.Points[mesh.Vertices[slot]], b = mesh.Points[mesh.Vertices[slot + 1]],
                        c = mesh.Points[mesh.Vertices[slot + 2]];
                    Vec center = (a + b + c) * (1.0 / 3);
                    double orientation = surface.Normal(center).Dot(mesh.Normal(t));
                    if (sign == 0) sign = Math.Sign(orientation);
                    if (orientation * sign < .7 || surface.Error(a) > fitPrecision * 2 ||
                        surface.Error(b) > fitPrecision * 2 || surface.Error(c) > fitPrecision * 2 ||
                        surface.Error((a + b) * .5) > tolerance || surface.Error((a + c) * .5) > tolerance ||
                        surface.Error((b + c) * .5) > tolerance || surface.Error(center) > tolerance)
                        return false;
                }
            }
            surface.Outward = sign > 0;
            return true;
        }

        private void Select(List<Candidate> candidates)
        {
            if (candidates.Count == 0) return;
            var existing = new int[mesh.Count + 1];
            for (int t = 0; t < mesh.Count; ++t)
                if (!covered[t]) ++existing[patch[t]];
            var selected = new int[existing.Length];
            bool changed;
            do
            {
                token.ThrowIfCancellationRequested();
                Array.Clear(selected, 0, selected.Length);
                foreach (Candidate candidate in candidates)
                    if (candidate.Enabled)
                        for (int i = candidate.First; i <= candidate.Last; ++i)
                            foreach (int t in candidate.Chain[i].Triangles) ++selected[patch[t]];
                changed = false;
                foreach (Candidate candidate in candidates)
                {
                    if (!candidate.Enabled) continue;
                    if (!Supported(candidate.Bottom.Low, candidate.Bottom.Low.Below) ||
                        !Supported(candidate.Top.High, candidate.Top.High.Above) ||
                        CutsFace(candidate, existing, selected))
                    {
                        candidate.Enabled = false;
                        changed = true;
                    }
                }
            }
            while (changed);
        }

        private static bool Supported(Ring ring, Band neighbor)
        {
            return ring.Planar != null || (neighbor != null && neighbor.Candidate != null && neighbor.Candidate.Enabled);
        }

        private bool CutsFace(Candidate candidate, int[] existing, int[] selected)
        {
            for (int i = candidate.First; i <= candidate.Last; ++i)
                foreach (int t in candidate.Chain[i].Triangles)
                    if (selected[patch[t]] != existing[patch[t]]) return true;
            return false;
        }

        private void Apply(List<Candidate> candidates)
        {
            var removed = new HashSet<int>();
            var replacement = new List<Face>();
            foreach (Candidate candidate in candidates)
            {
                if (!candidate.Enabled) continue;
                for (int i = candidate.First; i <= candidate.Last; ++i)
                    foreach (int t in candidate.Chain[i].Triangles)
                    {
                        covered[t] = true;
                        removed.Add(patch[t] - 1);
                    }
                Ring low = candidate.Bottom.Low, high = candidate.Top.High;
                WriteRing(low);
                WriteRing(high);
                FittedSurface surface = candidate.Surface;
                surface.Id = geometry.Surfaces.Count;
                geometry.Surfaces.Add(surface);
                int seamA = Meridian(surface, low, high, true);
                int seed = candidate.Bottom.Triangles[0];
                bool forward = candidate.Bottom.LowForward;
                if (continuous)
                    replacement.Add(MakeFace(surface, seed, forward, new[]
                    {
                        geometry.Use(low.EdgeA, true), geometry.Use(low.EdgeB, true), geometry.Use(seamA, true),
                        geometry.Use(high.EdgeB, false), geometry.Use(high.EdgeA, false), geometry.Use(seamA, false)
                    }));
                else
                {
                    int seamB = Meridian(surface, low, high, false);
                    replacement.Add(MakeHalf(surface, seed, forward, low.EdgeA, high.EdgeA, seamA, seamB));
                    replacement.Add(MakeHalf(surface, seed, forward, low.EdgeB, high.EdgeB, seamB, seamA));
                }
            }
            if (removed.Count == 0) return;
            foreach (var shell in faces) shell.RemoveAll(face => face.Cylinder == null && face.Surface == null && removed.Contains(face.Seed));
            foreach (Face face in replacement) faces[mesh.ShellOf[face.Seed] - 1].Add(face);
        }

        private void WriteRing(Ring ring)
        {
            if (ring.Written) return;
            ring.Written = true;
            ring.PointA = geometry.AddPoint(ring.Center + radial * ring.Radius);
            ring.PointB = geometry.AddPoint(ring.Center - radial * ring.Radius);
            var arc = new FittedArc { Center = ring.Center, Axis = axis, Radial = radial, Radius = ring.Radius };
            ring.EdgeA = geometry.AddEdge(ring.PointA, ring.PointB, arc);
            ring.EdgeB = geometry.AddEdge(ring.PointB, ring.PointA, arc);
            if (ring.Planar != null)
                ring.Planar.Loops[ring.PlanarLoop] = new[]
                { geometry.Use(ring.EdgeA, ring.PlaneForward), geometry.Use(ring.EdgeB, ring.PlaneForward) };
        }

        private int Meridian(FittedSurface surface, Ring low, Ring high, bool positive)
        {
            FittedArc arc = null;
            if (surface.Kind == SurfaceKind.Torus)
            {
                Vec ray = radial * (positive ? 1 : -1);
                Vec center = surface.Center + ray * surface.Radius;
                Vec lowPoint = low.Center + ray * low.Radius, highPoint = high.Center + ray * high.Radius;
                Vec arcAxis = ray.Cross(axis);
                if ((lowPoint - center).Cross(highPoint - center).Dot(arcAxis) < 0) arcAxis *= -1;
                arc = new FittedArc { Center = center, Axis = arcAxis, Radial = ray, Radius = surface.Parameter };
            }
            return geometry.AddEdge(positive ? low.PointA : low.PointB, positive ? high.PointA : high.PointB, arc,
                seam: continuous ? surface : null);
        }

        private Face MakeHalf(FittedSurface surface, int seed, bool forward, int low, int high, int seamStart, int seamEnd)
        {
            return MakeFace(surface, seed, forward, new[] { geometry.Use(low, true), geometry.Use(seamEnd, true),
                geometry.Use(high, false), geometry.Use(seamStart, false) });
        }

        private Face MakeFace(FittedSurface surface, int seed, bool forward, int[] loop)
        {
            if (!forward)
            {
                Array.Reverse(loop);
                for (int i = 0; i < loop.Length; ++i) loop[i] = geometry.Reverse(loop[i]);
            }
            return new Face(seed, new List<int[]> { loop }) { Surface = surface };
        }
    }
}

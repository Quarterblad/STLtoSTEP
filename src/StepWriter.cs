using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Text;
using System.Threading;

namespace StlToStep
{
    internal sealed class StepWriter
    {
        private struct OutputFace
        {
            internal int Seed;
            internal Face Face;
            internal bool Faceted, Isolated;
            internal long First;
        }

        private readonly Mesh mesh;
        private readonly List<Cylinder> cylinders;
        private readonly FeatureGeometry features;
        private readonly CancellationToken token;
        private readonly OutputFace[] faces;
        private readonly bool[] pointNeeded, vertexNeeded, edgeNeeded;
        private readonly int[] firstFace, endFace;
        private readonly bool[] faceted;
        private readonly List<int>[] voids;
        private readonly long edgeBase, cylinderBase, fittedEdgeBase, fittedSurfaceBase;
        private readonly int fittedPointBase;
        private readonly int fittedSurfaceStride;
        private readonly long[] cylinderSeams, fittedSeams;
        private readonly bool hasSeams;
        private long next;

        internal int FaceCount { get { return faces.Length; } }

        internal StepWriter(Mesh mesh, Reconstruction rebuilt, CancellationToken token)
        {
            this.mesh = mesh;
            this.token = token;
            cylinders = rebuilt == null ? new List<Cylinder>() : rebuilt.Cylinders;
            features = rebuilt == null ? new FeatureGeometry(mesh, 0) : rebuilt.Features;
            pointNeeded = new bool[mesh.Points.Length];
            vertexNeeded = new bool[mesh.Points.Length];
            bool onlyCompact = rebuilt == null && mesh.Shells.TrueForAll(shell => shell.Closed && shell.Depth == 0);
            edgeNeeded = new bool[onlyCompact ? 0 : mesh.Vertices.Length];
            fittedPointBase = checked(mesh.Points.Length + 4 * cylinders.Count);
            edgeBase = PointId(fittedPointBase + (long)features.Points.Count);
            cylinderBase = edgeBase + 4L * edgeNeeded.Length;
            fittedEdgeBase = cylinderBase + 33L * cylinders.Count;
            fittedSurfaceBase = fittedEdgeBase + 6L * features.Edges.Count;
            fittedSurfaceStride = features.Surfaces.Exists(surface => surface.Kind == SurfaceKind.Ellipse) ? 10 : 5;
            next = fittedSurfaceBase + (long)fittedSurfaceStride * features.Surfaces.Count;
            cylinderSeams = new long[cylinders.Count];
            fittedSeams = new long[features.Edges.Count];
            for (int i = 0; i < cylinders.Count; ++i)
                if (cylinders[i].Periodic)
                {
                    cylinderSeams[i] = next;
                    next += 13;
                    hasSeams = true;
                }
            for (int i = 0; i < features.Edges.Count; ++i)
                if (features.Edges[i].Seam != null)
                {
                    fittedSeams[i] = next;
                    next += 13;
                    hasSeams = true;
                }
            foreach (FittedEdge edge in features.Edges)
            {
                if (edge.A < mesh.Points.Length) pointNeeded[edge.A] = vertexNeeded[edge.A] = true;
                if (edge.B < mesh.Points.Length) pointNeeded[edge.B] = vertexNeeded[edge.B] = true;
                if (edge.Polyline != null)
                    foreach (int point in edge.Polyline) pointNeeded[point] = true;
            }

            int count = 0;
            for (int i = 0; i < mesh.Shells.Count; ++i)
                count += rebuilt == null ? mesh.Shells[i].Triangles.Count : rebuilt.Faces[i].Count;
            faces = new OutputFace[count];
            firstFace = new int[mesh.Shells.Count];
            endFace = new int[mesh.Shells.Count];
            faceted = new bool[mesh.Shells.Count];
            voids = new List<int>[mesh.Shells.Count];
            for (int i = 0; i < mesh.Shells.Count; ++i)
            {
                var shell = mesh.Shells[i];
                if ((shell.Depth & 1) == 0) continue;
                if (voids[shell.Parent] == null) voids[shell.Parent] = new List<int>();
                voids[shell.Parent].Add(i);
            }
            int index = 0;
            for (int i = 0; i < mesh.Shells.Count; ++i)
            {
                token.ThrowIfCancellationRequested();
                var shell = mesh.Shells[i];
                bool compact = rebuilt == null && shell.Closed && (shell.Depth & 1) == 0 && voids[i] == null;
                faceted[i] = compact;
                firstFace[i] = index;
                if (rebuilt == null)
                {
                    foreach (int triangle in shell.Triangles)
                        AddFace(ref index, triangle, null, compact, !shell.Orientable);
                }
                else
                {
                    foreach (Face face in rebuilt.Faces[i])
                        AddFace(ref index, face.Seed, face, false, !shell.Orientable);
                }
                endFace[i] = index;
            }

            Work.Blocks(faces.Length, 16384, token, (first, last) =>
            {
                for (int i = first; i < last; ++i) Mark(faces[i]);
            });
        }

        private void AddFace(ref int index, int triangle, Face face, bool compact, bool isolated)
        {
            if ((index & 16383) == 0) token.ThrowIfCancellationRequested();
            faces[index++] = new OutputFace { Seed = triangle, Face = face, Faceted = compact, Isolated = isolated, First = next };
            if (compact) next += 6;
            else if (face == null || face.Loops == null) next += 10;
            else
            {
                next += 5;
                foreach (int[] loop in face.Loops) next += 2L + loop.Length;
            }
        }

        private int Canonical(int slot, bool isolated)
        {
            int twin = mesh.Twins[slot];
            return twin >= 0 && !isolated ? Math.Min(twin, slot) : slot;
        }

        private void Mark(OutputFace face)
        {
            if (face.Faceted)
            {
                for (int i = 0; i < 3; ++i) pointNeeded[mesh.Vertices[face.Seed * 3 + i]] = true;
                return;
            }
            if (face.Face == null || face.Face.Loops == null)
            {
                for (int i = 0; i < 3; ++i) MarkEdge(face.Seed * 3 + i, face.Isolated);
                return;
            }
            foreach (int[] loop in face.Face.Loops)
                foreach (int use in loop)
                    if (use < mesh.Vertices.Length) MarkEdge(use, face.Isolated);
        }

        private void MarkEdge(int slot, bool isolated)
        {
            int edge = Canonical(slot, isolated);
            edgeNeeded[edge] = true;
            int a = mesh.Start(edge), b = mesh.End(edge);
            pointNeeded[a] = pointNeeded[b] = vertexNeeded[a] = vertexNeeded[b] = true;
        }

        internal void Write(Stream stream, string name, double uncertainty)
        {
            using (var output = new StreamWriter(stream, new UTF8Encoding(false), 262144, true))
            {
                Header(output, name, uncertainty, hasSeams);
                Batches(output, mesh.Points.Length, WritePoint);
                Batches(output, edgeNeeded.Length, WriteEdge);
                Batches(output, cylinders.Count, WriteCylinder);
                Batches(output, features.Points.Count, WriteFittedPoint);
                Batches(output, features.Edges.Count, WriteFittedEdge);
                Batches(output, features.Surfaces.Count, WriteFittedSurface);
                Batches(output, faces.Length, WriteFace);
                WriteShells(output);
                output.Write("ENDSEC;\nEND-ISO-10303-21;\n");
            }
        }

        private void Batches(TextWriter output, int count, Action<StringBuilder, int> write)
        {
            const int size = 2048;
            int blocks = (int)((count + (long)size - 1) / size);
            int window = Math.Min(32, Work.Workers * 2);
            for (int begin = 0; begin < blocks; begin += window)
            {
                int start = begin;
                var chunks = new string[Math.Min(window, blocks - start)];
                Work.Blocks(chunks.Length, 1, token, (first, last) =>
                {
                    int from = (start + first) * size;
                    int to = from + Math.Min(size, count - from);
                    var text = new StringBuilder(65536);
                    for (int i = from; i < to; ++i) write(text, i);
                    chunks[first] = text.ToString();
                });
                foreach (string chunk in chunks) output.Write(chunk);
            }
        }

        private static void Header(TextWriter output, string name, double uncertainty, bool hasSeams)
        {
            string label = Quote(name);
            output.Write("ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION(('STL to STEP'),'2;1');\n");
            output.WriteLine("FILE_NAME(" + label + ",'" + DateTime.UtcNow.ToString("yyyy-MM-ddTHH:mm:ss", CultureInfo.InvariantCulture) +
                "',(''),(''),'STLtoSTEP','STLtoSTEP','');");
            output.Write("FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));\nENDSEC;\nDATA;\n" +
                "#1=APPLICATION_CONTEXT('core data for automotive mechanical design processes');\n" +
                "#2=APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#1);\n" +
                "#3=PRODUCT_CONTEXT('',#1,'mechanical');\n");
            output.WriteLine("#4=PRODUCT(" + label + "," + label + ",'',(#3));");
            output.Write("#5=PRODUCT_DEFINITION_FORMATION('','',#4);\n" +
                "#6=PRODUCT_DEFINITION_CONTEXT('part definition',#1,'design');\n" +
                "#7=PRODUCT_DEFINITION('design','',#5,#6);\n" +
                "#8=PRODUCT_DEFINITION_SHAPE('','',#7);\n" +
                "#9=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.));\n" +
                "#10=(NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.));\n" +
                "#11=(NAMED_UNIT(*) SI_UNIT($,.STERADIAN.) SOLID_ANGLE_UNIT());\n");
            output.WriteLine("#12=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(" + Real(uncertainty) + "),#9,'distance_accuracy_value','');");
            output.Write("#13=(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#12)) " +
                "GLOBAL_UNIT_ASSIGNED_CONTEXT((#9,#10,#11)) REPRESENTATION_CONTEXT('','3D'));\n" +
                "#14=CARTESIAN_POINT('',(0.,0.,0.));\n" +
                "#15=AXIS2_PLACEMENT_3D('',#14,$,$);\n");
            if (hasSeams)
                output.Write("#16=(GEOMETRIC_REPRESENTATION_CONTEXT(2) PARAMETRIC_REPRESENTATION_CONTEXT() " +
                    "REPRESENTATION_CONTEXT('2D SPACE',''));\n");
        }

        private void WritePoint(StringBuilder text, int i)
        {
            if (!pointNeeded[i]) return;
            Coordinates(text, PointId(i), "CARTESIAN_POINT", mesh.Points[i]);
            if (vertexNeeded[i]) Vertex(text, i);
        }

        private void WriteEdge(StringBuilder text, int slot)
        {
            if (!edgeNeeded[slot]) return;
            int a = mesh.Start(slot), b = mesh.End(slot);
            Line(text, OriginalEdge(slot), a, b, (mesh.Points[b] - mesh.Points[a]).Unit());
        }

        private void WriteCylinder(StringBuilder text, int i)
        {
            var c = cylinders[i];
            long start = cylinderBase + 33L * i;
            Coordinates(text, start, "DIRECTION", c.Axis);
            Coordinates(text, start + 1, "DIRECTION", c.Radial);
            Coordinates(text, start + 2, "CARTESIAN_POINT", c.Base);
            Coordinates(text, start + 3, "CARTESIAN_POINT", c.Top);
            Entity(text, start + 4, "AXIS2_PLACEMENT_3D('',#").Append(start + 2).Append(",#").Append(start).Append(",#").Append(start + 1).Append(");\n");
            Entity(text, start + 5, "AXIS2_PLACEMENT_3D('',#").Append(start + 3).Append(",#").Append(start).Append(",#").Append(start + 1).Append(");\n");
            Entity(text, start + 6, "CIRCLE('',#").Append(start + 4).Append(',').Append(Real(c.Radius)).Append(");\n");
            Entity(text, start + 7, "CIRCLE('',#").Append(start + 5).Append(',').Append(Real(c.Radius)).Append(");\n");
            Entity(text, start + 8, "CYLINDRICAL_SURFACE('',#").Append(start + 4).Append(',').Append(Real(c.Radius)).Append(");\n");
            Vec r = c.Radial * c.Radius;
            int p = c.FirstPoint;
            Coordinates(text, PointId(p), "CARTESIAN_POINT", c.Base + r);
            Coordinates(text, PointId(p + 1), "CARTESIAN_POINT", c.Base - r);
            Coordinates(text, PointId(p + 2), "CARTESIAN_POINT", c.Top + r);
            Coordinates(text, PointId(p + 3), "CARTESIAN_POINT", c.Top - r);
            for (int j = 0; j < 4; ++j) Vertex(text, p + j);
            Curve(text, AnalyticEdge(c.FirstEdge), p, p + 1, start + 6);
            Curve(text, AnalyticEdge(c.FirstEdge + 1), p + 1, p, start + 6);
            Curve(text, AnalyticEdge(c.FirstEdge + 2), p + 2, p + 3, start + 7);
            Curve(text, AnalyticEdge(c.FirstEdge + 3), p + 3, p + 2, start + 7);
            long seam = AnalyticEdge(c.FirstEdge + 4);
            if (c.Periodic)
            {
                LineGeometry(text, seam - 1, p, c.Axis);
                PeriodicSeam(text, cylinderSeams[i], seam, p, p + 2, seam - 1, start + 8, 0, 1, true, c.Outward);
            }
            else
            {
                Line(text, seam, p, p + 2, c.Axis);
                Line(text, AnalyticEdge(c.FirstEdge + 5), p + 1, p + 3, c.Axis);
            }
        }

        private void WriteFace(StringBuilder text, int index)
        {
            OutputFace face = faces[index];
            long id = face.First;
            Cylinder cylinder = face.Face == null ? null : face.Face.Cylinder;
            FittedSurface fitted = face.Face == null ? null : face.Face.Surface;
            long surface;
            if (fitted != null) surface = FittedSurfaceStart(fitted) + 4;
            else if (cylinder == null)
            {
                int origin = mesh.Vertices[face.Seed * 3];
                if (face.Face != null && face.Face.Loops != null)
                {
                    // A recovered planar face may retain none of its seed triangle vertices in the B-rep.
                    Coordinates(text, id + 1, "CARTESIAN_POINT", mesh.Points[origin]);
                    origin = -1;
                }
                Coordinates(text, id, "DIRECTION", mesh.Normal(face.Seed));
                Entity(text, id + 2, "AXIS2_PLACEMENT_3D('',#")
                    .Append(origin == -1 ? id + 1 : PointId(origin)).Append(",#").Append(id).Append(",$);\n");
                surface = id + 3;
                Entity(text, surface, "PLANE('',#").Append(id + 2).Append(");\n");
            }
            else surface = cylinderBase + 33L * (cylinder.FirstEdge / 6) + 8;

            if (face.Faceted)
            {
                // Compact faces use the unused point slot plus two further IDs.
                Entity(text, id + 1, "POLY_LOOP('',(");
                for (int side = 0; side < 3; ++side)
                {
                    if (side > 0) text.Append(',');
                    text.Append('#').Append(PointId(mesh.Start(mesh.FaceSlot(face.Seed, side))));
                }
                text.Append("));\n");
                Entity(text, id + 4, "FACE_OUTER_BOUND('',#").Append(id + 1).Append(",.T.);\n");
                Entity(text, id + 5, "FACE_SURFACE('',(#").Append(id + 4).Append("),#").Append(surface).Append(",.T.);\n");
                return;
            }

            List<int[]> loops = face.Face == null ? null : face.Face.Loops;
            int bounds = loops == null ? 1 : loops.Count;
            Entity(text, id + 4, "ADVANCED_FACE('',(");
            for (int b = 0; b < bounds; ++b)
            {
                if (b != 0) text.Append(',');
                text.Append('#').Append(id + 5 + b * 2L);
            }
            bool outward = fitted != null ? fitted.Outward : cylinder == null || cylinder.Outward;
            text.Append("),#").Append(surface).Append(outward ? ",.T.);\n" : ",.F.);\n");
            long oriented = id + 5 + bounds * 2L;
            for (int b = 0; b < bounds; ++b)
            {
                long bound = id + 5 + b * 2L;
                Entity(text, bound, b == 0 ? "FACE_OUTER_BOUND('',#" : "FACE_BOUND('',#").Append(bound + 1).Append(",.T.);\n");
                Entity(text, bound + 1, "EDGE_LOOP('',(");
                int length = loops == null ? 3 : loops[b].Length;
                for (int j = 0; j < length; ++j)
                {
                    if (j != 0) text.Append(',');
                    text.Append('#').Append(oriented + j);
                }
                text.Append("));\n");
                for (int j = 0; j < length; ++j)
                {
                    int use = loops == null ? mesh.FaceSlot(face.Seed, j) : loops[b][j];
                    long edge;
                    bool forward;
                    if (use < mesh.Vertices.Length)
                    {
                        int canonical = Canonical(use, face.Isolated);
                        forward = mesh.Start(use) == mesh.Start(canonical);
                        edge = OriginalEdge(canonical);
                    }
                    else
                    {
                        int encoded = use - mesh.Vertices.Length;
                        edge = AnalyticEdge(encoded / 2);
                        forward = (encoded & 1) == 0;
                    }
                    Entity(text, oriented++, "ORIENTED_EDGE('',*,*,#").Append(edge).Append(forward ? ",.T.);\n" : ",.F.);\n");
                }
            }
        }

        private void WriteShells(TextWriter output)
        {
            var compact = new List<long>();
            var advanced = new List<long>();
            var open = new List<long>();
            var shellIds = new long[mesh.Shells.Count];
            for (int i = 0; i < mesh.Shells.Count; ++i)
            {
                token.ThrowIfCancellationRequested();
                var shell = mesh.Shells[i];
                if (!shell.Orientable)
                {
                    for (int t = firstFace[i]; t < endFace[i]; ++t)
                    {
                        open.Add(next);
                        output.WriteLine("#" + next++ + "=OPEN_SHELL('',(#" + (faces[t].First + 4) + "));");
                    }
                    continue;
                }
                long id = next++;
                shellIds[i] = id;
                output.Write("#" + id + (shell.Closed ? "=CLOSED_SHELL('',(" : "=OPEN_SHELL('',("));
                for (int t = firstFace[i]; t < endFace[i]; ++t)
                {
                    if (t != firstFace[i]) output.Write(',');
                    if ((t & 15) == 0) output.WriteLine();
                    if ((t & 16383) == 0) token.ThrowIfCancellationRequested();
                    output.Write('#');
                    output.Write(faces[t].First + (faceted[i] ? 5 : 4));
                }
                output.Write("));\n");
                if (!shell.Closed) open.Add(id);
            }
            for (int i = 0; i < mesh.Shells.Count; ++i)
            {
                var shell = mesh.Shells[i];
                if (!shell.Closed || (shell.Depth & 1) != 0) continue;
                if (voids[i] != null)
                {
                    var oriented = new List<long>();
                    foreach (int inner in voids[i])
                    {
                        oriented.Add(next);
                        output.WriteLine("#" + next++ + "=ORIENTED_CLOSED_SHELL('',*,#" + shellIds[inner] + ",.F.);");
                    }
                    advanced.Add(next);
                    output.Write("#" + next++ + "=BREP_WITH_VOIDS('',#" + shellIds[i] + ",(");
                    References(output, oriented);
                    output.WriteLine("));");
                }
                else
                {
                    (faceted[i] ? compact : advanced).Add(next);
                    string entity = faceted[i] ? "FACETED_BREP" : "MANIFOLD_SOLID_BREP";
                    output.WriteLine("#" + next++ + "=" + entity + "('',#" + shellIds[i] + ");");
                }
            }
            var sheetItems = new List<long>();
            if (open.Count != 0)
            {
                sheetItems.Add(next);
                output.Write("#" + next++ + "=SHELL_BASED_SURFACE_MODEL('',(");
                References(output, open);
                output.WriteLine("));");
            }
            var representations = new List<long>();
            Representation(output, compact, "FACETED_BREP_SHAPE_REPRESENTATION", representations);
            Representation(output, advanced, "ADVANCED_BREP_SHAPE_REPRESENTATION", representations);
            Representation(output, sheetItems, "MANIFOLD_SURFACE_SHAPE_REPRESENTATION", representations);
            long primary = representations[0];
            if (representations.Count > 1)
            {
                primary = next++;
                output.WriteLine("#" + primary + "=SHAPE_REPRESENTATION('',(#15),#13);");
                foreach (long rep in representations)
                    output.WriteLine("#" + next++ + "=SHAPE_REPRESENTATION_RELATIONSHIP('','',#" + primary + ",#" + rep + ");");
            }
            output.WriteLine("#" + next++ + "=SHAPE_DEFINITION_REPRESENTATION(#8,#" + primary + ");");
        }

        private void Representation(TextWriter output, List<long> items, string type, List<long> representations)
        {
            if (items.Count == 0) return;
            representations.Add(next);
            output.Write("#" + next++ + "=" + type + "('',(#15,");
            References(output, items);
            output.WriteLine("),#13);");
        }

        private static void References(TextWriter output, List<long> values)
        {
            for (int i = 0; i < values.Count; ++i)
            {
                if (i != 0) output.Write(',');
                if (i != 0 && (i & 15) == 0) output.WriteLine();
                output.Write('#');
                output.Write(values[i]);
            }
        }

        private static long PointId(long index) { return 100 + 2 * index; }
        private long OriginalEdge(int slot) { return edgeBase + 4L * slot + 3; }
        private long AnalyticEdge(int edge)
        {
            int fittedStart = cylinders.Count * 6;
            return edge < fittedStart ? cylinderBase + 33L * (edge / 6) + 12 + 4L * (edge % 6) :
                fittedEdgeBase + 6L * (edge - fittedStart) + 5;
        }

        private void WriteFittedPoint(StringBuilder text, int index)
        {
            int point = fittedPointBase + index;
            Coordinates(text, PointId(point), "CARTESIAN_POINT", features.Points[index]);
            Vertex(text, point);
        }

        private Vec Position(int index)
        {
            return index < fittedPointBase ? mesh.Points[index] : features.Points[index - fittedPointBase];
        }

        private void WriteFittedEdge(StringBuilder text, int index)
        {
            FittedEdge edge = features.Edges[index];
            long first = fittedEdgeBase + 6L * index;
            if (edge.Seam != null)
            {
                WriteFittedSeam(text, edge, first + 5, fittedSeams[index]);
                return;
            }
            if (edge.Polyline != null)
            {
                Entity(text, first + 4, "QUASI_UNIFORM_CURVE('',1,(");
                for (int i = 0; i < edge.Polyline.Length; ++i)
                {
                    if (i != 0) text.Append(',');
                    if (i != 0 && (i & 31) == 0) text.Append('\n');
                    text.Append('#').Append(PointId(edge.Polyline[i]));
                }
                text.Append("),.POLYLINE_FORM.,.F.,.F.);\n");
                Curve(text, first + 5, edge.A, edge.B, first + 4);
                return;
            }
            if (edge.Arc == null)
            {
                Line(text, first + 5, edge.A, edge.B, (Position(edge.B) - Position(edge.A)).Unit());
                return;
            }
            FittedArc arc = edge.Arc;
            Placement(text, first, arc.Center, arc.Axis, arc.Radial);
            Entity(text, first + 4, "CIRCLE('',#").Append(first + 3).Append(',').Append(Real(arc.Radius)).Append(");\n");
            Curve(text, first + 5, edge.A, edge.B, first + 4);
        }

        private long FittedSurfaceStart(FittedSurface surface)
        {
            return fittedSurfaceBase + (long)fittedSurfaceStride * surface.Id;
        }

        private void WriteFittedSeam(StringBuilder text, FittedEdge edge, long id, long seam)
        {
            FittedSurface surface = edge.Seam;
            long surfaceStart = FittedSurfaceStart(surface);
            long curve = id - 1;
            double origin = 0, direction = 1;
            bool sameSense = true;
            Vec a = Position(edge.A), b = Position(edge.B);
            if (surface.Kind == SurfaceKind.Ellipse)
            {
                curve = surfaceStart + 9;
                double delta = surface.MeridianParameter(b) - surface.MeridianParameter(a);
                sameSense = Math.Atan2(Math.Sin(delta), Math.Cos(delta)) > 0;
            }
            else if (edge.Arc == null)
            {
                LineGeometry(text, curve, edge.A, (b - a).Unit());
                origin = surface.MeridianParameter(a);
                direction = Math.Sign((b - a).Dot(surface.Axis));
            }
            else
            {
                FittedArc arc = edge.Arc;
                Placement(text, curve - 4, arc.Center, arc.Axis, arc.Radial);
                Entity(text, curve, "CIRCLE('',#").Append(curve - 1).Append(',').Append(Real(arc.Radius)).Append(");\n");
                direction = Math.Sign(arc.Axis.Dot(surface.Radial.Cross(surface.Axis)));
            }
            PeriodicSeam(text, seam, id, edge.A, edge.B, curve, surfaceStart + 4, origin, direction, sameSense, surface.Outward);
        }

        private static void PeriodicSeam(StringBuilder text, long seam, long edge, int a, int b, long curve,
            long surface, double origin, double direction, bool sameSense, bool outward)
        {
            // The forward meridian bounds U = 2*pi on a forward face and U = 0 on a reversed face.
            bool alongV = (direction > 0) == sameSense;
            bool firstAtPeriod = outward == alongV;
            Entity(text, seam, "SEAM_CURVE('',#").Append(curve).Append(",(#").Append(seam + 1)
                .Append(",#").Append(seam + 7).Append("),.PCURVE_S1.);\n");
            SeamParameterCurve(text, seam + 1, surface, firstAtPeriod ? 2 * Math.PI : 0, origin, direction);
            SeamParameterCurve(text, seam + 7, surface, firstAtPeriod ? 0 : 2 * Math.PI, origin, direction);
            Curve(text, edge, a, b, seam, sameSense);
        }

        private static void SeamParameterCurve(StringBuilder text, long first, long surface, double u, double v, double direction)
        {
            Entity(text, first, "PCURVE('',#").Append(surface).Append(",#").Append(first + 1).Append(");\n");
            Entity(text, first + 1, "DEFINITIONAL_REPRESENTATION('',(#").Append(first + 2).Append("),#16);\n");
            Entity(text, first + 2, "LINE('',#").Append(first + 3).Append(",#").Append(first + 4).Append(");\n");
            Entity(text, first + 3, "CARTESIAN_POINT('',(").Append(Real(u)).Append(',').Append(Real(v)).Append("));\n");
            Entity(text, first + 4, "VECTOR('',#").Append(first + 5).Append(",1.);\n");
            Entity(text, first + 5, "DIRECTION('',(0.,").Append(Real(direction)).Append("));\n");
        }

        private void WriteFittedSurface(StringBuilder text, int index)
        {
            FittedSurface surface = features.Surfaces[index];
            long first = FittedSurfaceStart(surface);
            if (surface.Kind == SurfaceKind.Ellipse)
            {
                Coordinates(text, first, "CARTESIAN_POINT", surface.Center);
                Coordinates(text, first + 1, "DIRECTION", surface.Axis);
                Entity(text, first + 2, "AXIS1_PLACEMENT('',#").Append(first).Append(",#").Append(first + 1).Append(");\n");
                Entity(text, first + 4, "SURFACE_OF_REVOLUTION('',#").Append(first + 9).Append(",#").Append(first + 2).Append(");\n");
                Vec ellipseCenter = surface.Center + surface.Radial * surface.Radius;
                Vec major = surface.AxialRadius > surface.Parameter ? surface.Axis : surface.Radial;
                Placement(text, first + 5, ellipseCenter, surface.Radial.Cross(surface.Axis), major);
                Entity(text, first + 9, "ELLIPSE('',#").Append(first + 8).Append(',')
                    .Append(Real(Math.Max(surface.Parameter, surface.AxialRadius))).Append(',')
                    .Append(Real(Math.Min(surface.Parameter, surface.AxialRadius))).Append(");\n");
                return;
            }
            Placement(text, first, surface.Center, surface.Axis, surface.Radial);
            switch (surface.Kind)
            {
                case SurfaceKind.Cylinder:
                    Entity(text, first + 4, "CYLINDRICAL_SURFACE('',#").Append(first + 3).Append(',')
                        .Append(Real(surface.Radius)).Append(");\n");
                    break;
                case SurfaceKind.Cone:
                    Entity(text, first + 4, "CONICAL_SURFACE('',#").Append(first + 3).Append(',')
                        .Append(Real(surface.Radius)).Append(',').Append(Real(Math.Atan(surface.Parameter))).Append(");\n");
                    break;
                case SurfaceKind.Torus:
                    Entity(text, first + 4, "TOROIDAL_SURFACE('',#").Append(first + 3).Append(',')
                        .Append(Real(surface.Radius)).Append(',').Append(Real(surface.Parameter)).Append(");\n");
                    break;
            }
        }

        private static void Placement(StringBuilder text, long first, Vec center, Vec axis, Vec radial)
        {
            Coordinates(text, first, "CARTESIAN_POINT", center);
            Coordinates(text, first + 1, "DIRECTION", axis);
            Coordinates(text, first + 2, "DIRECTION", radial);
            Entity(text, first + 3, "AXIS2_PLACEMENT_3D('',#").Append(first)
                .Append(",#").Append(first + 1).Append(",#").Append(first + 2).Append(");\n");
        }

        private static void Vertex(StringBuilder text, int point)
        {
            Entity(text, PointId(point) + 1, "VERTEX_POINT('',#").Append(PointId(point)).Append(");\n");
        }

        private static void Line(StringBuilder text, long edge, int a, int b, Vec direction)
        {
            LineGeometry(text, edge - 1, a, direction);
            Curve(text, edge, a, b, edge - 1);
        }

        private static void LineGeometry(StringBuilder text, long line, int a, Vec direction)
        {
            Coordinates(text, line - 2, "DIRECTION", direction);
            Entity(text, line - 1, "VECTOR('',#").Append(line - 2).Append(",1.);\n");
            Entity(text, line, "LINE('',#").Append(PointId(a)).Append(",#").Append(line - 1).Append(");\n");
        }

        private static void Curve(StringBuilder text, long edge, int a, int b, long geometry, bool sameSense = true)
        {
            Entity(text, edge, "EDGE_CURVE('',#").Append(PointId(a) + 1).Append(",#").Append(PointId(b) + 1)
                .Append(",#").Append(geometry).Append(sameSense ? ",.T.);\n" : ",.F.);\n");
        }

        private static StringBuilder Entity(StringBuilder text, long id, string type)
        {
            return text.Append('#').Append(id).Append('=').Append(type);
        }

        private static void Coordinates(StringBuilder text, long id, string type, Vec position)
        {
            Entity(text, id, type).Append("('',(").Append(Real(position.X)).Append(',')
                .Append(Real(position.Y)).Append(',').Append(Real(position.Z)).Append("));\n");
        }

        private static string Real(double value)
        {
            if (value == 0) return "0.";
            if (value == 1) return "1.";
            if (value == -1) return "-1.";
            string number = value.ToString("R", CultureInfo.InvariantCulture);
            if (number.IndexOf('.') >= 0) return number;
            int exponent = number.IndexOf('E');
            return exponent < 0 ? number + "." : number.Insert(exponent, ".");
        }

        private static string Quote(string value)
        {
            var text = new StringBuilder("'");
            foreach (char c in value)
            {
                if (c == '\'' || c == '\\') text.Append(c).Append(c);
                else if (c >= ' ' && c <= '~') text.Append(c);
                else text.Append("\\X2\\").Append(((ushort)c).ToString("X4", CultureInfo.InvariantCulture)).Append("\\X0\\");
            }
            return text.Append('\'').ToString();
        }
    }
}

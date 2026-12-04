using System;
using System.Diagnostics;
using System.IO;
using System.Threading;
using System.Threading.Tasks;

namespace StlToStep
{
    internal enum Compute { Cpu, Gpu }

    internal sealed class Settings
    {
        internal string Input, Output;
        internal bool Rebuild, Fit, Reduce, Continuous;
        internal double Scale = 1, Tolerance = .001, FitTolerance = .02;
        internal Compute Compute;
    }

    internal sealed class Stage
    {
        internal string Text;
        internal int Percent;
        internal Stage(int percent, string text) { Text = text; Percent = percent; }
    }

    internal sealed class Result
    {
        internal TimeSpan Duration;
        internal string Backend, Timings;
        internal int InputTriangles, Faces, Cylinders, Fillets, Chamfers, CollapsedFaces, CollapsedEdges;
        internal int Solids, OpenShells, Degenerate, NonManifold, Stitched;

        internal string Summary
        {
            get
            {
                string text = string.Format("{0:N0} треуг. → {1:N0} граней · {2:N0} тел · {3:N0} цилиндров · {4:F2} с",
                    InputTriangles, Faces, Solids, Cylinders, Duration.TotalSeconds);
                if (OpenShells != 0) text += string.Format("\nОткрытых оболочек: {0:N0}.", OpenShells);
                if (Degenerate != 0) text += string.Format("\nПропущено вырожденных треугольников: {0:N0}.", Degenerate);
                if (Stitched != 0) text += string.Format("\nСогласовано разбиений рёбер: {0:N0}.", Stitched);
                if (Fillets != 0 || Chamfers != 0)
                    text += string.Format("\nПодогнано скруглений: {0:N0}, конических фасок: {1:N0}.", Fillets, Chamfers);
                if (CollapsedFaces != 0 || CollapsedEdges != 0)
                    text += string.Format("\nСокращено граней: {0:N0}, сегментов рёбер: {1:N0}.", CollapsedFaces, CollapsedEdges);
                if (NonManifold != 0) text += string.Format("\nРёбер с более чем двумя гранями: {0:N0}.", NonManifold);
                return text;
            }
        }
    }

    internal static class Converter
    {
        internal static Result Convert(Settings settings, IProgress<Stage> progress, CancellationToken token)
        {
            string input = Path.GetFullPath(settings.Input);
            string output = Path.GetFullPath(settings.Output);
            if (string.Equals(input, output, StringComparison.OrdinalIgnoreCase))
                throw new IOException("Выходной файл должен отличаться от исходного STL.");
            if (settings.Rebuild && (!(settings.Tolerance > 0) || double.IsInfinity(settings.Tolerance)))
                throw new ArgumentException("Введите положительный допуск в миллиметрах.");
            if (!settings.Rebuild && (settings.Fit || settings.Reduce || settings.Continuous))
                throw new ArgumentException("Подгонка и упрощение доступны в режиме CAD.");
            if ((settings.Fit || settings.Continuous) && (!(settings.FitTolerance > 0) || double.IsInfinity(settings.FitTolerance)))
                throw new ArgumentException("Введите положительный допуск подгонки в миллиметрах.");
            var elapsed = Stopwatch.StartNew();
            Report(progress, 2, "Чтение STL…");
            Vec[] points = StlReader.Read(input, settings.Scale, token);
            if (points.Length == 0) throw new InvalidDataException("В STL нет треугольников.");
            var result = new Result { InputTriangles = points.Length / 3 };
            double read = elapsed.Elapsed.TotalSeconds;
            var normals = new Vec[result.InputTriangles];
            Mesh mesh;
            if (settings.Compute == Compute.Gpu)
            {
                Report(progress, 15, "Вычисление нормалей и соединение вершин…");
                var compute = Task.Run(() => CalculateNormals(Compute.Gpu, points, normals, token), token);
                try { mesh = Mesh.Build(points, token); }
                finally { result.Backend = compute.GetAwaiter().GetResult(); }
            }
            else
            {
                Report(progress, 15, "Расчёт нормалей…");
                result.Backend = CalculateNormals(Compute.Cpu, points, normals, token);
                mesh = Mesh.Build(points, token);
            }
            points = null;
            double weldEnd = elapsed.Elapsed.TotalSeconds;
            Report(progress, 26, "Соединение треугольников…");
            mesh.SetNormals(normals, token);
            mesh.Connect(token);
            double topology = elapsed.Elapsed.TotalSeconds;
            result.Degenerate = mesh.Discarded;
            result.NonManifold = mesh.NonManifoldEdges;
            result.Stitched = mesh.StitchedEdges;
            foreach (Shell shell in mesh.Shells)
            {
                if (!shell.Closed) result.OpenShells += shell.Orientable ? 1 : shell.Triangles.Count;
                else if ((shell.Depth & 1) == 0) ++result.Solids;
            }
            Reconstruction rebuilt = null;
            if (settings.Rebuild)
            {
                Report(progress, 55, settings.Fit || settings.Continuous ? "Подгонка плоскостей, скруглений, фасок и цилиндров…" :
                    "Восстановление плоскостей и цилиндров…");
                rebuilt = new Reconstruction(mesh, settings.Tolerance, settings.Fit, settings.Reduce,
                    settings.Continuous, settings.FitTolerance, token);
                result.Cylinders = rebuilt.Cylinders.Count;
                result.CollapsedFaces = rebuilt.CollapsedFaces;
                result.CollapsedEdges = rebuilt.CollapsedEdges;
                foreach (FittedSurface surface in rebuilt.Features.Surfaces)
                {
                    if (surface.Kind == SurfaceKind.Torus || surface.Kind == SurfaceKind.Ellipse) ++result.Fillets;
                    else if (surface.Kind == SurfaceKind.Cone) ++result.Chamfers;
                    else ++result.Cylinders;
                }
            }
            double reconstruction = elapsed.Elapsed.TotalSeconds;
            Report(progress, 70, "Запись STEP…");
            var writer = new StepWriter(mesh, rebuilt, token);
            result.Faces = writer.FaceCount;

            string temporary = Path.Combine(Path.GetDirectoryName(output), ".stltostep-" + Guid.NewGuid().ToString("N") + ".tmp");
            bool created = false, committed = false;
            try
            {
                using (var stream = new FileStream(temporary, FileMode.CreateNew, FileAccess.Write, FileShare.None, 262144))
                {
                    created = true;
                    double uncertainty = rebuilt == null ? 1e-7 : Math.Max(settings.Tolerance, rebuilt.Features.TrimDeviation);
                    writer.Write(stream, Path.GetFileNameWithoutExtension(input), uncertainty);
                }
                token.ThrowIfCancellationRequested();
                if (File.Exists(output)) File.Replace(temporary, output, null);
                else File.Move(temporary, output);
                committed = true;
            }
            finally
            {
                if (created && !committed) File.Delete(temporary);
            }
            result.Duration = elapsed.Elapsed;
            result.Timings = string.Format("Чтение {0:F3} с · нормали и вершины {1:F3} с · рёбра {2:F3} с · восстановление {3:F3} с · запись {4:F3} с",
                read, weldEnd - read, topology - weldEnd, reconstruction - topology, result.Duration.TotalSeconds - reconstruction);
            Report(progress, 100, "Готово");
            return result;
        }

        private static string CalculateNormals(Compute compute, Vec[] points, Vec[] normals, CancellationToken token)
        {
            string cpu = "CPU (" + Work.Workers + " логических процессоров)";
            string fallback = null;
            if (compute == Compute.Gpu)
            {
                try
                {
                    using (var gpu = new OpenCl())
                    {
                        gpu.Normals(points, normals, token);
                        return "OpenCL " + gpu.DeviceName + " + " + cpu;
                    }
                }
                catch (DllNotFoundException ex) { fallback = ex.Message; }
                catch (EntryPointNotFoundException ex) { fallback = ex.Message; }
                catch (InvalidOperationException ex) { fallback = ex.Message; }
            }
            Work.Blocks(normals.Length, 16384, token, (first, last) =>
            {
                for (int i = first; i < last; ++i)
                {
                    int k = i * 3;
                    Vec a = points[k];
                    normals[i] = (points[k + 1] - a).Cross(points[k + 2] - a).Unit();
                }
            });
            return fallback == null ? cpu : cpu + " · GPU недоступен: " + fallback;
        }

        private static void Report(IProgress<Stage> progress, int percent, string status)
        {
            if (progress != null) progress.Report(new Stage(percent, status));
        }
    }
}

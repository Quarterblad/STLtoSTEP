using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Threading;

namespace StlToStep
{
    internal static class StlReader
    {
        internal static Vec[] Read(string path, double scale, CancellationToken token)
        {
            using (var stream = File.OpenRead(path))
            {
                if (stream.Length >= 84)
                {
                    var header = new byte[84];
                    ReadFully(stream, header, 84);
                    uint count = BitConverter.ToUInt32(header, 80);
                    // A binary STL may also start with the word 'solid'.
                    if (stream.Length == 84L + 50L * count || !LooksLikeAscii(header))
                        return ReadBinary(path, stream.Length, count, scale, token);
                }
                stream.Position = 0;
                return ReadAscii(stream, scale, token);
            }
        }

        private static bool LooksLikeAscii(byte[] header)
        {
            int start = header[0] == 239 && header[1] == 187 && header[2] == 191 ? 3 : 0;
            while (start < header.Length && char.IsWhiteSpace((char)header[start])) ++start;
            return start + 5 <= header.Length &&
                string.Compare(System.Text.Encoding.ASCII.GetString(header, start, 5), "solid",
                    StringComparison.OrdinalIgnoreCase) == 0;
        }

        private static unsafe Vec[] ReadBinary(string path, long length, uint count, double scale, CancellationToken token)
        {
            if (count > int.MaxValue / 3 || 84L + 50L * count > length)
                throw new InvalidDataException("Повреждён заголовок бинарного STL или файл слишком большой.");
            var points = new Vec[(int)count * 3];
            Work.Blocks((int)count, 32768, token, (first, last) =>
            {
                var bytes = new byte[(last - first) * 50];
                using (var stream = new FileStream(path, FileMode.Open, FileAccess.Read, FileShare.Read, 4096, FileOptions.RandomAccess))
                {
                    stream.Position = 84L + 50L * first;
                    ReadFully(stream, bytes, bytes.Length);
                }
                fixed (byte* start = bytes)
                {
                    byte* facet = start;
                    for (int i = first * 3; i < last * 3; i += 3, facet += 50)
                    {
                        float* vertex = (float*)(facet + 12);
                        for (int k = 0; k < 3; ++k, vertex += 3)
                            points[i + k] = CheckedPoint(vertex[0] * scale, vertex[1] * scale, vertex[2] * scale);
                    }
                }
            });
            return points;
        }

        private static Vec[] ReadAscii(Stream stream, double scale, CancellationToken token)
        {
            var points = new List<Vec>();
            using (var reader = new StreamReader(stream, System.Text.Encoding.UTF8, true, 65536))
            {
                int lineNumber = 0, corners = -1;
                bool sawSolid = false;
                string line;
                while ((line = reader.ReadLine()) != null)
                {
                    if ((++lineNumber & 4095) == 0) token.ThrowIfCancellationRequested();
                    line = line.Trim();
                    if (line.Length == 0) continue;
                    int split = 0;
                    while (split < line.Length && !char.IsWhiteSpace(line[split])) ++split;
                    switch (line.Substring(0, split).ToLowerInvariant())
                    {
                        case "solid":
                            if (corners != -1) throw InvalidLine(lineNumber);
                            sawSolid = true;
                            break;
                        case "facet":
                            if (!sawSolid || corners != -1) throw InvalidLine(lineNumber);
                            corners = 0;
                            break;
                        case "vertex":
                            if (corners < 0 || corners >= 3) throw InvalidLine(lineNumber);
                            double x = Coordinate(line, ref split, lineNumber);
                            double y = Coordinate(line, ref split, lineNumber);
                            double z = Coordinate(line, ref split, lineNumber);
                            if (split != line.Length) throw InvalidLine(lineNumber);
                            points.Add(CheckedPoint(x * scale, y * scale, z * scale));
                            ++corners;
                            break;
                        case "endfacet":
                            if (corners != 3) throw InvalidLine(lineNumber);
                            corners = -1;
                            break;
                        case "outer":
                        case "endloop":
                            if (corners < 0) throw InvalidLine(lineNumber);
                            break;
                        case "endsolid":
                            if (!sawSolid || corners != -1) throw InvalidLine(lineNumber);
                            break;
                        default: throw InvalidLine(lineNumber);
                    }
                }
                if (corners != -1 || !sawSolid) throw InvalidLine(lineNumber);
            }
            return points.ToArray();
        }

        private static double Coordinate(string line, ref int index, int lineNumber)
        {
            while (index < line.Length && char.IsWhiteSpace(line[index])) ++index;
            int start = index;
            while (index < line.Length && !char.IsWhiteSpace(line[index])) ++index;
            double number;
            if (!double.TryParse(line.Substring(start, index - start), NumberStyles.Float, CultureInfo.InvariantCulture, out number))
                throw InvalidLine(lineNumber);
            return number;
        }

        private static Vec CheckedPoint(double x, double y, double z)
        {
            var point = new Vec(x, y, z);
            if (!point.IsFinite)
                throw new InvalidDataException("STL содержит координату NaN или Infinity.");
            if (Math.Max(Math.Abs(x), Math.Max(Math.Abs(y), Math.Abs(z))) > 1e50)
                throw new InvalidDataException("Координата STL выходит за поддерживаемый диапазон.");
            return point;
        }

        private static InvalidDataException InvalidLine(int lineNumber)
        {
            return new InvalidDataException("Некорректный ASCII STL, строка " + lineNumber + ".");
        }

        private static void ReadFully(Stream stream, byte[] bytes, int length)
        {
            int offset = 0;
            while (offset < length)
            {
                int read = stream.Read(bytes, offset, length - offset);
                if (read == 0) throw new EndOfStreamException("Неожиданный конец файла STL.");
                offset += read;
            }
        }
    }
}

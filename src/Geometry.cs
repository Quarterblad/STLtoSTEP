using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using System.Threading;
using System.Threading.Tasks;

namespace StlToStep
{
    [StructLayout(LayoutKind.Sequential)]
    internal struct Vec : IEquatable<Vec>
    {
        internal readonly double X, Y, Z;
        internal Vec(double x, double y, double z) { X = x; Y = y; Z = z; }
        internal double Dot(Vec b) { return X * b.X + Y * b.Y + Z * b.Z; }
        internal Vec Cross(Vec b) { return new Vec(Y * b.Z - Z * b.Y, Z * b.X - X * b.Z, X * b.Y - Y * b.X); }
        internal double LengthSquared { get { return Dot(this); } }
        internal double Length { get { return Math.Sqrt(LengthSquared); } }
        internal Vec Unit()
        {
            double length = Length;
            return length == 0 ? new Vec() : this * (1 / length);
        }
        internal Vec Perpendicular()
        {
            Vec axis = Math.Abs(X) < 0.8 ? new Vec(1, 0, 0) : new Vec(0, 1, 0);
            return (axis - this * Dot(axis)).Unit();
        }
        internal bool IsFinite { get { return Finite(X) && Finite(Y) && Finite(Z); } }
        private static bool Finite(double value) { return !double.IsNaN(value) && !double.IsInfinity(value); }
        public static Vec operator +(Vec a, Vec b) { return new Vec(a.X + b.X, a.Y + b.Y, a.Z + b.Z); }
        public static Vec operator -(Vec a, Vec b) { return new Vec(a.X - b.X, a.Y - b.Y, a.Z - b.Z); }
        public static Vec operator *(Vec a, double s) { return new Vec(a.X * s, a.Y * s, a.Z * s); }
        public bool Equals(Vec other) { return X == other.X && Y == other.Y && Z == other.Z; }
        public override bool Equals(object other) { return other is Vec && Equals((Vec)other); }
        public override int GetHashCode()
        {
            unchecked
            {
                uint x = (uint)(X == 0 ? 0 : X.GetHashCode());
                uint y = (uint)(Y == 0 ? 0 : Y.GetHashCode());
                uint z = (uint)(Z == 0 ? 0 : Z.GetHashCode());
                return (int)Work.Mix(x * 0x9E3779B1u ^ y * 0x85EBCA6Bu ^ z * 0xC2B2AE35u);
            }
        }
    }

    internal static class Work
    {
        internal static int Workers { get { return Environment.ProcessorCount; } }
        internal static uint Mix(uint value)
        {
            unchecked
            {
                value ^= value >> 16;
                value *= 0x7FEB352Du;
                value ^= value >> 15;
                value *= 0x846CA68Bu;
                return value ^ (value >> 16);
            }
        }
        internal static void Blocks(int count, int size, CancellationToken token, Action<int, int> action)
        {
            int blocks = (count - 1) / size + 1;
            if (blocks <= 1)
            {
                token.ThrowIfCancellationRequested();
                action(0, count);
                return;
            }
            Parallel.For(0, blocks, new ParallelOptions { CancellationToken = token, MaxDegreeOfParallelism = Workers },
                i => action(i * size, i * size + Math.Min(size, count - i * size)));
        }

        internal static List<int>[][] Partition(int count, int shards, CancellationToken token, Func<int, int> hash)
        {
            int blocks = Math.Min(Workers * 2, (count - 1) / 32768 + 1);
            var result = new List<int>[blocks][];
            Blocks(blocks, 1, token, (first, last) =>
            {
                var lists = new List<int>[shards];
                for (int s = 0; s < shards; ++s) lists[s] = new List<int>();
                int begin = (int)((long)count * first / blocks);
                int end = (int)((long)count * last / blocks);
                for (int i = begin; i < end; ++i) lists[hash(i) & (shards - 1)].Add(i);
                result[first] = lists;
            });
            return result;
        }
    }
}

using System;
using System.Runtime.InteropServices;
using System.Threading;

namespace StlToStep
{
    internal sealed unsafe class OpenCl : IDisposable
    {
        private const string Library = "OpenCL.dll";
        private const string Source = @"
#pragma OPENCL EXTENSION cl_khr_fp64 : enable
#pragma OPENCL FP_CONTRACT OFF
kernel void facet_normals(global const double *points, global double *normals)
{
    size_t i = get_global_id(0);
    global const double *p = points + 9 * i;
    double3 a = vload3(0, p);
    double3 u = vload3(1, p) - a;
    double3 v = vload3(2, p) - a;
    double3 n = cross(u, v);
    double length = sqrt(n.x * n.x + n.y * n.y + n.z * n.z);
    vstore3(length == 0.0 ? (double3)(0.0) : n / length, i, normals);
}";
        private IntPtr context, queue, program, kernel;
        internal string DeviceName { get; private set; }

        internal OpenCl()
        {
            try
            {
                uint platforms;
                Check(clGetPlatformIDs(0, null, &platforms));
                IntPtr* ids = stackalloc IntPtr[(int)platforms];
                Check(clGetPlatformIDs(platforms, ids, null));
                IntPtr device = IntPtr.Zero;
                ulong bestScore = 0;
                for (int p = 0; p < platforms; ++p)
                {
                    uint count;
                    if (clGetDeviceIDs(ids[p], 4, 0, null, &count) != 0) continue;
                    var devices = new IntPtr[count];
                    fixed (IntPtr* candidates = devices)
                        Check(clGetDeviceIDs(ids[p], 4, count, candidates, null));
                    foreach (IntPtr candidate in devices)
                    {
                        ulong fp64;
                        if (clGetDeviceInfo(candidate, 0x1032, new UIntPtr(8), &fp64, null) != 0 || fp64 == 0)
                            continue;
                        uint units = DeviceNumber(candidate, 0x1002);
                        uint mhz = DeviceNumber(candidate, 0x100C);
                        uint unified = DeviceNumber(candidate, 0x1035);
                        ulong score = 1 + (ulong)units * mhz + (unified == 0 ? 1000000000UL : 0UL);
                        if (score <= bestScore) continue;
                        bestScore = score;
                        device = candidate;
                    }
                }
                if (device == IntPtr.Zero) throw new InvalidOperationException("GPU с OpenCL и FP64 не найден.");

                UIntPtr nameSize;
                Check(clGetDeviceInfo(device, 0x102B, UIntPtr.Zero, null, &nameSize));
                var name = new byte[(int)nameSize.ToUInt64()];
                fixed (byte* bytes = name) Check(clGetDeviceInfo(device, 0x102B, nameSize, bytes, null));
                DeviceName = System.Text.Encoding.UTF8.GetString(name, 0, name.Length - 1);
                int error;
                context = clCreateContext(IntPtr.Zero, 1, &device, IntPtr.Zero, IntPtr.Zero, &error);
                Check(error);
                queue = clCreateCommandQueue(context, device, 0, &error);
                Check(error);
                program = clCreateProgramWithSource(context, 1, new[] { Source }, IntPtr.Zero, &error);
                Check(error);
                Check(clBuildProgram(program, 1, &device, "-cl-std=CL1.2", IntPtr.Zero, IntPtr.Zero));
                kernel = clCreateKernel(program, "facet_normals", &error);
                Check(error);
            }
            catch
            {
                Dispose();
                throw;
            }
        }

        internal void Normals(Vec[] points, Vec[] normals, CancellationToken token)
        {
            const int batchSize = 524288;
            int capacity = Math.Min(batchSize, normals.Length);
            IntPtr input = IntPtr.Zero, output = IntPtr.Zero;
            try
            {
                int error;
                input = clCreateBuffer(context, 4, new UIntPtr((uint)(capacity * 3 * sizeof(Vec))), IntPtr.Zero, &error);
                Check(error);
                output = clCreateBuffer(context, 2, new UIntPtr((uint)(capacity * sizeof(Vec))), IntPtr.Zero, &error);
                Check(error);
                UIntPtr pointerSize = new UIntPtr((uint)IntPtr.Size);
                Check(clSetKernelArg(kernel, 0, pointerSize, &input));
                Check(clSetKernelArg(kernel, 1, pointerSize, &output));
                fixed (Vec* raw = points, results = normals)
                {
                    for (int start = 0; start < normals.Length; start += batchSize)
                    {
                        token.ThrowIfCancellationRequested();
                        int count = Math.Min(batchSize, normals.Length - start);
                        var global = new UIntPtr((uint)count);
                        var inputSize = new UIntPtr((uint)(count * 3 * sizeof(Vec)));
                        var outputSize = new UIntPtr((uint)(count * sizeof(Vec)));
                        Check(clEnqueueWriteBuffer(queue, input, 1, UIntPtr.Zero, inputSize, raw + start * 3, 0, IntPtr.Zero, IntPtr.Zero));
                        Check(clEnqueueNDRangeKernel(queue, kernel, 1, null, &global, null, 0, IntPtr.Zero, IntPtr.Zero));
                        Check(clEnqueueReadBuffer(queue, output, 1, UIntPtr.Zero, outputSize, results + start, 0, IntPtr.Zero, IntPtr.Zero));
                    }
                }
            }
            finally
            {
                if (output != IntPtr.Zero) clReleaseMemObject(output);
                if (input != IntPtr.Zero) clReleaseMemObject(input);
            }
        }

        public void Dispose()
        {
            if (kernel != IntPtr.Zero) clReleaseKernel(kernel);
            if (program != IntPtr.Zero) clReleaseProgram(program);
            if (queue != IntPtr.Zero) clReleaseCommandQueue(queue);
            if (context != IntPtr.Zero) clReleaseContext(context);
        }

        private static uint DeviceNumber(IntPtr device, uint key)
        {
            uint result = 0;
            clGetDeviceInfo(device, key, new UIntPtr(4), &result, null);
            return result;
        }

        private static void Check(int error)
        {
            if (error != 0) throw new InvalidOperationException("Ошибка OpenCL (" + error + ").");
        }

        [DllImport(Library)] private static extern int clGetPlatformIDs(uint count, IntPtr* platforms, uint* actual);
        [DllImport(Library)] private static extern int clGetDeviceIDs(IntPtr platform, ulong type, uint count, IntPtr* devices, uint* actual);
        [DllImport(Library)] private static extern int clGetDeviceInfo(IntPtr device, uint param, UIntPtr size, void* value, UIntPtr* actual);
        [DllImport(Library)] private static extern IntPtr clCreateContext(IntPtr properties, uint count, IntPtr* devices, IntPtr callback, IntPtr user, int* error);
        [DllImport(Library)] private static extern IntPtr clCreateCommandQueue(IntPtr context, IntPtr device, ulong properties, int* error);
        [DllImport(Library)] private static extern IntPtr clCreateProgramWithSource(IntPtr context, uint count,
            [MarshalAs(UnmanagedType.LPArray, ArraySubType = UnmanagedType.LPStr)] string[] strings, IntPtr lengths, int* error);
        [DllImport(Library)] private static extern int clBuildProgram(IntPtr program, uint count, IntPtr* devices, string options, IntPtr callback, IntPtr user);
        [DllImport(Library)] private static extern IntPtr clCreateKernel(IntPtr program, string name, int* error);
        [DllImport(Library)] private static extern IntPtr clCreateBuffer(IntPtr context, ulong flags, UIntPtr size, IntPtr host, int* error);
        [DllImport(Library)] private static extern int clSetKernelArg(IntPtr kernel, uint index, UIntPtr size, void* value);
        [DllImport(Library)] private static extern int clEnqueueWriteBuffer(IntPtr queue, IntPtr buffer, uint blocking, UIntPtr offset, UIntPtr size, void* data, uint waits, IntPtr wait, IntPtr done);
        [DllImport(Library)] private static extern int clEnqueueReadBuffer(IntPtr queue, IntPtr buffer, uint blocking, UIntPtr offset, UIntPtr size, void* data, uint waits, IntPtr wait, IntPtr done);
        [DllImport(Library)] private static extern int clEnqueueNDRangeKernel(IntPtr queue, IntPtr kernel, uint dimensions, UIntPtr* offset, UIntPtr* global, UIntPtr* local, uint waits, IntPtr wait, IntPtr done);
        [DllImport(Library)] private static extern int clReleaseMemObject(IntPtr handle);
        [DllImport(Library)] private static extern int clReleaseKernel(IntPtr handle);
        [DllImport(Library)] private static extern int clReleaseProgram(IntPtr handle);
        [DllImport(Library)] private static extern int clReleaseCommandQueue(IntPtr handle);
        [DllImport(Library)] private static extern int clReleaseContext(IntPtr handle);
    }
}

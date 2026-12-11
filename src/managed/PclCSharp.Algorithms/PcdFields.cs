using System;
using System.IO;
using System.Runtime.InteropServices;
using System.Text;

namespace PclCSharp
{
    /// <summary>A field of a PCD file (PCL <c>PCLPointField</c>).</summary>
    public sealed class PcdField
    {
        internal PcdField(string name, int offset, int dataType, int count, int elementSize)
        {
            Name = name;
            Offset = offset;
            DataType = dataType;
            Count = count;
            ElementSize = elementSize;
        }

        public string Name { get; }
        public int Offset { get; }
        public int DataType { get; }
        public int Count { get; }
        public int ElementSize { get; }
        public int ByteSize
        {
            get { return Count * ElementSize; }
        }
    }

    /// <summary>
    /// Lightweight view over a PCD file's <c>PCLPointCloud2</c>: lists the fields
    /// and returns their raw data without converting the cloud to a fixed type.
    /// </summary>
    public sealed class PcdFields : IDisposable
    {
        public const int Int8 = 1;
        public const int UInt8 = 2;
        public const int Int16 = 3;
        public const int UInt16 = 4;
        public const int Int32 = 5;
        public const int UInt32 = 6;
        public const int Float32 = 7;
        public const int Float64 = 8;

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern IntPtr pcdFieldsLoad([MarshalAs(UnmanagedType.LPStr)] string path);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern void pcdFieldsDestroy(IntPtr handle);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int pcdFieldsPointCount(IntPtr handle);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int pcdFieldsFieldCount(IntPtr handle);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int pcdFieldsFieldInfo(
            IntPtr handle, int index, [Out] byte[] name, int nameCapacity,
            out int offset, out int dataType, out int count);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int pcdFieldsCopyField(
            IntPtr handle, [MarshalAs(UnmanagedType.LPStr)] string name, [Out] byte[] buffer, int bufferSize);

        private IntPtr _handle;
        private bool _disposed;

        private PcdFields(IntPtr handle, int pointCount, PcdField[] fields)
        {
            _handle = handle;
            PointCount = pointCount;
            Fields = fields;
        }

        public int PointCount { get; }
        public PcdField[] Fields { get; }

        public static PcdFields Load(string path)
        {
            if (path == null) throw new ArgumentNullException(nameof(path));
            var handle = pcdFieldsLoad(path);
            if (handle == IntPtr.Zero)
                throw new IOException("Failed to read the PCD header/data: " + path);

            try
            {
                var pointCount = pcdFieldsPointCount(handle);
                var fieldCount = pcdFieldsFieldCount(handle);
                if (pointCount < 0 || fieldCount < 0)
                    throw new IOException("Failed to read the PCD fields: " + path);

                var fields = new PcdField[fieldCount];
                for (var i = 0; i < fieldCount; ++i)
                {
                    var nameBuffer = new byte[128];
                    int offset, dataType, count;
                    if (pcdFieldsFieldInfo(handle, i, nameBuffer, nameBuffer.Length, out offset, out dataType, out count) != 0)
                        throw new IOException("Failed to read PCD field " + i + ".");

                    var terminator = Array.IndexOf(nameBuffer, (byte)0);
                    var nameLength = terminator < 0 ? nameBuffer.Length : terminator;
                    var fieldName = Encoding.UTF8.GetString(nameBuffer, 0, nameLength);
                    fields[i] = new PcdField(fieldName, offset, dataType, count, ElementSize(dataType));
                }

                return new PcdFields(handle, pointCount, fields);
            }
            catch
            {
                pcdFieldsDestroy(handle);
                throw;
            }
        }

        public PcdField FindField(string name)
        {
            if (name == null) throw new ArgumentNullException(nameof(name));
            foreach (var field in Fields)
            {
                if (string.Equals(field.Name, name, StringComparison.Ordinal))
                    return field;
            }
            throw new ArgumentException("The PCD file has no field named '" + name + "'.", nameof(name));
        }

        /// <summary>Returns the raw field bytes for every point (count > 1 fields are flattened).</summary>
        public byte[] GetFieldBytes(string name)
        {
            ThrowIfDisposed();
            var field = FindField(name);
            var total = checked(PointCount * field.ByteSize);
            if (total == 0)
                return Array.Empty<byte>();

            var buffer = new byte[total];
            var copied = pcdFieldsCopyField(_handle, name, buffer, buffer.Length);
            if (copied < 0)
                throw new InvalidOperationException("Failed to read the PCD field '" + name + "'.");
            if (copied != total)
                Array.Resize(ref buffer, copied);
            return buffer;
        }

        public float[] GetFloatField(string name)
        {
            var field = FindField(name);
            if (field.DataType != Float32)
                throw new InvalidOperationException("Field '" + name + "' is not Float32.");
            var bytes = GetFieldBytes(name);
            var values = new float[bytes.Length / 4];
            Buffer.BlockCopy(bytes, 0, values, 0, bytes.Length);
            return values;
        }

        public double[] GetDoubleField(string name)
        {
            var field = FindField(name);
            if (field.DataType != Float64)
                throw new InvalidOperationException("Field '" + name + "' is not Float64.");
            var bytes = GetFieldBytes(name);
            var values = new double[bytes.Length / 8];
            Buffer.BlockCopy(bytes, 0, values, 0, bytes.Length);
            return values;
        }

        public int[] GetIntField(string name)
        {
            var field = FindField(name);
            var bytes = GetFieldBytes(name);
            var values = new int[PointCount * field.Count];
            for (var i = 0; i < values.Length; ++i)
            {
                switch (field.DataType)
                {
                    case Int8:
                        values[i] = unchecked((sbyte)bytes[i]);
                        break;
                    case UInt8:
                        values[i] = bytes[i];
                        break;
                    case Int16:
                        values[i] = BitConverter.ToInt16(bytes, i * 2);
                        break;
                    case UInt16:
                        values[i] = BitConverter.ToUInt16(bytes, i * 2);
                        break;
                    case Int32:
                        values[i] = BitConverter.ToInt32(bytes, i * 4);
                        break;
                    case UInt32:
                        values[i] = unchecked((int)BitConverter.ToUInt32(bytes, i * 4));
                        break;
                    default:
                        throw new InvalidOperationException("Field '" + name + "' is not an integer field.");
                }
            }
            return values;
        }

        public void Dispose()
        {
            Dispose(true);
            GC.SuppressFinalize(this);
        }

        ~PcdFields()
        {
            Dispose(false);
        }

        private void Dispose(bool disposing)
        {
            if (_handle != IntPtr.Zero)
            {
                pcdFieldsDestroy(_handle);
                _handle = IntPtr.Zero;
            }
            _disposed = true;
        }

        private void ThrowIfDisposed()
        {
            if (_disposed)
                throw new ObjectDisposedException(nameof(PcdFields));
        }

        private static int ElementSize(int dataType)
        {
            switch (dataType)
            {
                case Int8:
                case UInt8:
                    return 1;
                case Int16:
                case UInt16:
                    return 2;
                case Int32:
                case UInt32:
                case Float32:
                    return 4;
                case Float64:
                    return 8;
                default:
                    throw new ArgumentOutOfRangeException(nameof(dataType), "Unknown PCD field data type.");
            }
        }
    }
}

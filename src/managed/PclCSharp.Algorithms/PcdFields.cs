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
        private static extern int pcdFieldsPointCount(NativeSafeHandle handle);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int pcdFieldsFieldCount(NativeSafeHandle handle);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int pcdFieldsFieldInfo(
            NativeSafeHandle handle, int index, [Out] byte[] name, int nameCapacity,
            out int offset, out int dataType, out int count);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int pcdFieldsCopyField(
            NativeSafeHandle handle, [MarshalAs(UnmanagedType.LPStr)] string name, [Out] byte[] buffer, int bufferSize);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int pcdFieldsSave(
            NativeSafeHandle handle, [MarshalAs(UnmanagedType.LPStr)] string path, int binary);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int pcdFieldsSetField(
            NativeSafeHandle handle, [MarshalAs(UnmanagedType.LPStr)] string name,
            [In] byte[] data, int dataSize, int dataType, int count);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int pcdFieldsRemoveField(
            NativeSafeHandle handle, [MarshalAs(UnmanagedType.LPStr)] string name);

        private readonly NativeSafeHandle _handle;

        internal NativeSafeHandle Handle
        {
            get
            {
                ThrowIfDisposed();
                return _handle;
            }
        }

        private PcdFields(NativeSafeHandle handle, int pointCount, PcdField[] fields)
        {
            _handle = handle;
            PointCount = pointCount;
            Fields = fields;
        }

        public int PointCount { get; }
        public PcdField[] Fields { get; private set; }

        public static PcdFields Load(string path)
        {
            if (path == null) throw new ArgumentNullException(nameof(path));
            return FromNative(pcdFieldsLoad(path), path);
        }

        internal static PcdFields FromNative(IntPtr pointer, string path = null)
        {
            var handle = new NativeSafeHandle(pointer, pcdFieldsDestroy);
            if (handle.IsInvalid)
            {
                handle.Dispose();
                if (path == null) throw new InvalidOperationException("The PCD filter returned no result.");
                throw new IOException("Failed to read the PCD header/data: " + path);
            }

            try
            {
                var pointCount = pcdFieldsPointCount(handle);
                if (pointCount < 0)
                    throw new IOException("Failed to read the PCD points: " + path);

                var fields = ReadFields(handle);
                return new PcdFields(handle, pointCount, fields);
            }
            catch
            {
                handle.Dispose();
                throw;
            }
        }

        private static PcdField[] ReadFields(NativeSafeHandle handle)
        {
            var fieldCount = pcdFieldsFieldCount(handle);
            if (fieldCount < 0)
                throw new IOException("Failed to read the PCD fields.");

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
            return fields;
        }

        /// <summary>Writes the current fields and data to a PCD file.</summary>
        public void Save(string path, bool binary = true)
        {
            ThrowIfDisposed();
            if (path == null) throw new ArgumentNullException(nameof(path));
            if (pcdFieldsSave(_handle, path, binary ? 1 : 0) != 0)
                throw new IOException("Failed to save the PCD file: " + path);
        }

        /// <summary>Adds or replaces a field using raw little-endian values (count values per point).</summary>
        public void SetField(string name, byte[] data, int dataType, int count)
        {
            ThrowIfDisposed();
            if (name == null) throw new ArgumentNullException(nameof(name));
            if (name.Length == 0) throw new ArgumentException("The field name must not be empty.", nameof(name));
            if (data == null) throw new ArgumentNullException(nameof(data));
            if (count <= 0) throw new ArgumentOutOfRangeException(nameof(count));

            var expected = checked(PointCount * count * ElementSize(dataType));
            if (data.Length != expected)
                throw new ArgumentException(
                    "Expected " + expected + " bytes for " + PointCount + " points, got " + data.Length + ".", nameof(data));

            if (pcdFieldsSetField(_handle, name, data, data.Length, dataType, count) != 0)
                throw new InvalidOperationException("Failed to set the PCD field '" + name + "'.");
            Fields = ReadFields(_handle);
        }

        /// <summary>Sets a Float32 field with one value per point.</summary>
        public void SetFloatField(string name, float[] values)
        {
            if (values == null) throw new ArgumentNullException(nameof(values));
            if (values.Length != PointCount)
                throw new ArgumentException("Expected one value per point.", nameof(values));

            var bytes = new byte[checked(values.Length * 4)];
            Buffer.BlockCopy(values, 0, bytes, 0, bytes.Length);
            SetField(name, bytes, Float32, 1);
        }

        /// <summary>Sets an integer field with one value per point.</summary>
        public void SetIntField(string name, int[] values, int dataType = Int32)
        {
            if (values == null) throw new ArgumentNullException(nameof(values));
            if (values.Length != PointCount)
                throw new ArgumentException("Expected one value per point.", nameof(values));
            if (dataType == Float32 || dataType == Float64)
                throw new ArgumentOutOfRangeException(nameof(dataType), "Use SetFloatField for floating-point fields.");

            var elementSize = ElementSize(dataType);
            var bytes = new byte[checked(values.Length * elementSize)];
            for (var i = 0; i < values.Length; ++i)
            {
                switch (dataType)
                {
                    case Int8:
                        bytes[i] = unchecked((byte)(sbyte)values[i]);
                        break;
                    case UInt8:
                        bytes[i] = unchecked((byte)values[i]);
                        break;
                    case Int16:
                        Buffer.BlockCopy(BitConverter.GetBytes((short)values[i]), 0, bytes, i * 2, 2);
                        break;
                    case UInt16:
                        Buffer.BlockCopy(BitConverter.GetBytes((ushort)values[i]), 0, bytes, i * 2, 2);
                        break;
                    case Int32:
                        Buffer.BlockCopy(BitConverter.GetBytes(values[i]), 0, bytes, i * 4, 4);
                        break;
                    case UInt32:
                        Buffer.BlockCopy(BitConverter.GetBytes(unchecked((uint)values[i])), 0, bytes, i * 4, 4);
                        break;
                    default:
                        throw new ArgumentOutOfRangeException(nameof(dataType));
                }
            }
            SetField(name, bytes, dataType, 1);
        }

        /// <summary>Removes a field from the PCD view.</summary>
        public void RemoveField(string name)
        {
            ThrowIfDisposed();
            if (name == null) throw new ArgumentNullException(nameof(name));
            if (pcdFieldsRemoveField(_handle, name) != 0)
                throw new ArgumentException("The PCD file has no field named '" + name + "'.", nameof(name));
            Fields = ReadFields(_handle);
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
            _handle.Dispose();
        }

        private void ThrowIfDisposed()
        {
            if (_handle.IsClosed)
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

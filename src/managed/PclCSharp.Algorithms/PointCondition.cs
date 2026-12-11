using System;
using System.Runtime.InteropServices;
using PointCloudSharp;

namespace PclCSharp
{
    /// <summary>
    /// A PCL condition tree built from <see cref="FieldComparison"/> nodes and
    /// combined with AND/OR. Use <see cref="Filter.ConditionalRemoval"/> to apply it.
    /// </summary>
    public sealed class PointCondition : IDisposable
    {
        internal const int KindXyz = 1;
        internal const int KindXyzI = 2;
        internal const int KindXyzRgb = 3;
        internal const int KindXyzRgba = 4;
        internal const int KindPointNormal = 5;

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern IntPtr conditionField(
            int kind, [MarshalAs(UnmanagedType.LPStr)] string fieldName, int op, double value);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern IntPtr conditionAnd(int kind, NativeSafeHandle left, NativeSafeHandle right);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern IntPtr conditionOr(int kind, NativeSafeHandle left, NativeSafeHandle right);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern void conditionDestroy(IntPtr condition);

        private readonly NativeSafeHandle _handle;
        private readonly int _kind;

        private PointCondition(NativeSafeHandle handle, int kind)
        {
            _handle = handle;
            _kind = kind;
        }

        internal int Kind
        {
            get
            {
                ThrowIfDisposed();
                return _kind;
            }
        }

        internal NativeSafeHandle Handle
        {
            get
            {
                ThrowIfDisposed();
                return _handle;
            }
        }

        public static PointCondition Field(
            PointCloudXYZ cloud, string fieldName, ComparisonOps op, double value)
        {
            return CreateField(cloud, KindXyz, fieldName, op, value);
        }

        public static PointCondition Field(
            PointCloudXYZI cloud, string fieldName, ComparisonOps op, double value)
        {
            return CreateField(cloud, KindXyzI, fieldName, op, value);
        }

        public static PointCondition Field(
            PointCloudXYZRGB cloud, string fieldName, ComparisonOps op, double value)
        {
            return CreateField(cloud, KindXyzRgb, fieldName, op, value);
        }

        public static PointCondition Field(
            PointCloudXYZRGBA cloud, string fieldName, ComparisonOps op, double value)
        {
            return CreateField(cloud, KindXyzRgba, fieldName, op, value);
        }

        public static PointCondition Field(
            PointCloudPointNormal cloud, string fieldName, ComparisonOps op, double value)
        {
            return CreateField(cloud, KindPointNormal, fieldName, op, value);
        }

        public PointCondition And(PointCondition other)
        {
            return Combine(other, useAnd: true);
        }

        public PointCondition Or(PointCondition other)
        {
            return Combine(other, useAnd: false);
        }

        public void Dispose()
        {
            _handle.Dispose();
        }

        private static PointCondition CreateField(
            object cloud, int kind, string fieldName, ComparisonOps op, double value)
        {
            if (cloud == null) throw new ArgumentNullException(nameof(cloud));
            if (string.IsNullOrEmpty(fieldName))
                throw new ArgumentException("The field name must not be empty.", nameof(fieldName));

            var handle = new NativeSafeHandle(
                conditionField(kind, fieldName, (int)op, value), conditionDestroy);
            if (handle.IsInvalid)
            {
                handle.Dispose();
                throw new ArgumentException(
                    "PCL cannot compare the field '" + fieldName + "' for this point type.", nameof(fieldName));
            }
            return new PointCondition(handle, kind);
        }

        private PointCondition Combine(PointCondition other, bool useAnd)
        {
            ThrowIfDisposed();
            if (other == null) throw new ArgumentNullException(nameof(other));
            if (other._kind != _kind)
                throw new ArgumentException("Conditions must use the same point type.", nameof(other));

            var native = useAnd
                ? conditionAnd(_kind, _handle, other._handle)
                : conditionOr(_kind, _handle, other._handle);
            var handle = new NativeSafeHandle(native, conditionDestroy);
            if (handle.IsInvalid)
            {
                handle.Dispose();
                throw new InvalidOperationException("Failed to combine the conditions.");
            }
            return new PointCondition(handle, _kind);
        }

        private void ThrowIfDisposed()
        {
            if (_handle.IsClosed)
                throw new ObjectDisposedException(nameof(PointCondition));
        }
    }
}

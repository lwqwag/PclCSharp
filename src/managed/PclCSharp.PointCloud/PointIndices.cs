using System;
using System.Collections.Generic;
using System.Linq;
using System.Runtime.InteropServices;
using System.Text;
using System.Threading.Tasks;

namespace PointCloudSharp
{
    public class PointIndices : IDisposable
    {
        //返回一个空的点云索引指针
        [DllImport(PointCloudNative.Library, EntryPoint = "CreatePointIndices", ExactSpelling = true)]
        public static extern IntPtr CreatePointIndices();

        //删除指针
        [DllImport(PointCloudNative.Library, EntryPoint = "DeletePointIndices", ExactSpelling = true)]
        public static extern void DeletePointIndices(IntPtr PointIndicesPointer);
        //返回点云索引总共有几个
        [DllImport(PointCloudNative.Library, EntryPoint = "CountPointIndices", ExactSpelling = true)]
        public static extern int CountPointIndices(IntPtr PointIndicesPointer);


        //根据指定的序号返回对应的点云索引指针
        [DllImport(PointCloudNative.Library, EntryPoint = "getPointIndice", ExactSpelling = true)]
        public static extern IntPtr getPointIndice(IntPtr PointIndicesPointer, int pos);
        //根据指定的序号，返回这个点云索引总共有多少个点
        [DllImport(PointCloudNative.Library, EntryPoint = "getSizeOfIndice", ExactSpelling = true)]
        public static extern int getSizeOfIndice(IntPtr PointIndicesPointer, int pos);

        [DllImport(PointCloudNative.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int pointIndicesCopy(NativeSafeHandle handle, int index, [Out] int[] output, int capacity);


        //字段
        private readonly NativeSafeHandle _handle;
        public int Size => CountPointIndices(Handle);
        //析构之后可能出错
        public IntPtr PointIndicesPointer
        {
            get
            {
                return Handle;
            }

        }

        ///@brief 无参构造函数
        ///@details 初始化一个空的点云对象
        public PointIndices()
        {
            _handle = new NativeSafeHandle(CreatePointIndices(), DeletePointIndices);
        }


        ///@brief 无参析构函数
        ///@details 内存管理。当对象的生存期结束时，释放掉点云对象内存。这里容易出现野指针，万分注意！

        ///@brief 根据索引获得对应的点索引指针
        ///@param index 索引号
        public IntPtr GetPointIndice(int index)
        {
            return getPointIndice(Handle, index);
        }

        ///@brief 根据索引获得对应点云簇索引的总大小
        ///@param index 索引号
        public int GetSizeOfIndice(int index)
        {
            return getSizeOfIndice(Handle, index);
        }

        /// <summary>Returns a managed copy of the zero-based point indices for the selected cluster.</summary>
        public int[] GetIndices(int index)
        {
            ThrowIfDisposed();
            int count = pointIndicesCopy(_handle, index, null, 0);
            if (count == -1) throw new ArgumentOutOfRangeException(nameof(index));
            if (count < 0) throw new InvalidOperationException("Could not read the cluster size.");
            if (count == 0) return Array.Empty<int>();

            var indices = new int[count];
            if (pointIndicesCopy(_handle, index, indices, count) != count)
                throw new InvalidOperationException("Could not copy the cluster indices.");
            return indices;
        }


        public void Dispose()
        {
            _handle.Dispose();
        }

        private void ThrowIfDisposed()
        {
            if (_handle.IsClosed)
                throw new ObjectDisposedException(nameof(PointIndices));
        }

        private IntPtr Handle
        {
            get
            {
                ThrowIfDisposed();
                return _handle.DangerousGetHandle();
            }
        }

    }
}

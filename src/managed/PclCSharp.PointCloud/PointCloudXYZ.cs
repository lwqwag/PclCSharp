using System;
using System.Runtime.InteropServices;

/*
 * Copyright (c) 2022, 舒登登
 * All rights reserved.
 * Auther:舒登登(ShuDengdeng)
 * Email:2237380450@qq.com
 * 给用户提供Pcl数据结构PointCloudXYZ的接口
 */

namespace PointCloudSharp
{
    public class PointCloudXYZ : IDisposable
    {
        //返回一个空的点云对象指针
        [DllImport(PointCloudNative.Library, EntryPoint = "CreatePointCloud", ExactSpelling = true)]
        public static extern IntPtr CreatePointCloud();
        //从文件中加载点云，返回对应的点云对象指针
        [DllImport(PointCloudNative.Library, EntryPoint = "loadPcFile", ExactSpelling = true)]
        public static extern IntPtr loadPcFile([MarshalAs(UnmanagedType.LPStr)] string path);
        //删除点云指针
        [DllImport(PointCloudNative.Library, EntryPoint = "DeletePointCloud", ExactSpelling = true)]
        public static extern void DeletePointCloud(IntPtr PointCloudPointer);
        //返回点云大小
        [DllImport(PointCloudNative.Library, EntryPoint = "CountPointCloud", ExactSpelling = true)]
        public static extern int CountPointCloud(IntPtr PointCloudPointer);
        //返回点云的宽
        [DllImport(PointCloudNative.Library, EntryPoint = "getPointCloudW", ExactSpelling = true)]
        public static extern int getPointCloudW(IntPtr PointCloudPointer);
        //返回点云的高
        [DllImport(PointCloudNative.Library, EntryPoint = "getPointCloudH", ExactSpelling = true)]
        public static extern int getPointCloudH(IntPtr PointCloudPointer);
        //返回点云xyz的极值
        [DllImport(PointCloudNative.Library, EntryPoint = "getMinMaxXYZ", ExactSpelling = true)]
        public static extern void getMinMaxXYZ(IntPtr PointCloudPointer, double[] out_res);


        //返回点云对应索引的X
        [DllImport(PointCloudNative.Library, EntryPoint = "getX", ExactSpelling = true)]
        public static extern double getX(IntPtr PointCloudPointer, int index);
        //返回点云对应索引的Y
        [DllImport(PointCloudNative.Library, EntryPoint = "getY", ExactSpelling = true)]
        public static extern double getY(IntPtr PointCloudPointer, int index);
        //返回点云对应索引的Z
        [DllImport(PointCloudNative.Library, EntryPoint = "getZ", ExactSpelling = true)]
        public static extern double getZ(IntPtr PointCloudPointer, int index);

        //改变点云对应索引的X
        [DllImport(PointCloudNative.Library, EntryPoint = "setX", ExactSpelling = true)]
        public static extern void setX(IntPtr PointCloudPointer, int index, double x);
        //改变点云对应索引的y
        [DllImport(PointCloudNative.Library, EntryPoint = "setY", ExactSpelling = true)]
        public static extern void setY(IntPtr PointCloudPointer, int index, double y);
        //改变点云对应索引的z
        [DllImport(PointCloudNative.Library, EntryPoint = "setZ", ExactSpelling = true)]
        public static extern void setZ(IntPtr PointCloudPointer, int index, double z);

        //改变点云大小
        [DllImport(PointCloudNative.Library, EntryPoint = "reSize", ExactSpelling = true)]
        public static extern void reSize(IntPtr PointCloudPointer, int size);
        //压入一个点
        [DllImport(PointCloudNative.Library, EntryPoint = "push", ExactSpelling = true)]
        public static extern void push(IntPtr PointCloudPointer, double x, double y, double z);
        //弹出一个点
        [DllImport(PointCloudNative.Library, EntryPoint = "pop", ExactSpelling = true)]
        public static extern void pop(IntPtr PointCloudPointer);
        //清空所有点
        [DllImport(PointCloudNative.Library, EntryPoint = "clear", ExactSpelling = true)]
        public static extern void clear(IntPtr PointCloudPointer);

        [DllImport(PointCloudNative.Library, EntryPoint = "setPointCloudW", ExactSpelling = true)]
        public static extern void setPointCloudW(IntPtr PointCloudPointer, int width);
        [DllImport(PointCloudNative.Library, EntryPoint = "setPointCloudH", ExactSpelling = true)]
        public static extern void setPointCloudH(IntPtr PointCloudPointer, int height);
        [DllImport(PointCloudNative.Library, EntryPoint = "getPointCloudIsDense", ExactSpelling = true)]
        public static extern int getPointCloudIsDense(IntPtr PointCloudPointer);
        [DllImport(PointCloudNative.Library, EntryPoint = "setPointCloudIsDense", ExactSpelling = true)]
        public static extern void setPointCloudIsDense(IntPtr PointCloudPointer, int isDense);
        [DllImport(PointCloudNative.Library, EntryPoint = "resizeOrganized", ExactSpelling = true)]
        public static extern void resizeOrganized(IntPtr PointCloudPointer, int width, int height);


        private readonly NativeSafeHandle _handle;

        public int Width
        {
            get => getPointCloudW(Handle);
            set
            {
                if (value < 0) throw new ArgumentOutOfRangeException(nameof(value));
                setPointCloudW(Handle, value);
            }
        }

        public int Height
        {
            get => getPointCloudH(Handle);
            set
            {
                if (value < 0) throw new ArgumentOutOfRangeException(nameof(value));
                setPointCloudH(Handle, value);
            }
        }

        /// <summary>Gets or sets the PCL is_dense flag (no invalid points).</summary>
        public bool IsDense
        {
            get => getPointCloudIsDense(Handle) != 0;
            set => setPointCloudIsDense(Handle, value ? 1 : 0);
        }

        public int Size => CountPointCloud(Handle);
        public IntPtr PointCloudXYZPointer => Handle;

        public PointCloudXYZ()
        {
            _handle = new NativeSafeHandle(CreatePointCloud(), DeletePointCloud);
        }

        public PointCloudXYZ(string path)
        {
            _handle = new NativeSafeHandle(loadPcFile(path), DeletePointCloud);
        }

        private PointBuffer<PointXYZ> Points => new PointBuffer<PointXYZ>(_handle);

        public PointXYZ this[int index]
        {
            get => Points.Read(index);
            set => Points.Write(index, value);
        }

        public void Add(PointXYZ point) => Points.Add(point);
        public void AddRange(PointXYZ[] points) => Points.AddRange(points);
        public PointXYZ[] ToArray() => Points.ToArray(Size);
        public int CopyTo(PointXYZ[] destination) => Points.CopyTo(destination);

#if NET8_0_OR_GREATER
        public void AddRange(ReadOnlySpan<PointXYZ> points) => Points.AddRange(points);
        public int CopyTo(Span<PointXYZ> destination) => Points.CopyTo(destination);
#endif

        ///@brief 获得某点的X值
        ///@param index 点的索引号
        public double GetX(int index)
        {
            return getX(Handle, index);
        }

        ///@brief 获得某点的Y值
        ///@param index 点的索引号
        public double GetY(int index)
        {
            return getY(Handle, index);
        }

        ///@brief 获得某点的Z值
        ///@param index 点的索引号
        public double GetZ(int index)
        {
            return getZ(Handle, index);
        }

        ///@brief 根据索引改变某点的X值
        ///@param index 点的索引号
        ///@param x 想要改变的值
        public void SetX(int index, double x)
        {
            setX(Handle, index, x);
        }

        ///@brief 根据索引改变某点的Y值
        ///@param index 点的索引号
        ///@param y 想要改变的值
        public void SetY(int index, double y)
        {
            setY(Handle, index, y);
        }

        ///@brief 根据索引改变某点的Z值
        ///@param index 点的索引号
        ///@param z 想要改变的值
        public void SetZ(int index, double z)
        {
            setZ(Handle, index, z);
        }

        ///@brief 重置点云大小
        ///@param size 点云的大小
        public void ReSize(int size)
        {
            reSize(Handle, size);
        }

        ///@brief 压入一个点，压入的位置在元素最后面
        ///@param x 压入点的x值
        ///@param y 压入点的y值
        ///@param z 压入点的z值
        public void Push(double x, double y, double z)
        {
            push(Handle, x, y, z);
        }

        ///@brief 弹出一个点，类似于出栈，弹出的是元素中最后一个点
        public void Pop()
        {
            pop(Handle);
        }

        ///@brief 清空点云对象中所有点，对象的size属性变为0
        public void Clear()
        {
            clear(Handle);
        }

        /// <summary>Sets the Width/Height metadata without changing the point count.</summary>
        public void SetSize(int width, int height)
        {
            if (width < 0) throw new ArgumentOutOfRangeException(nameof(width));
            if (height < 0) throw new ArgumentOutOfRangeException(nameof(height));
            setPointCloudW(Handle, width);
            setPointCloudH(Handle, height);
        }

        /// <summary>
        /// Builds an organized cloud of <paramref name="width"/> x <paramref name="height"/> points.
        /// The point buffer is resized (new points are zero-initialized); existing points are kept in order.
        /// </summary>
        public void ResizeOrganized(int width, int height)
        {
            if (width < 0) throw new ArgumentOutOfRangeException(nameof(width));
            if (height < 0) throw new ArgumentOutOfRangeException(nameof(height));
            resizeOrganized(Handle, width, height);
        }

        /// <summary>Returns the point index of an organized cloud for the given row and column.</summary>
        public int GetIndex(int row, int column)
        {
            if (row < 0 || row >= Height) throw new ArgumentOutOfRangeException(nameof(row));
            int width = Width;
            if (column < 0 || column >= width) throw new ArgumentOutOfRangeException(nameof(column));
            return row * width + column;
        }

        ///@brief 获得点云中的极值
        ///@param out_res 极值结果
        ///@details 使用一个double数组保存结果，大小为6.其中，
        ///第一第二个元素依次是x的最小值、最大值，第三第四个元素是y的最小最大值，后面依次类推
        public void GetMinMaxXYZ(double[] out_res)
        {
            getMinMaxXYZ(Handle, out_res);
        }

        public void Dispose()
        {
            _handle.Dispose();
        }

        private void ThrowIfDisposed()
        {
            if (_handle.IsClosed)
                throw new ObjectDisposedException(nameof(PointCloudXYZ));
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

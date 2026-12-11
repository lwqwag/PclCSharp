using System;
using System.Collections.Generic;
using System.Linq;
using System.Runtime.InteropServices;
using System.Text;
using System.Threading.Tasks;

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
        public static extern IntPtr loadPcFile([MarshalAs(UnmanagedType.LPStr)]string path);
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
        public static extern void getMinMaxXYZ(IntPtr PointCloudPointer,double[] out_res);
       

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
        public static extern void setX(IntPtr PointCloudPointer, int index,double x);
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


        //字段
        private readonly NativeSafeHandle _handle;
        private int _Width;
        private int _Height;
        private int _Size;
        //private double[] _MinMaxXYZ;
        //private double _MinX;
        //private double _MinY;
        //private double _MinZ;
        //private double _MaxX;
        //private double _MaxY;
        //private double _MaxZ;


        //不用布尔值bool是因为C#中bool占4个字节，C++中占1个字节，直接传递会因为字节不一样出错
        // 声明width属性
        public int Width
        {
            get
            {
                _Width = getPointCloudW(Handle);
                return _Width;
            }
            set
            {
                if (value < 0)
                    throw new ArgumentOutOfRangeException(nameof(value));
                setPointCloudW(Handle, value);
            }

        }
        // 声明 Height 属性
        public int Height
        {
            get
            {
                _Height = getPointCloudH(Handle);
                return _Height;
            }
            set
            {
                if (value < 0)
                    throw new ArgumentOutOfRangeException(nameof(value));
                setPointCloudH(Handle, value);
            }

        }

        /// <summary>Gets or sets the PCL <c>is_dense</c> flag (no invalid points).</summary>
        public bool IsDense
        {
            get { return getPointCloudIsDense(Handle) != 0; }
            set { setPointCloudIsDense(Handle, value ? 1 : 0); }
        }
        // 声明 size 属性
        public int Size
        {
            get
            {
                _Size = CountPointCloud(Handle);
                return _Size;
            }

        }

        //// 声明 MinX 属性
        //public double MinX
        //{
        //    get
        //    {
                  //TODO
                  //2022626
        //        //备忘录技巧，如果_MinMaxXYZ的值不为0，认为前面已经计算过极值了，就不需要再重复计算
        //        //有一个问题，点云对象改变了，_MinMaxXYZ值也不为0，但是此时需要重新计算，需要解决这个问题
        //        //if (_MinMaxXYZ[0] != 0)
        //        //{
        //        //    return _MinMaxXYZ[0];
        //        //}
                
        //        getMinMaxXYZ(Handle, _MinMaxXYZ);
        //        return _MinMaxXYZ[0];
        //    }

        //}

        //析构之后可能出错,目前都运行良好。他日若有问题，优先检查指针问题
        public IntPtr PointCloudXYZPointer
        {
            get
            {
                return Handle;
            }

        }

        ///@brief 无参构造函数
        ///@details 初始化一个空的点云对象
        public PointCloudXYZ()
        {
            //_MinMaxXYZ = new double[6] { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,};
            
            _handle = new NativeSafeHandle(CreatePointCloud(), DeletePointCloud);
        }

        ///@brief 有参构造函数
        ///@details 传入点云文件地址，加载对应的点云对象到Handle中
        ///@param path 点云文件路径
        public PointCloudXYZ(string path)
        {
            //_MinMaxXYZ = new double[6] { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, };
            _handle = new NativeSafeHandle(loadPcFile(path), DeletePointCloud);

        }
        ///@brief 无参析构函数
        ///@details 内存管理。当对象的生存期结束时，释放掉点云对象内存。这里容易出现野指针，万分注意！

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
        public void SetX(int index,double x)
        {
            setX(Handle, index,x);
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
            if (column < 0 || column >= Width) throw new ArgumentOutOfRangeException(nameof(column));
            return row * Width + column;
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

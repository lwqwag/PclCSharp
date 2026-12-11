#pragma once
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <iostream>
#include <string>
#include <pcl/io/ply_io.h>
#include <pcl/io/pcd_io.h>
#include <pcl/common/common.h>
#include <cstdint>
#include <limits>

/*
 * Copyright (c) 2022, 舒登登
 * All rights reserved.
 * Auther:舒登登(ShuDengdeng)
 * Email:2237380450@qq.com
 * 给C#层提供Pcl数据结构的接口
 */

using namespace std;

//定义导出方式：以C语言的方式导出，因为C语言方式函数名保持不变
#define EXTERNC extern "C"
//定义dll导出方式，此处是导出，如果是导入则为dllinport
#define HEAD EXTERNC __declspec(dllexport)
//定义调用约定，此处选择标准调用约定，也可以用c调用约定
#define CallingConvention __stdcall

//不同数据结构的宏
#define POINTXYZ 1
#define POINTINDICES 1
#define POINTXYZRGB 0

/*PointCloudXYZ的相关函数接口*/
#if POINTXYZ
//返回该类的指针
HEAD pcl::PointCloud<pcl::PointXYZ> * CallingConvention CreatePointCloud()
{
	return new pcl::PointCloud<pcl::PointXYZ>();
}
//从点云文件中加载点云
HEAD pcl::PointCloud<pcl::PointXYZ> * CallingConvention loadPcFile(char * path)
{
	pcl::PointCloud<pcl::PointXYZ> * cloud = new pcl::PointCloud<pcl::PointXYZ>();

	if (pcl::io::loadPLYFile(path, *cloud) == -1)
	{
		pcl::PointXYZ p(0, 0, 0);
		cloud->points.push_back(p);
		return cloud;
	}
	else
	{
		return cloud;
	}

}
//删除点云指针
HEAD void CallingConvention DeletePointCloud(pcl::PointCloud<pcl::PointXYZ> * pc)
{
	delete  pc;
}
//返回点云大小
HEAD int CallingConvention CountPointCloud(pcl::PointCloud<pcl::PointXYZ> * pc)
{
	return  pc->size();
}

//返回点云高度
HEAD int CallingConvention getPointCloudH(pcl::PointCloud<pcl::PointXYZ> * pc)
{
	return  pc->height;
}

//返回点云宽度
HEAD int CallingConvention getPointCloudW(pcl::PointCloud<pcl::PointXYZ> * pc)
{
	return  pc->width;
}

//返回点云xyz的极值
HEAD void CallingConvention getMinMaxXYZ(pcl::PointCloud<pcl::PointXYZ> * pc,double * out_res)
{
	pcl::PointXYZ minp(0, 0, 0);
	pcl::PointXYZ maxp(0, 0, 0);
	pcl::getMinMax3D(*pc, minp, maxp);
	out_res[0] = minp.x;//最小x
	out_res[1] = maxp.x;//最大x
	out_res[2] = minp.y;//最小y
	out_res[3] = maxp.y;//最大y
	out_res[4] = minp.z;//最小z
	out_res[5] = maxp.z;//最大z


}

//返回索引index的X值
HEAD double CallingConvention getX(pcl::PointCloud<pcl::PointXYZ> * pc, int index)
{
	return  pc->points[index].x;
}
//返回索引index的Y值
HEAD double CallingConvention getY(pcl::PointCloud<pcl::PointXYZ> * pc, int index)
{
	return  pc->points[index].y;
}
//返回索引index的Z值
HEAD double CallingConvention getZ(pcl::PointCloud<pcl::PointXYZ> * pc, int index)
{
	return  pc->points[index].z;
}
//改变索引index的X值
HEAD void CallingConvention setX(pcl::PointCloud<pcl::PointXYZ> * pc, int index,double x)
{
	pc->points[index].x = x;
}
//改变索引index的X值
HEAD void CallingConvention setY(pcl::PointCloud<pcl::PointXYZ> * pc, int index, double y)
{
	pc->points[index].y = y;
}
//改变索引index的X值
HEAD void CallingConvention setZ(pcl::PointCloud<pcl::PointXYZ> * pc, int index, double z)
{
	pc->points[index].z = z;
}

//改变点云的大小

// Set the width metadata without changing the point count.
HEAD void CallingConvention setPointCloudW(pcl::PointCloud<pcl::PointXYZ> * pc, int width)
{
	if (pc != nullptr && width >= 0)
	{
		pc->width = static_cast<std::uint32_t>(width);
	}
}

// Set the height metadata without changing the point count.
HEAD void CallingConvention setPointCloudH(pcl::PointCloud<pcl::PointXYZ> * pc, int height)
{
	if (pc != nullptr && height >= 0)
	{
		pc->height = static_cast<std::uint32_t>(height);
	}
}

// Read the is_dense flag.
HEAD int CallingConvention getPointCloudIsDense(pcl::PointCloud<pcl::PointXYZ> * pc)
{
	return (pc != nullptr && pc->is_dense) ? 1 : 0;
}

// Set the is_dense flag.
HEAD void CallingConvention setPointCloudIsDense(pcl::PointCloud<pcl::PointXYZ> * pc, int is_dense)
{
	if (pc != nullptr)
	{
		pc->is_dense = (is_dense != 0);
	}
}

// Build an organized cloud: set width/height and resize the points to width*height.
HEAD void CallingConvention resizeOrganized(pcl::PointCloud<pcl::PointXYZ> * pc, int width, int height)
{
	if (pc == nullptr || width < 0 || height < 0)
	{
		return;
	}
	const std::size_t total = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
	if (total > static_cast<std::size_t>(std::numeric_limits<int>::max()))
	{
		return;
	}
	pc->points.resize(total);
	pc->width = static_cast<std::uint32_t>(width);
	pc->height = static_cast<std::uint32_t>(height);
}

HEAD void CallingConvention reSize(pcl::PointCloud<pcl::PointXYZ> * pc, int size)
{
	if (pc == nullptr || size < 0)
	{
		return;
	}
	pc->points.resize(static_cast<std::size_t>(size));
	pc->width = static_cast<std::uint32_t>(size);
	pc->height = size > 0 ? 1 : 0;

}
//压入一个点
HEAD void CallingConvention push(pcl::PointCloud<pcl::PointXYZ> * pc, double x, double y, double z)
{
	if (pc == nullptr)
	{
		return;
	}
	pcl::PointXYZ p(x, y, z);
	pc->points.push_back(p);
	pc->width = static_cast<std::uint32_t>(pc->size());
	pc->height = 1;

}
//弹出一个点
HEAD void CallingConvention pop(pcl::PointCloud<pcl::PointXYZ> * pc)
{
	if (pc == nullptr || pc->points.empty())
	{
		return;
	}
	pc->points.pop_back();
	pc->width = static_cast<std::uint32_t>(pc->size());
	pc->height = pc->points.empty() ? 0 : 1;

}

//清空点云对象中所有点
HEAD void CallingConvention clear(pcl::PointCloud<pcl::PointXYZ> * pc)
{
	if (pc == nullptr)
	{
		return;
	}
	pc->clear();
	pc->width = 0;
	pc->height = 0;
	pc->is_dense = true;

}

#endif


/*PointIndices的相关函数接口*/
#if POINTINDICES
//返回点云索引向量的指针
HEAD vector<pcl::PointIndices> * CallingConvention CreatePointIndices()
{
	return new vector<pcl::PointIndices>();
}
//删除指针
HEAD void CallingConvention DeletePointIndices(vector<pcl::PointIndices> * in_indice)
{
	delete in_indice;
}
//返回点云索引的大小
HEAD int CallingConvention CountPointIndices(vector<pcl::PointIndices> * in_indice)
{
	return in_indice->size();
}

HEAD pcl::PointIndices * CallingConvention getPointIndice(vector<pcl::PointIndices> * in_indice, int pos)
{
	pcl::PointIndices * indices = new pcl::PointIndices();
	*indices = (*in_indice)[pos];
	return indices;
}

HEAD int CallingConvention getSizeOfIndice(vector<pcl::PointIndices> * in_indice, int pos)
{
	return (*in_indice)[pos].indices.size();
}
#endif


/*PointXYZRGB的相关函数接口,尝试使用模板编程，增加泛化性*/
#if POINTXYZRGB
//返回该类的指针

HEAD pcl::PointCloud<pcl::PointXYZ> * CallingConvention CreatePointCloud()
{
	return new pcl::PointCloud<pcl::PointXYZ>();
}
//从点云文件中加载点云
HEAD pcl::PointCloud<pcl::PointXYZ> * CallingConvention loadPcFile(char * path)
{
	pcl::PointCloud<pcl::PointXYZ> * cloud = new pcl::PointCloud<pcl::PointXYZ>();

	if (pcl::io::loadPLYFile(path, *cloud) == -1)
	{
		pcl::PointXYZ p(0, 0, 0);
		cloud->points.push_back(p);
		return cloud;
	}
	else
	{
		return cloud;
	}

}

#endif
#include "pcl_csharp/cloud_api.h"

#include <pcl/filters/conditional_removal.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <string>

namespace
{
    enum PointKind : int
    {
        Xyz = 1,
        XyzI = 2,
        XyzRgb = 3,
        XyzRgba = 4,
        PointNormal = 5
    };

    struct ConditionHandle
    {
        int kind = 0;
        pcl::ConditionBase<pcl::PointXYZ>::Ptr xyz;
        pcl::ConditionBase<pcl::PointXYZI>::Ptr xyzi;
        pcl::ConditionBase<pcl::PointXYZRGB>::Ptr rgb;
        pcl::ConditionBase<pcl::PointXYZRGBA>::Ptr rgba;
        pcl::ConditionBase<pcl::PointNormal>::Ptr pointNormal;
    };

    bool validCompareOp(int op)
    {
        return op >= pcl::ComparisonOps::GT && op <= pcl::ComparisonOps::EQ;
    }

    template <typename PointT>
    typename pcl::ConditionBase<PointT>::Ptr makeFieldCondition(
        const char* fieldName, pcl::ComparisonOps::CompareOp op, double value)
    {
        typename pcl::FieldComparison<PointT>::Ptr comparison(
            new pcl::FieldComparison<PointT>(fieldName, op, value));
        if (!comparison->isCapable())
            return nullptr;

        typename pcl::ConditionAnd<PointT>::Ptr condition(new pcl::ConditionAnd<PointT>());
        condition->addComparison(comparison);
        return condition;
    }

    template <typename PointT>
    typename pcl::ConditionBase<PointT>::Ptr combineConditions(
        const typename pcl::ConditionBase<PointT>::Ptr& left,
        const typename pcl::ConditionBase<PointT>::Ptr& right,
        bool useAnd)
    {
        if (!left || !right)
            return nullptr;

        typename pcl::ConditionBase<PointT>::Ptr result;
        if (useAnd)
        {
            typename pcl::ConditionAnd<PointT>::Ptr condition(new pcl::ConditionAnd<PointT>());
            condition->addCondition(left);
            condition->addCondition(right);
            result = condition;
        }
        else
        {
            typename pcl::ConditionOr<PointT>::Ptr condition(new pcl::ConditionOr<PointT>());
            condition->addCondition(left);
            condition->addCondition(right);
            result = condition;
        }
        return result;
    }

    template <typename PointT>
    int applyRemoval(
        const pcl::PointCloud<PointT>* input,
        pcl::PointCloud<PointT>* output,
        const typename pcl::ConditionBase<PointT>::Ptr& condition,
        int keepOrganized)
    {
        if (!input || !output || !condition)
            return pcl_csharp::invalid_argument;

        try
        {
            typename pcl::PointCloud<PointT>::Ptr cloud(new pcl::PointCloud<PointT>(*input));
            pcl::ConditionalRemoval<PointT> filter;
            filter.setInputCloud(cloud);
            filter.setCondition(condition);
            filter.setKeepOrganized(keepOrganized != 0);
            filter.filter(*output);
            return 0;
        }
        catch (...)
        {
            return pcl_csharp::algorithm_failed;
        }
    }
}

PCL_CSHARP_EXPORT void* __stdcall conditionField(
    int kind, const char* fieldName, int op, double value)
{
    if (!fieldName || fieldName[0] == '\0' || !validCompareOp(op))
        return nullptr;

    try
    {
        auto* handle = new ConditionHandle;
        handle->kind = kind;
        const auto compareOp = static_cast<pcl::ComparisonOps::CompareOp>(op);

        switch (kind)
        {
            case Xyz:
                handle->xyz = makeFieldCondition<pcl::PointXYZ>(fieldName, compareOp, value);
                if (!handle->xyz)
                {
                    delete handle;
                    return nullptr;
                }
                return handle;
            case XyzI:
                handle->xyzi = makeFieldCondition<pcl::PointXYZI>(fieldName, compareOp, value);
                if (!handle->xyzi)
                {
                    delete handle;
                    return nullptr;
                }
                return handle;
            case XyzRgb:
                handle->rgb = makeFieldCondition<pcl::PointXYZRGB>(fieldName, compareOp, value);
                if (!handle->rgb)
                {
                    delete handle;
                    return nullptr;
                }
                return handle;
            case XyzRgba:
                handle->rgba = makeFieldCondition<pcl::PointXYZRGBA>(fieldName, compareOp, value);
                if (!handle->rgba)
                {
                    delete handle;
                    return nullptr;
                }
                return handle;
            case PointNormal:
                handle->pointNormal = makeFieldCondition<pcl::PointNormal>(fieldName, compareOp, value);
                if (!handle->pointNormal)
                {
                    delete handle;
                    return nullptr;
                }
                return handle;
            default:
                delete handle;
                return nullptr;
        }
    }
    catch (...)
    {
        return nullptr;
    }
}

PCL_CSHARP_EXPORT void* __stdcall conditionAnd(int kind, void* left, void* right)
{
    auto* first = static_cast<ConditionHandle*>(left);
    auto* second = static_cast<ConditionHandle*>(right);
    if (!first || !second || first->kind != kind || second->kind != kind)
        return nullptr;

    try
    {
        auto* result = new ConditionHandle;
        result->kind = kind;
        switch (kind)
        {
            case Xyz:
                result->xyz = combineConditions<pcl::PointXYZ>(first->xyz, second->xyz, true);
                break;
            case XyzI:
                result->xyzi = combineConditions<pcl::PointXYZI>(first->xyzi, second->xyzi, true);
                break;
            case XyzRgb:
                result->rgb = combineConditions<pcl::PointXYZRGB>(first->rgb, second->rgb, true);
                break;
            case XyzRgba:
                result->rgba = combineConditions<pcl::PointXYZRGBA>(first->rgba, second->rgba, true);
                break;
            case PointNormal:
                result->pointNormal = combineConditions<pcl::PointNormal>(first->pointNormal, second->pointNormal, true);
                break;
            default:
                delete result;
                return nullptr;
        }
        return result;
    }
    catch (...)
    {
        return nullptr;
    }
}

PCL_CSHARP_EXPORT void* __stdcall conditionOr(int kind, void* left, void* right)
{
    auto* first = static_cast<ConditionHandle*>(left);
    auto* second = static_cast<ConditionHandle*>(right);
    if (!first || !second || first->kind != kind || second->kind != kind)
        return nullptr;

    try
    {
        auto* result = new ConditionHandle;
        result->kind = kind;
        switch (kind)
        {
            case Xyz:
                result->xyz = combineConditions<pcl::PointXYZ>(first->xyz, second->xyz, false);
                break;
            case XyzI:
                result->xyzi = combineConditions<pcl::PointXYZI>(first->xyzi, second->xyzi, false);
                break;
            case XyzRgb:
                result->rgb = combineConditions<pcl::PointXYZRGB>(first->rgb, second->rgb, false);
                break;
            case XyzRgba:
                result->rgba = combineConditions<pcl::PointXYZRGBA>(first->rgba, second->rgba, false);
                break;
            case PointNormal:
                result->pointNormal = combineConditions<pcl::PointNormal>(first->pointNormal, second->pointNormal, false);
                break;
            default:
                delete result;
                return nullptr;
        }
        return result;
    }
    catch (...)
    {
        return nullptr;
    }
}

PCL_CSHARP_EXPORT void __stdcall conditionDestroy(void* condition)
{
    delete static_cast<ConditionHandle*>(condition);
}

PCL_CSHARP_EXPORT int __stdcall conditionalRemoval(
    void* input, void* output, int kind, void* condition, int keepOrganized)
{
    auto* handle = static_cast<ConditionHandle*>(condition);
    if (!handle || handle->kind != kind)
        return pcl_csharp::invalid_argument;

    switch (kind)
    {
        case Xyz:
            return applyRemoval<pcl::PointXYZ>(
                static_cast<const pcl::PointCloud<pcl::PointXYZ>*>(input),
                static_cast<pcl::PointCloud<pcl::PointXYZ>*>(output), handle->xyz, keepOrganized);
        case XyzI:
            return applyRemoval<pcl::PointXYZI>(
                static_cast<const pcl::PointCloud<pcl::PointXYZI>*>(input),
                static_cast<pcl::PointCloud<pcl::PointXYZI>*>(output), handle->xyzi, keepOrganized);
        case XyzRgb:
            return applyRemoval<pcl::PointXYZRGB>(
                static_cast<const pcl::PointCloud<pcl::PointXYZRGB>*>(input),
                static_cast<pcl::PointCloud<pcl::PointXYZRGB>*>(output), handle->rgb, keepOrganized);
        case XyzRgba:
            return applyRemoval<pcl::PointXYZRGBA>(
                static_cast<const pcl::PointCloud<pcl::PointXYZRGBA>*>(input),
                static_cast<pcl::PointCloud<pcl::PointXYZRGBA>*>(output), handle->rgba, keepOrganized);
        case PointNormal:
            return applyRemoval<pcl::PointNormal>(
                static_cast<const pcl::PointCloud<pcl::PointNormal>*>(input),
                static_cast<pcl::PointCloud<pcl::PointNormal>*>(output), handle->pointNormal, keepOrganized);
        default:
            return pcl_csharp::invalid_argument;
    }
}

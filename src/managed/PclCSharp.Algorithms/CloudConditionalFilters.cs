using System;
using System.Runtime.InteropServices;
using PointCloudSharp;

namespace PclCSharp
{
    /// <summary>Conditional removal with PCL FieldComparison / ConditionAnd / ConditionOr trees.</summary>
    public partial class Filter
    {
        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int conditionalRemoval(
            IntPtr input, IntPtr output, int kind, NativeSafeHandle condition, int keepOrganized);

        public static void ConditionalRemoval(
            PointCloudXYZ input, PointCloudXYZ output, PointCondition condition, bool keepOrganized = false)
        {
            EnsureClouds(input, output);
            EnsureCondition(condition, PointCondition.KindXyz);
            var status = conditionalRemoval(
                input.PointCloudXYZPointer, output.PointCloudXYZPointer,
                PointCondition.KindXyz, condition.Handle, keepOrganized ? 1 : 0);
            Complete(status, input, output, nameof(ConditionalRemoval));
        }

        public static void ConditionalRemoval(
            PointCloudXYZI input, PointCloudXYZI output, PointCondition condition, bool keepOrganized = false)
        {
            EnsureClouds(input, output);
            EnsureCondition(condition, PointCondition.KindXyzI);
            var status = conditionalRemoval(
                input.PointCloudXYZIPointer, output.PointCloudXYZIPointer,
                PointCondition.KindXyzI, condition.Handle, keepOrganized ? 1 : 0);
            Complete(status, input, output, nameof(ConditionalRemoval));
        }

        public static void ConditionalRemoval(
            PointCloudXYZRGB input, PointCloudXYZRGB output, PointCondition condition, bool keepOrganized = false)
        {
            EnsureClouds(input, output);
            EnsureCondition(condition, PointCondition.KindXyzRgb);
            var status = conditionalRemoval(
                input.PointCloudXYZRGBPointer, output.PointCloudXYZRGBPointer,
                PointCondition.KindXyzRgb, condition.Handle, keepOrganized ? 1 : 0);
            Complete(status, input, output, nameof(ConditionalRemoval));
        }

        public static void ConditionalRemoval(
            PointCloudXYZRGBA input, PointCloudXYZRGBA output, PointCondition condition, bool keepOrganized = false)
        {
            EnsureClouds(input, output);
            EnsureCondition(condition, PointCondition.KindXyzRgba);
            var status = conditionalRemoval(
                input.PointCloudXYZRGBAPointer, output.PointCloudXYZRGBAPointer,
                PointCondition.KindXyzRgba, condition.Handle, keepOrganized ? 1 : 0);
            Complete(status, input, output, nameof(ConditionalRemoval));
        }

        public static void ConditionalRemoval(
            PointCloudPointNormal input, PointCloudPointNormal output,
            PointCondition condition, bool keepOrganized = false)
        {
            EnsureClouds(input, output);
            EnsureCondition(condition, PointCondition.KindPointNormal);
            var status = conditionalRemoval(
                input.PointCloudPointNormalPointer, output.PointCloudPointNormalPointer,
                PointCondition.KindPointNormal, condition.Handle, keepOrganized ? 1 : 0);
            Complete(status, input, output, nameof(ConditionalRemoval));
        }

        private static void EnsureCondition(PointCondition condition, int kind)
        {
            if (condition == null) throw new ArgumentNullException(nameof(condition));
            if (condition.Kind != kind)
                throw new ArgumentException("The condition uses a different point type than the cloud.", nameof(condition));
        }
    }
}

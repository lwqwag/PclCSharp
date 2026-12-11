using System;
using PointCloudSharp;

namespace PclCSharp
{
    /// <summary>Conversions between the managed <see cref="PointNormal"/> array and a normal cloud.</summary>
    public static class NormalCloudExtensions
    {
        /// <summary>Builds a normal cloud from the values returned by <c>Features.EstimateNormals</c>.</summary>
        public static PointCloudNormal ToPointCloudNormal(this PointNormal[] normals)
        {
            if (normals == null) throw new ArgumentNullException(nameof(normals));

            var values = new float[checked(normals.Length * 4)];
            for (var i = 0; i < normals.Length; ++i)
            {
                var offset = i * 4;
                values[offset] = normals[i].X;
                values[offset + 1] = normals[i].Y;
                values[offset + 2] = normals[i].Z;
                values[offset + 3] = normals[i].Curvature;
            }

            var cloud = new PointCloudNormal();
            cloud.ImportFrom(values);
            return cloud;
        }

        /// <summary>Exports a normal cloud to the same layout as <c>Features.EstimateNormals</c>.</summary>
        public static PointNormal[] ToPointNormals(this PointCloudNormal cloud)
        {
            if (cloud == null) throw new ArgumentNullException(nameof(cloud));

            var values = cloud.ExportToFloatArray();
            var normals = new PointNormal[values.Length / 4];
            for (var i = 0; i < normals.Length; ++i)
            {
                var offset = i * 4;
                normals[i] = new PointNormal(
                    values[offset], values[offset + 1], values[offset + 2], values[offset + 3]);
            }
            return normals;
        }
        /// <summary>Returns the normal components of a point+normal cloud as a PointNormal array.</summary>
        public static PointNormal[] ToPointNormals(this PointCloudPointNormal cloud)
        {
            if (cloud == null) throw new ArgumentNullException(nameof(cloud));
            using (var normals = cloud.GetNormals())
            {
                return normals.ToPointNormals();
            }
        }

    }
}

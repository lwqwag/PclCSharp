using System;
using System.Runtime.InteropServices;
using System.Text;

namespace PclCSharp
{
    /// <summary>Compile-time PCL version information from pcl/pcl_config.h.</summary>
    public static class PclInfo
    {
        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudPclVersion([Out] byte[] buffer, int capacity);

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudPclVersionMajor();

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudPclVersionMinor();

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudPclVersionRevision();

        [DllImport(CloudAlgorithmInterop.Library, CallingConvention = CallingConvention.StdCall, ExactSpelling = true)]
        private static extern int cloudPclVersionNumber();

        private static string _version;

        /// <summary>PCL_VERSION_PRETTY, for example "1.15.1".</summary>
        public static string Version
        {
            get
            {
                if (_version != null)
                    return _version;

                var buffer = new byte[64];
                var status = cloudPclVersion(buffer, buffer.Length);
                if (status != 0)
                    throw new InvalidOperationException("Failed to read the PCL version.");

                var terminator = Array.IndexOf(buffer, (byte)0);
                var length = terminator < 0 ? buffer.Length : terminator;
                _version = Encoding.ASCII.GetString(buffer, 0, length);
                return _version;
            }
        }

        public static int Major { get { return cloudPclVersionMajor(); } }
        public static int Minor { get { return cloudPclVersionMinor(); } }
        public static int Revision { get { return cloudPclVersionRevision(); } }
        public static int VersionNumber { get { return cloudPclVersionNumber(); } }
    }
}

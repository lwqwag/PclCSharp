using System;
using System.Runtime.InteropServices;
using Microsoft.Win32.SafeHandles;

namespace PointCloudSharp
{
    /// <summary>
    /// Owns a native pointer and releases it with the matching native destroy function.
    /// The release callback is supplied by the owning wrapper (for example DeletePointCloud).
    /// </summary>
    internal sealed class NativeSafeHandle : SafeHandleZeroOrMinusOneIsInvalid
    {
        private readonly Action<IntPtr> _release;

        internal NativeSafeHandle(IntPtr pointer, Action<IntPtr> release) : base(true)
        {
            _release = release ?? throw new ArgumentNullException(nameof(release));
            SetHandle(pointer);
        }

        protected override bool ReleaseHandle()
        {
            _release(handle);
            return true;
        }
    }
}

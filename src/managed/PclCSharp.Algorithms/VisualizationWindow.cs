using System;
using System.Threading;

namespace PclCSharp
{
    // VTK windows must be destroyed on their owner thread, never on the GC finalizer thread.
    internal sealed class VisualizationWindow : IDisposable
    {
        private readonly Thread owner = Thread.CurrentThread;
        private readonly Action<IntPtr> destroy;
        private IntPtr handle;

        internal VisualizationWindow(string title, Func<string, IntPtr> create, Action<IntPtr> destroy)
        {
            this.destroy = destroy;
            try { handle = create(Name(title)); }
            catch (EntryPointNotFoundException ex)
            {
                throw new NotSupportedException("Install a matching native build with PCL visualization enabled.", ex);
            }
            if (handle == IntPtr.Zero)
                throw new InvalidOperationException("PCL could not create the visualization window.");
        }

        internal IntPtr Handle
        {
            get
            {
                if (handle == IntPtr.Zero) throw new ObjectDisposedException("Visualization window");
                if (Thread.CurrentThread != owner)
                    throw new InvalidOperationException("Use and dispose the window on its creating thread.");
                return handle;
            }
        }

        internal static string Name(string name)
        {
            if (string.IsNullOrWhiteSpace(name) || name.IndexOf('\0') >= 0)
                throw new ArgumentException("Specify a non-empty name without embedded NUL characters.", nameof(name));
            return name;
        }

        internal static int Check(int result)
        {
            CloudAlgorithmInterop.CheckStatus(result, "PCL visualization");
            return result;
        }

        internal static bool Success(int result) => Check(result) != 0;

        public void Dispose()
        {
            if (handle == IntPtr.Zero) return;
            destroy(Handle);
            handle = IntPtr.Zero;
        }
    }
}

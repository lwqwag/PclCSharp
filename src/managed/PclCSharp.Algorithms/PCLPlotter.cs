using System;
using System.Runtime.InteropServices;
using static PclCSharp.VisualizationWindow;

namespace PclCSharp
{
    /// <summary>Standalone PCL chart window. Use and dispose on the creating thread.</summary>
    public sealed class PCLPlotter : IDisposable
    {
        private const string Library = CloudAlgorithmInterop.Library;
        private readonly VisualizationWindow window;

        [DllImport(Library)] private static extern IntPtr plotterCreate(string title);
        [DllImport(Library)] private static extern void plotterDestroy(IntPtr plotter);
        [DllImport(Library)] private static extern int plotterAddData(IntPtr plotter, double[] x, double[] y, int count, string name);
        [DllImport(Library)] private static extern int plotterHistogram(IntPtr plotter, double[] values, int count, int bins, string name);
        [DllImport(Library)] private static extern int plotterLabels(IntPtr plotter, string title, string x, string y, int legend);
        [DllImport(Library)] private static extern int plotterClear(IntPtr plotter);
        [DllImport(Library)] private static extern int plotterSpinOnce(IntPtr plotter, int milliseconds);

        public PCLPlotter(string title = "PCL Plotter")
        {
            window = new VisualizationWindow(title, plotterCreate, plotterDestroy);
        }

        public void SetLabels(string title, string xTitle, string yTitle, bool showLegend = true)
            => Check(plotterLabels(window.Handle, Name(title), Name(xTitle), Name(yTitle), showLegend ? 1 : 0));

        private static void Validate(double[] data, string name)
        {
            if (data == null) throw new ArgumentNullException(name);
            if (data.Length == 0) throw new ArgumentException("Provide at least one value.", name);
            foreach (var value in data)
                if (double.IsNaN(value) || double.IsInfinity(value))
                    throw new ArgumentException("Plot values must be finite.", name);
        }

        public void AddPlotData(double[] x, double[] y, string name = "Y")
        {
            Validate(x, nameof(x));
            Validate(y, nameof(y));
            if (x.Length != y.Length) throw new ArgumentException("X and Y must have the same length.", nameof(y));
            Check(plotterAddData(window.Handle, x, y, x.Length, Name(name)));
        }

        public void AddHistogramData(double[] values, int bins = 10, string name = "Histogram")
        {
            Validate(values, nameof(values));
            if (bins < 1) throw new ArgumentOutOfRangeException(nameof(bins));
            if (Array.TrueForAll(values, v => v == values[0]))
                throw new ArgumentException("Histogram data must span a nonzero range.", nameof(values));
            Check(plotterHistogram(window.Handle, values, values.Length, bins, Name(name)));
        }

        /// <summary>Plot one row of an already binned descriptor array, e.g. 33 bins for FPFH.</summary>
        public void AddFeatureHistogram(float[] descriptors, int binCount, int index = 0, string name = "Feature")
        {
            if (descriptors == null) throw new ArgumentNullException(nameof(descriptors));
            if (binCount < 1 || descriptors.Length % binCount != 0)
                throw new ArgumentException("Provide complete descriptor rows.", nameof(binCount));
            if (index < 0 || index >= descriptors.Length / binCount)
                throw new ArgumentOutOfRangeException(nameof(index));
            var x = new double[binCount];
            var y = new double[binCount];
            for (int i = 0; i < binCount; i++)
            {
                x[i] = i;
                y[i] = descriptors[index * binCount + i];
            }
            AddPlotData(x, y, name);
        }

        public void ClearPlots() => Check(plotterClear(window.Handle));
        public bool WasStopped { get; private set; }

        public void SpinOnce(int milliseconds = 1)
        {
            if (milliseconds < 1) throw new ArgumentOutOfRangeException(nameof(milliseconds));
            var handle = window.Handle;
            if (!WasStopped) WasStopped = Success(plotterSpinOnce(handle, milliseconds));
        }

        public void Plot()
        {
            while (!WasStopped) SpinOnce(16);
        }

        public void Dispose()
        {
            window.Dispose();
            WasStopped = true;
        }
    }
}

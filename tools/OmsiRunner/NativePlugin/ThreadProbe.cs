using System;
using System.Diagnostics;
using System.Runtime.InteropServices;
using System.Threading;

internal static class ThreadProbe
{
    private static int reportedAccess;

    internal static string Describe()
    {
        using Process process = Process.GetCurrentProcess();
        IntPtr window = process.MainWindowHandle;
        uint windowThread = window == IntPtr.Zero ? 0 : GetWindowThreadProcessId(window, out _);
        return $"current_thread={GetCurrentThreadId()} window_thread={windowThread} window=0x{window.ToInt64():X}";
    }

    internal static bool FirstAccess() => Interlocked.Exchange(ref reportedAccess, 1) == 0;

    [DllImport("kernel32.dll")]
    private static extern uint GetCurrentThreadId();

    [DllImport("user32.dll", SetLastError = true)]
    private static extern uint GetWindowThreadProcessId(IntPtr window, out uint processId);
}

using System;
using System.Diagnostics;
using System.Runtime.InteropServices;
using System.Threading;

internal static class WindowDispatcher
{
    private delegate void TimerCallback(IntPtr window, uint message, UIntPtr timer, uint time);

    private static readonly TimerCallback Callback = OnTimer;
    private static Action drain = () => throw new InvalidOperationException("Window-thread dispatcher is not initialized.");
    private static Action<object> log = Console.Error.WriteLine;
    private static UIntPtr timer;
    private static uint ownerThread;
    private static int dispatching;

    internal static bool Started => timer != UIntPtr.Zero;

    internal static void Start(Action drainCalls, Action<object> writeLog)
    {
        if (Environment.GetEnvironmentVariable("OPENBUS_OMSI_RPC_WINDOW_DISPATCH") != "1")
        {
            writeLog("Window-thread dispatcher disabled; using upstream AccessVariable dispatch.");
            return;
        }
        using Process process = Process.GetCurrentProcess();
        IntPtr window = process.MainWindowHandle;
        uint current = GetCurrentThreadId();
        uint windowThread = window == IntPtr.Zero ? 0 : GetWindowThreadProcessId(window, out _);
        if (windowThread == 0 || current != windowThread)
        {
            writeLog($"Window-thread dispatcher unavailable: {ThreadProbe.Describe()}");
            return;
        }

        StartForCurrentThread(drainCalls, writeLog);
    }

    internal static void StartForCurrentThread(Action drainCalls, Action<object> writeLog)
    {
        if (Started) throw new InvalidOperationException("Window-thread dispatcher is already active.");
        drain = drainCalls;
        log = writeLog;
        ownerThread = GetCurrentThreadId();
        timer = SetTimer(IntPtr.Zero, UIntPtr.Zero, 50, Callback);
        if (timer == UIntPtr.Zero)
            writeLog($"Window-thread timer creation failed: Win32 error {Marshal.GetLastWin32Error()}.");
        else
            writeLog($"Window-thread dispatcher enabled on thread {ownerThread}.");
    }

    internal static void Stop()
    {
        if (!Started) return;
        if (GetCurrentThreadId() != ownerThread)
        {
            log($"Window-thread timer cannot be stopped from thread {GetCurrentThreadId()}.");
            return;
        }
        if (!KillTimer(IntPtr.Zero, timer))
        {
            log($"Window-thread timer removal failed: Win32 error {Marshal.GetLastWin32Error()}.");
            return;
        }
        timer = UIntPtr.Zero;
    }

    private static void OnTimer(IntPtr window, uint message, UIntPtr timerId, uint time)
    {
        if (Interlocked.Exchange(ref dispatching, 1) != 0) return;
        try { drain(); }
        catch (Exception ex)
        {
            try { log($"Window-thread RPC dispatch failed: {ex}"); }
            catch (Exception logError) { Debug.WriteLine(logError); }
        }
        finally { Volatile.Write(ref dispatching, 0); }
    }

    [DllImport("kernel32.dll")]
    private static extern uint GetCurrentThreadId();

    [DllImport("user32.dll", SetLastError = true)]
    private static extern uint GetWindowThreadProcessId(IntPtr window, out uint processId);

    [DllImport("user32.dll", SetLastError = true)]
    private static extern UIntPtr SetTimer(IntPtr window, UIntPtr timerId, uint interval, TimerCallback callback);

    [DllImport("user32.dll", SetLastError = true)]
    [return: MarshalAs(UnmanagedType.Bool)]
    private static extern bool KillTimer(IntPtr window, UIntPtr timerId);
}

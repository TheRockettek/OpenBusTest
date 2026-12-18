using System.Runtime.InteropServices;
using System.Buffers.Binary;
using System.IO.Pipes;

static async Task ServeRpc(NamedPipeServerStream rx, NamedPipeServerStream tx, bool mismatch)
{
    using (rx)
    using (tx)
    {
        await rx.WaitForConnectionAsync();
        await tx.WaitForConnectionAsync();
        if (mismatch)
        {
            await rx.WriteAsync(new byte[16]);
            byte[] nonce = new byte[16];
            nonce[0] = 1;
            await tx.WriteAsync(nonce);
            await Task.Delay(1000);
            return;
        }
        PipePairing.VerifyAndIdentify(rx, tx);
        byte[] request = new byte[8];
        while (true)
        {
            try { await rx.ReadExactlyAsync(request); }
            catch (EndOfStreamException) { return; }
            int method = BinaryPrimitives.ReadInt32LittleEndian(request.AsSpan(0, 4));
            int size = method == 6 ? 4 : method == 19 ? 148 : throw new InvalidOperationException("Unexpected fake RPC method.");
            byte[] args = new byte[size];
            await rx.ReadExactlyAsync(args);
            int value;
            if (method == 19)
            {
                if (BinaryPrimitives.ReadInt32LittleEndian(args.AsSpan(0, 4)) != 4096 ||
                    BinaryPrimitives.ReadInt32LittleEndian(args.AsSpan(16, 4)) != 2)
                    throw new InvalidOperationException("Incorrect generic RPC address or stack count.");
                value = BinaryPrimitives.ReadInt32LittleEndian(args.AsSpan(4, 4)) +
                    BinaryPrimitives.ReadInt32LittleEndian(args.AsSpan(8, 4)) +
                    BinaryPrimitives.ReadInt32LittleEndian(args.AsSpan(12, 4)) +
                    BinaryPrimitives.ReadInt32LittleEndian(args.AsSpan(20, 4)) +
                    10 * BinaryPrimitives.ReadInt32LittleEndian(args.AsSpan(24, 4)) - 1;
            }
            else value = BinaryPrimitives.ReadInt32LittleEndian(args);
            if (value == -1)
            {
                await Task.Delay(1500);
                return;
            }
            byte[] response = new byte[8];
            request.AsSpan(4, 4).CopyTo(response);
            BinaryPrimitives.WriteInt32LittleEndian(response.AsSpan(4, 4), value + 1);
            await tx.WriteAsync(response);
        }
    }
}

static void TestNativeInvoker()
{
    string path = Environment.GetEnvironmentVariable("OPENBUS_TEST_NATIVE_INVOKER")
        ?? throw new InvalidOperationException("Native invoker test path is missing.");
    IntPtr library = NativeLibrary.Load(path);
    try
    {
        IntPtr invokeAddress = NativeLibrary.GetExport(library, "OpenBusInvoke");
        IntPtr targetAddress = NativeLibrary.GetExport(library, "OpenBusInvokeTestTarget");
        var invoke = Marshal.GetDelegateForFunctionPointer<FixtureNative.InvokeDelegate>(invokeAddress);
        int result = invoke(unchecked((uint)targetAddress.ToInt32()), 1, 2, 3, new uint[] { 4, 5 }, 2);
        if (result != 60) throw new InvalidOperationException($"Native register/stack invocation returned {result}, not 60.");
        uint zeroAddress = unchecked((uint)NativeLibrary.GetExport(library, "OpenBusInvokeTestZero").ToInt32());
        if (invoke(zeroAddress, 1, 2, 3, Array.Empty<uint>(), 0) != 6)
            throw new InvalidOperationException("Native zero-stack invocation failed.");
        uint maximumAddress = unchecked((uint)NativeLibrary.GetExport(library, "OpenBusInvokeTestMaximum").ToInt32());
        uint[] maximum = Enumerable.Range(1, 32).Select(value => (uint)value).ToArray();
        if (invoke(maximumAddress, 10, 0, 0, maximum, maximum.Length) != 43)
            throw new InvalidOperationException("Native maximum-stack caller-cleanup invocation failed.");
    }
    finally { NativeLibrary.Free(library); }
}

static void TestWindowDispatcher()
{
    Exception? failure = null;
    int calls = 0;
    var thread = new Thread(() =>
    {
        try
        {
            uint owner = FixtureNative.GetCurrentThreadId();
            WindowDispatcher.StartForCurrentThread(() =>
            {
                if (FixtureNative.GetCurrentThreadId() != owner)
                    throw new InvalidOperationException("Timer ran on the wrong thread.");
                calls++;
                WindowDispatcher.Stop();
                FixtureNative.PostQuitMessage(0);
            }, message => Console.Error.WriteLine(message));
            if (!WindowDispatcher.Started) throw new InvalidOperationException("Test timer did not start.");
            int result;
            while ((result = FixtureNative.GetMessage(out var message, IntPtr.Zero, 0, 0)) > 0)
                FixtureNative.DispatchMessage(ref message);
            if (result < 0) throw new System.ComponentModel.Win32Exception(Marshal.GetLastWin32Error());
            if (calls != 1 || WindowDispatcher.Started) throw new InvalidOperationException("Test timer did not stop correctly.");
        }
        catch (Exception ex) { failure = ex; }
    }) { IsBackground = true };
    thread.Start();
    if (!thread.Join(5000)) throw new TimeoutException("Test window-thread timer did not run.");
    if (failure != null) throw new InvalidOperationException("Test window-thread dispatcher failed.", failure);
}

IntPtr buffer = Marshal.AllocHGlobal(4);
IntPtr logs = Marshal.AllocHGlobal(32);
IntPtr logsPointer = Marshal.AllocHGlobal(4);
Task? rpcTask = null;
try
{
    Marshal.Copy(new byte[32], 0, logs, 32);
    Marshal.WriteInt32(logs, 0, 1);
    Marshal.WriteInt32(logs, 4, 1);
    Marshal.WriteInt32(logs, 12, 123);
    Marshal.WriteInt32(logsPointer, IntPtr.Add(logs, 8).ToInt32());
    Marshal.Copy(new byte[] { 1, 2, 3, 4 }, 0, buffer, 4);
    Console.WriteLine(unchecked((uint)buffer.ToInt32()));
    Console.Out.Flush();
    while (Console.ReadLine() is { } command && command != "exit")
    {
        if (command == "timer-test")
        {
            TestWindowDispatcher();
            Console.WriteLine("timer-passed");
            Console.Out.Flush();
            continue;
        }
        if (command == "invoke-test")
        {
            TestNativeInvoker();
            Console.WriteLine("invoke-passed");
            Console.Out.Flush();
            continue;
        }
        if (command == "fixture")
        {
            Console.WriteLine(unchecked((uint)logsPointer.ToInt32()));
            Console.Out.Flush();
            continue;
        }

        if (command == "rpc-wait")
        {
            if (rpcTask == null) throw new InvalidOperationException("No fake RPC server is running.");
            rpcTask.GetAwaiter().GetResult();
            rpcTask = null;
            Console.WriteLine("rpc-stopped");
            Console.Out.Flush();
            continue;
        }
        if (command == "rpc-start" || command == "rpc-start-mismatch")
        {
            if (rpcTask != null) throw new InvalidOperationException("Fake RPC server has not been joined.");
            var rx = new NamedPipeServerStream("OpenBusOmsiRPC_RX_v1", PipeDirection.InOut, 1,
                PipeTransmissionMode.Byte, PipeOptions.Asynchronous);
            var tx = new NamedPipeServerStream("OpenBusOmsiRPC_TX_v1", PipeDirection.InOut, 1,
                PipeTransmissionMode.Byte, PipeOptions.Asynchronous);
            bool mismatch = command == "rpc-start-mismatch";
            rpcTask = Task.Run(() => ServeRpc(rx, tx, mismatch));
            Console.WriteLine("rpc-ready");
            Console.Out.Flush();
            continue;
        }
        if (command != "read") throw new ArgumentException("Unknown command.");
        byte[] bytes = new byte[4];
        Marshal.Copy(buffer, bytes, 0, bytes.Length);
        Console.WriteLine(Convert.ToBase64String(bytes));
        Console.Out.Flush();
    }
}
finally
{
    Marshal.FreeHGlobal(buffer);
    Marshal.FreeHGlobal(logs);
    Marshal.FreeHGlobal(logsPointer);
}

internal static class FixtureNative
{
    [UnmanagedFunctionPointer(CallingConvention.Cdecl)]
    internal delegate int InvokeDelegate(uint address, uint eax, uint edx, uint ecx,
        [In] uint[] stackArguments, int stackCount);

    [StructLayout(LayoutKind.Sequential)]
    internal struct Message
    {
        internal IntPtr window;
        internal uint message;
        internal UIntPtr wParam;
        internal IntPtr lParam;
        internal uint time;
        internal int x;
        internal int y;
        internal uint privateData;
    }

    [DllImport("kernel32.dll")]
    internal static extern uint GetCurrentThreadId();

    [DllImport("user32.dll", SetLastError = true)]
    internal static extern int GetMessage(out Message message, IntPtr window, uint minimum, uint maximum);

    [DllImport("user32.dll")]
    internal static extern IntPtr DispatchMessage(ref Message message);

    [DllImport("user32.dll")]
    internal static extern void PostQuitMessage(int exitCode);
}

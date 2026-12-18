using System.Buffers.Binary;
using System.ComponentModel;
using System.IO.Pipes;
using System.Runtime.InteropServices;
using System.Security.Cryptography;
using OmsiHookRPCPlugin;

internal sealed class NativeRpc : IDisposable
{
    private readonly NamedPipeClientStream input;
    private readonly NamedPipeClientStream output;
    private int nextPromise;

    private NativeRpc(NamedPipeClientStream input, NamedPipeClientStream output)
    {
        this.input = input;
        this.output = output;
    }

    internal static object[] Methods() => OmsiHookRPCMethods.RemoteMethodsArgsSizes
        .Where(pair => pair.Key != OmsiHookRPCMethods.RemoteMethod.None &&
            pair.Key != OmsiHookRPCMethods.RemoteMethod.CloseRPCConnection)
        .Select(pair => (object)new { name = pair.Key.ToString(), argument_bytes = pair.Value })
        .Append(new { name = "InvokeBorland", argument_bytes = 148 })
        .ToArray();

    internal static async Task<NativeRpc> Connect(int pid)
    {
        var input = new NamedPipeClientStream(".", "OpenBusOmsiRPC_RX_v1",
            PipeDirection.InOut, PipeOptions.Asynchronous);
        var output = new NamedPipeClientStream(".", "OpenBusOmsiRPC_TX_v1",
            PipeDirection.InOut, PipeOptions.Asynchronous);
        bool connected = false;
        try
        {
            using var timeout = new CancellationTokenSource(TimeSpan.FromSeconds(10));
            await input.ConnectAsync(timeout.Token);
            await output.ConnectAsync(timeout.Token);
            VerifyServer(input, pid);
            VerifyServer(output, pid);
            byte[] first = new byte[16];
            byte[] second = new byte[16];
            await input.ReadExactlyAsync(first, timeout.Token);
            await output.ReadExactlyAsync(second, timeout.Token);
            if (!CryptographicOperations.FixedTimeEquals(first, second))
                throw new IOException("Native RPC pipes belong to different server sessions.");
            connected = true;
            return new NativeRpc(input, output);
        }
        catch (OperationCanceledException ex)
        {
            throw new TimeoutException("Native RPC connection timed out after 10 seconds; verify that the paired plugin is loaded.", ex);
        }
        finally
        {
            if (!connected)
            {
                input.Dispose();
                output.Dispose();
            }
        }
    }

    internal async Task<int> Call(string name, byte[] arguments, int timeoutMilliseconds)
    {
        int methodId;
        int expected;
        if (name == "InvokeBorland")
        {
            methodId = 19;
            expected = 148;
        }
        else
        {
            if (!Enum.TryParse(name, false, out OmsiHookRPCMethods.RemoteMethod method) ||
                method == OmsiHookRPCMethods.RemoteMethod.None ||
                method == OmsiHookRPCMethods.RemoteMethod.CloseRPCConnection ||
                !OmsiHookRPCMethods.RemoteMethodsArgsSizes.TryGetValue(method, out expected))
                throw new ArgumentException("Unknown or non-callable native RPC method.", nameof(name));
            methodId = (int)method;
        }
        if (arguments.Length != expected)
            throw new ArgumentException($"Native RPC method {name} requires exactly {expected} argument bytes.");
        if (methodId == 19 &&
            (BinaryPrimitives.ReadUInt32LittleEndian(arguments.AsSpan(0, 4)) == 0 ||
             BinaryPrimitives.ReadUInt32LittleEndian(arguments.AsSpan(16, 4)) > 32))
            throw new ArgumentException("Native invocation requires a nonzero address and at most 32 stack words.");
        if (timeoutMilliseconds < 100 || timeoutMilliseconds > 60000)
            throw new ArgumentOutOfRangeException(nameof(timeoutMilliseconds), "Timeout must be 100 to 60000 milliseconds.");

        int promise = unchecked(++nextPromise);
        byte[] request = new byte[8 + arguments.Length];
        BinaryPrimitives.WriteInt32LittleEndian(request.AsSpan(0, 4), methodId);
        BinaryPrimitives.WriteInt32LittleEndian(request.AsSpan(4, 4), promise);
        arguments.CopyTo(request, 8);
        byte[] response = new byte[8];
        using var timeout = new CancellationTokenSource(timeoutMilliseconds);
        try
        {
            await input.WriteAsync(request, timeout.Token);
            await output.ReadExactlyAsync(response, timeout.Token);
            if (BinaryPrimitives.ReadInt32LittleEndian(response.AsSpan(0, 4)) != promise)
                throw new IOException("Native RPC response has an unexpected promise ID.");
            return BinaryPrimitives.ReadInt32LittleEndian(response.AsSpan(4, 4));
        }
        catch (Exception ex) when (ex is IOException or OperationCanceledException or ObjectDisposedException or InvalidOperationException)
        {
            Dispose();
            throw new IOException("Native RPC outcome is unknown: the request may still execute. The connection was closed.", ex);
        }
    }

    private static void VerifyServer(NamedPipeClientStream pipe, int pid)
    {
        if (!GetNamedPipeServerProcessId(pipe.SafePipeHandle.DangerousGetHandle(), out uint actual))
            throw new Win32Exception(Marshal.GetLastWin32Error(), "Cannot identify native RPC server.");
        if (actual != (uint)pid)
            throw new InvalidOperationException($"Native RPC server PID {actual} does not match OMSI PID {pid}.");
    }

    public void Dispose()
    {
        input.Dispose();
        output.Dispose();
    }

    [DllImport("kernel32.dll", SetLastError = true)]
    private static extern bool GetNamedPipeServerProcessId(IntPtr pipe, out uint serverProcessId);
}

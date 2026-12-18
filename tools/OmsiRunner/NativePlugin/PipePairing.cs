using System;
using System.ComponentModel;
using System.IO.Pipes;
using System.Runtime.InteropServices;
using System.Security.Cryptography;

internal static class PipePairing
{
    internal static void VerifyAndIdentify(NamedPipeServerStream rx, NamedPipeServerStream tx)
    {
        if (!GetNamedPipeClientProcessId(rx.SafePipeHandle.DangerousGetHandle(), out uint rxPid))
            throw new Win32Exception(Marshal.GetLastWin32Error(), "Cannot identify RPC input client.");
        if (!GetNamedPipeClientProcessId(tx.SafePipeHandle.DangerousGetHandle(), out uint txPid))
            throw new Win32Exception(Marshal.GetLastWin32Error(), "Cannot identify RPC output client.");
        if (rxPid != txPid)
            throw new InvalidOperationException("RPC pipes belong to different client processes.");

        byte[] nonce = new byte[16];
        RandomNumberGenerator.Fill(nonce);
        rx.Write(nonce, 0, nonce.Length);
        tx.Write(nonce, 0, nonce.Length);
    }

    [DllImport("kernel32.dll", SetLastError = true)]
    private static extern bool GetNamedPipeClientProcessId(IntPtr pipe, out uint clientProcessId);
}

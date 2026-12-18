using System;
using System.Runtime.InteropServices;

internal static class BorlandInvoker
{
    internal const int MaximumStackArguments = 32;
    internal const int ArgumentBytes = (5 + MaximumStackArguments) * sizeof(int);

    internal static int Invoke(byte[] args)
    {
        uint address = BitConverter.ToUInt32(args, 0);
        uint eax = BitConverter.ToUInt32(args, 4);
        uint edx = BitConverter.ToUInt32(args, 8);
        uint ecx = BitConverter.ToUInt32(args, 12);
        int count = BitConverter.ToInt32(args, 16);
        if (address == 0 || count < 0 || count > MaximumStackArguments)
            throw new ArgumentOutOfRangeException(nameof(args), "Invalid native function address or stack argument count.");
        var stack = new uint[count];
        for (int i = 0; i < count; i++)
            stack[i] = BitConverter.ToUInt32(args, 20 + i * sizeof(uint));
        return OpenBusInvoke(address, eax, edx, ecx, stack, count);
    }

    [DllImport("OpenBusNativeInvoker.dll", CallingConvention = CallingConvention.Cdecl)]
    private static extern int OpenBusInvoke(uint address, uint eax, uint edx, uint ecx,
        [In] uint[] stackArguments, int stackCount);
}

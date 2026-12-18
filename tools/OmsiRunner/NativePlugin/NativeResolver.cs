using System;
using System.Diagnostics.CodeAnalysis;
using System.IO;
using System.Reflection;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;

internal static class NativeResolver
{
    [ModuleInitializer]
    [SuppressMessage("Usage", "CA2255", Justification = "The native plugin must resolve its private invoker before its first native call.")]
    internal static void Initialize()
    {
        NativeLibrary.SetDllImportResolver(typeof(NativeResolver).Assembly, Resolve);
    }

    private static IntPtr Resolve(string name, Assembly assembly, DllImportSearchPath? searchPath)
    {
        string target;
        if (string.Equals(name, "OmsiHookInvoker.dll", StringComparison.OrdinalIgnoreCase))
            target = "OpenBusOmsiHookInvoker.dll";
        else if (string.Equals(name, "OpenBusNativeInvoker.dll", StringComparison.OrdinalIgnoreCase))
            target = name;
        else
            return IntPtr.Zero;
        string directory = Path.GetDirectoryName(assembly.Location)
            ?? throw new InvalidOperationException("The OMSI RPC plugin assembly has no directory.");
        return NativeLibrary.Load(Path.Combine(directory, target));
    }
}

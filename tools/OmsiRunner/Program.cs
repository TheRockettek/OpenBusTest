using System.Diagnostics;
using System.Buffers.Binary;
using System.Reflection;
using System.Runtime.InteropServices;
using System.Security.Cryptography;
using System.Text.Json;
using OmsiHook;

internal sealed class Server : IDisposable
{
    private static readonly JsonSerializerOptions JsonOptions = new() { IncludeFields = true };
    private readonly Dictionary<string, object> objects = new();
    private Memory memory;
    private NativeRpc native;
    private Process process;
    private DateTime started;
    private int nextHandle;

    private static readonly string[] Names =
    {
        "attach", "detach", "status", "sdk_members", "sdk_get", "sdk_set",
        "sdk_call", "sdk_array", "sdk_index_get", "sdk_index_set",
        "connect_native", "native_methods", "native_call", "native_invoke", "open_map", "memory_read", "memory_write"
    };

    public async Task Run()
    {
        var protocolOutput = Console.Out;
        Console.SetOut(Console.Error);
        string line;
        while ((line = await Console.In.ReadLineAsync()) != null)
        {
            JsonElement id = default;
            try
            {
                using var document = JsonDocument.Parse(line);
                var request = document.RootElement;
                bool hasId = request.TryGetProperty("id", out var requestId);
                if (hasId) id = requestId.Clone();
                if (request.GetProperty("jsonrpc").GetString() != "2.0")
                    throw new ProtocolException(-32600, "Invalid JSON-RPC version.");
                string method = request.GetProperty("method").GetString();
                if (!hasId)
                    continue;
                object result = method switch
                {
                    "initialize" => new
                    {
                        protocolVersion = "2024-11-05",
                        capabilities = new { tools = new { listChanged = false } },
                        serverInfo = new { name = "openbus-omsi", version = "0.1.0" }
                    },
                    "ping" => new { },
                    "tools/list" => new { tools = ToolDefinitions() },
                    "tools/call" => await Call(request.GetProperty("params")),
                    _ => throw new ProtocolException(-32601, $"Unknown method: {method}")
                };
                await Write(protocolOutput, new { jsonrpc = "2.0", id, result });
            }
            catch (Exception ex)
            {
                int code = ex is ProtocolException protocol ? protocol.Code :
                    ex is JsonException ? -32700 : -32603;
                object errorId = id.ValueKind == JsonValueKind.Undefined ? null : id;
                await Write(protocolOutput, new { jsonrpc = "2.0", id = errorId, error = new { code, message = ex.Message } });
            }
        }
    }

    private static async Task Write(TextWriter writer, object value)
    {
        await writer.WriteLineAsync(JsonSerializer.Serialize(value, JsonOptions));
        await writer.FlushAsync();
    }

    private static object[] ToolDefinitions() => Names.Select(name => (object)new
    {
        name,
        description = name switch
        {
            "attach" => "Attach to an explicitly selected OMSI PID. Requires exactly one OMSI process.",
            "connect_native" => "Connect to the OpenBus-paired experimental native RPC plugin.",
            "native_methods" => "List native RPC method names and required binary argument lengths.",
            "native_call" => "Invoke a native RPC method with base64-encoded binary arguments. Can corrupt or crash OMSI.",
            "native_invoke" => "Call an arbitrary x86 address using Borland register/stack arguments. Can corrupt or crash OMSI.",
            "open_map" => "Experimentally load a named map and spawn through the foreground OMSI start dialog. May modify saved data.",
            "memory_write" => "Write base64 bytes to an absolute OMSI process address. Can corrupt game state.",
            "memory_read" => "Read bytes from an absolute OMSI process address.",
            "sdk_members" => "List public properties and methods on an SDK object handle.",
            "sdk_get" => "Read a public SDK property from an object handle.",
            "sdk_set" => "Write a public SDK property on an object handle.",
            "sdk_call" => "Invoke a public SDK method using JSON arguments or object handles.",
            "sdk_index_get" => "Read an SDK indexer or managed array element.",
            "sdk_index_set" => "Write an SDK indexer or managed array element.",
            "sdk_array" => "Wrap a Delphi array pointer at an absolute address using SDK struct types.",
            _ => name
        },
        inputSchema = Schema(name)
    }).ToArray();

    private static object Schema(string name)
    {
        object str = new { type = "string" };
        object num = new { type = "integer" };
        var properties = new Dictionary<string, object>();
        var required = new List<string>();
        void Add(string key, object type) { properties.Add(key, type); required.Add(key); }
        switch (name)
        {
            case "attach": Add("pid", num); break;
            case "sdk_members": Add("handle", str); break;
            case "sdk_get": Add("handle", str); Add("member", str); break;
            case "sdk_set": Add("handle", str); Add("member", str); Add("value", new { }); break;
            case "sdk_call":
                Add("handle", str); Add("member", str);
                Add("parameter_types", new { type = "array", items = str });
                Add("arguments", new { type = "array", items = new { } });
                properties.Add("generic_types", new { type = "array", items = str });
                break;
            case "sdk_index_get":
            case "sdk_index_set":
                Add("handle", str);
                Add("parameter_types", new { type = "array", items = str });
                Add("indices", new { type = "array", items = new { } });
                if (name == "sdk_index_set") Add("value", new { });
                break;
            case "sdk_array":
                Add("address", num); Add("storage_type", str); Add("element_type", str); break;
            case "memory_read": Add("address", num); Add("length", num); break;
            case "memory_write": Add("address", num); Add("data_base64", str); break;
            case "native_call":
                Add("method", str); Add("arguments_base64", str); Add("timeout_ms", num); break;
            case "native_invoke":
                Add("address", num); Add("eax", num); Add("edx", num); Add("ecx", num);
                Add("stack_args", new { type = "array", items = num }); Add("timeout_ms", num); break;
            case "open_map":
                Add("window_state_file", str); Add("map_name", str); Add("spawn_name", str);
                Add("timeout_seconds", num); Add("allow_persistent_changes", new { type = "boolean" }); break;
        }
        return new { type = "object", properties, required, additionalProperties = false };
    }

    private async Task<object> Call(JsonElement parameters)
    {
        try
        {
            string name = parameters.GetProperty("name").GetString();
            JsonElement args = parameters.GetProperty("arguments");
            object value = name switch
            {
                "attach" => Attach(args.GetProperty("pid").GetInt32()),
                "detach" => Detach(),
                "status" => Status(),
                "sdk_members" => Members(Resolve(args)),
                "sdk_get" => Get(args),
                "sdk_set" => Set(args),
                "sdk_call" => await Invoke(args),
                "sdk_index_get" => Index(args, false),
                "sdk_index_set" => Index(args, true),
                "sdk_array" => WrapArray(args),
                "connect_native" => await ConnectNative(),
                "native_methods" => NativeRpc.Methods(),
                "native_call" => await CallNative(args),
                "native_invoke" => await InvokeNative(args),
                "open_map" => await OpenMap(args),
                "memory_read" => Read(args),
                "memory_write" => WriteMemory(args),
                _ => throw new ArgumentException($"Unknown tool: {name}")
            };
            return new { content = new[] { new { type = "text", text = JsonSerializer.Serialize(value, JsonOptions) } }, isError = false };
        }
        catch (Exception ex)
        {
            Exception cause = ex is TargetInvocationException invocation && invocation.InnerException != null ? invocation.InnerException : ex;
            return new { content = new[] { new { type = "text", text = $"{cause.GetType().Name}: {cause.Message}" } }, isError = true };
        }
    }

    private object Attach(int pid)
    {
        if (memory != null) throw new InvalidOperationException("Detach before attaching again.");
        using var candidate = Process.GetProcessById(pid);
        if (!string.Equals(candidate.ProcessName, "Omsi", StringComparison.OrdinalIgnoreCase))
            throw new InvalidOperationException("The selected process is not OMSI.");
        RequireUniqueOmsi(pid);
        string path = candidate.MainModule.FileName;
        DateTime candidateStart = candidate.StartTime.ToUniversalTime();
        using var file = File.OpenRead(path);
        string sha256 = Convert.ToHexString(SHA256.HashData(file));
        var attached = new Memory();
        try
        {
            if (!attached.Attach("omsi") || attached.OmsiProcess.Id != pid ||
                attached.OmsiProcess.StartTime.ToUniversalTime() != candidateStart ||
                attached.OmsiProcessHandle == IntPtr.Zero)
                throw new InvalidOperationException("The SDK did not attach to the selected process.");
        }
        catch { ReleaseMemory(attached); throw; }
        memory = attached;
        process = attached.OmsiProcess;
        started = candidateStart;
        objects.Clear();
        objects.Add("globals", new OmsiGlobals(memory, 0, null));
        objects.Add("memory", memory);
        return new { pid, executable = path, sha256, started_utc = started, globals_handle = "globals",
            memory_handle = "memory", native_connected = false };
    }

    private static void RequireUniqueOmsi(int pid)
    {
        var all = Process.GetProcessesByName("Omsi");
        try
        {
            if (all.Length != 1 || all[0].Id != pid)
                throw new InvalidOperationException("The upstream SDK selects by process name; exactly one OMSI instance must be running.");
        }
        finally { foreach (var item in all) item.Dispose(); }
    }

    private object Detach()
    {
        native?.Dispose();
        native = null;
        ReleaseMemory(memory);
        memory = null;
        process = null;
        objects.Clear();
        return new { detached = true };
    }

    private void CheckAttached()
    {
        if (memory == null || process == null) throw new InvalidOperationException("Not attached.");
        process.Refresh();
        if (process.HasExited || process.StartTime.ToUniversalTime() != started)
            throw new InvalidOperationException("The attached OMSI process has exited or changed.");
    }

    private object Status() => new { attached = memory != null, pid = process?.Id, native_connected = native != null };

    private object Resolve(JsonElement args)
    {
        CheckAttached();
        string handle = args.GetProperty("handle").GetString();
        return objects.TryGetValue(handle, out object obj) ? obj : throw new ArgumentException($"Unknown handle: {handle}");
    }

    private static object Members(object obj) => new
    {
        type = obj.GetType().FullName,
        properties = obj.GetType().GetProperties(BindingFlags.Instance | BindingFlags.Public)
            .Where(p => p.GetIndexParameters().Length == 0)
            .Select(p => new { p.Name, type = p.PropertyType.FullName, read = p.CanRead, write = p.CanWrite }).ToArray(),
        indexers = obj is Array array
            ? new[] { new { Name = "Item", type = obj.GetType().GetElementType().FullName, read = true, write = true,
                parameters = Enumerable.Range(0, array.Rank).Select(_ => new { Name = "index", type = typeof(int).FullName }).ToArray() } }
            : obj.GetType().GetProperties(BindingFlags.Instance | BindingFlags.Public)
                .Where(p => p.GetIndexParameters().Length != 0)
                .Select(p => new { p.Name, type = p.PropertyType.FullName, read = p.CanRead, write = p.CanWrite,
                    parameters = p.GetIndexParameters().Select(i => new { i.Name, type = i.ParameterType.FullName }).ToArray() }).ToArray(),
        fields = obj.GetType().GetFields(BindingFlags.Instance | BindingFlags.Public)
            .Select(f => new { f.Name, type = f.FieldType.FullName, write = !f.IsInitOnly && !f.IsLiteral }).ToArray(),
        methods = obj.GetType().GetMethods(BindingFlags.Instance | BindingFlags.Public)
            .Where(m => !m.IsSpecialName && m.DeclaringType != typeof(object))
            .Select(m => new { m.Name, returns = TypeName(m.ReturnType),
                generic_parameters = m.IsGenericMethodDefinition ? m.GetGenericArguments().Select(t => t.Name).ToArray() : Array.Empty<string>(),
                parameters = m.GetParameters().Select(p => new { p.Name, type = TypeName(p.ParameterType) }).ToArray() }).ToArray()
    };

    private static string TypeName(Type type) => type.FullName ?? type.ToString();

    private static Type ResolveType(string name) => typeof(OmsiGlobals).Assembly.GetType(name, false) ??
        Type.GetType(name, false) ?? throw new ArgumentException($"Unknown SDK or .NET type: {name}");

    private object Pack(object value)
    {
        if (value == null) return new { value = (object)null };
        Type type = value.GetType();
        if (type.IsPrimitive || type.IsEnum || value is string || value is decimal)
            return new { value };
        string handle = $"object-{++nextHandle}";
        objects.Add(handle, value);
        return new { handle, type = type.FullName };
    }

    private object ConvertValue(JsonElement value, Type type)
    {
        if (value.ValueKind == JsonValueKind.Object && value.TryGetProperty("$handle", out var handle))
        {
            if (!objects.TryGetValue(handle.GetString(), out var obj) || !type.IsInstanceOfType(obj))
                throw new ArgumentException($"Invalid handle for {type.FullName}.");
            return obj;
        }
        return JsonSerializer.Deserialize(value.GetRawText(), type, JsonOptions);
    }

    private object Get(JsonElement args)
    {
        var obj = Resolve(args);
        string name = args.GetProperty("member").GetString();
        var property = obj.GetType().GetProperty(name, BindingFlags.Instance | BindingFlags.Public);
        if (property != null)
        {
            if (!property.CanRead || property.GetIndexParameters().Length != 0) throw new ArgumentException("Property is not readable.");
            return Pack(property.GetValue(obj));
        }
        var field = obj.GetType().GetField(name, BindingFlags.Instance | BindingFlags.Public) ?? throw new ArgumentException("Property or field not found.");
        return Pack(field.GetValue(obj));
    }

    private object Set(JsonElement args)
    {
        var obj = Resolve(args);
        string name = args.GetProperty("member").GetString();
        var property = obj.GetType().GetProperty(name, BindingFlags.Instance | BindingFlags.Public);
        if (property != null)
        {
            if (!property.CanWrite || property.GetIndexParameters().Length != 0) throw new ArgumentException("Property is not writable.");
            property.SetValue(obj, ConvertValue(args.GetProperty("value"), property.PropertyType));
        }
        else
        {
            var field = obj.GetType().GetField(name, BindingFlags.Instance | BindingFlags.Public) ?? throw new ArgumentException("Property or field not found.");
            if (field.IsInitOnly || field.IsLiteral) throw new ArgumentException("Field is not writable.");
            field.SetValue(obj, ConvertValue(args.GetProperty("value"), field.FieldType));
        }
        return new { written = true };
    }

    private object Index(JsonElement args, bool write)
    {
        var obj = Resolve(args);
        string[] types = args.GetProperty("parameter_types").EnumerateArray().Select(e => e.GetString()).ToArray();
        var indices = args.GetProperty("indices").EnumerateArray().ToArray();
        if (indices.Length != types.Length) throw new ArgumentException("Index types and values must have the same length.");
        if (obj is Array array)
        {
            if (types.Length != array.Rank || types.Any(t => t != typeof(int).FullName))
                throw new ArgumentException("Array indices must be System.Int32 values matching its rank.");
            int[] positions = indices.Select(i => i.GetInt32()).ToArray();
            if (!write) return Pack(array.GetValue(positions));
            array.SetValue(ConvertValue(args.GetProperty("value"), obj.GetType().GetElementType()), positions);
        }
        else
        {
            var matches = obj.GetType().GetProperties(BindingFlags.Instance | BindingFlags.Public)
                .Where(p => p.GetIndexParameters().Length != 0 &&
                    p.GetIndexParameters().Select(i => i.ParameterType.FullName).SequenceEqual(types)).ToArray();
            if (matches.Length != 1) throw new ArgumentException("No unique indexer matches those parameter types.");
            var property = matches[0];
            if (write ? !property.CanWrite : !property.CanRead)
                throw new ArgumentException(write ? "Indexer is not writable." : "Indexer is not readable.");
            var parameters = property.GetIndexParameters();
            object[] positions = indices.Select((value, i) => ConvertValue(value, parameters[i].ParameterType)).ToArray();
            if (!write) return Pack(property.GetValue(obj, positions));
            property.SetValue(obj, ConvertValue(args.GetProperty("value"), property.PropertyType), positions);
        }
        return new { written = true };
    }

    private object WrapArray(JsonElement args)
    {
        CheckAttached();
        Type storage = ResolveType(args.GetProperty("storage_type").GetString());
        Type element = ResolveType(args.GetProperty("element_type").GetString());
        if (!IsUnmanaged(storage))
            throw new ArgumentException("Array storage type must be unmanaged.", nameof(storage));
        if (Address(args) == 0) throw new ArgumentOutOfRangeException("address", "Array pointer address cannot be zero.");
        Type arrayType = typeof(MemArray<,>).MakeGenericType(storage, element);
        var array = (OmsiObject)Activator.CreateInstance(arrayType);
        array.InitObject(memory, Address(args));
        return Pack(array);
    }

    private static bool IsUnmanaged(Type type) =>
        type.IsPointer || type.IsPrimitive || type.IsEnum ||
        (type.IsValueType && type.GetFields(BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic)
            .All(field => IsUnmanaged(field.FieldType)));

    private async Task<object> Invoke(JsonElement args)
    {
        var obj = Resolve(args);
        string name = args.GetProperty("member").GetString();
        string[] types = args.GetProperty("parameter_types").EnumerateArray().Select(e => e.GetString()).ToArray();
        var values = args.GetProperty("arguments").EnumerateArray().ToArray();
        Type[] genericTypes = args.TryGetProperty("generic_types", out var genericArgs)
            ? genericArgs.EnumerateArray().Select(e => ResolveType(e.GetString())).ToArray()
            : Array.Empty<Type>();
        var candidates = new List<MethodInfo>();
        foreach (var candidate in obj.GetType().GetMethods(BindingFlags.Instance | BindingFlags.Public))
        {
            if (candidate.Name != name || candidate.IsSpecialName || candidate.DeclaringType == typeof(object))
                continue;
            MethodInfo specialized = candidate;
            if (candidate.IsGenericMethodDefinition)
            {
                var genericParameters = candidate.GetGenericArguments();
                if (genericParameters.Length != genericTypes.Length) continue;
                if (genericParameters.Where((parameter, i) =>
                    parameter.GetCustomAttributesData().Any(a =>
                        a.AttributeType.FullName == "System.Runtime.CompilerServices.IsUnmanagedAttribute") &&
                    !IsUnmanaged(genericTypes[i])).Any()) continue;
                try { specialized = candidate.MakeGenericMethod(genericTypes); }
                catch (ArgumentException) { continue; }
            }
            else if (genericTypes.Length != 0 || candidate.ContainsGenericParameters) continue;
            if (specialized.GetParameters().Select(p => p.ParameterType.FullName).SequenceEqual(types))
                candidates.Add(specialized);
        }
        var matches = candidates.ToArray();
        if (matches.Length != 1 || values.Length != types.Length) throw new ArgumentException("No unique method matches those parameter types and arguments.");
        var method = matches[0];
        var parameters = method.GetParameters();
        object result = method.Invoke(obj, values.Select((v, i) => ConvertValue(v, parameters[i].ParameterType)).ToArray());
        if (result is Task task)
        {
            await task;
            result = task.GetType().IsGenericType ? task.GetType().GetProperty("Result")?.GetValue(task) : null;
        }
        return Pack(result);
    }

    private async Task<object> ConnectNative()
    {
        CheckAttached();
        if (native != null) throw new InvalidOperationException("Native RPC is already connected.");
        RequireUniqueOmsi(process.Id);
        var connection = await NativeRpc.Connect(process.Id);
        try
        {
            CheckAttached();
            RequireUniqueOmsi(process.Id);
        }
        catch
        {
            connection.Dispose();
            throw;
        }
        native = connection;
        return new { server_pid = process.Id, native_connected = true };
    }

    private async Task<object> OpenMap(JsonElement args)
    {
        CheckAttached();
        if (!args.GetProperty("allow_persistent_changes").GetBoolean())
            throw new InvalidOperationException("Map loading can change OMSI saves; explicit consent is required.");
        int timeout = args.GetProperty("timeout_seconds").GetInt32();
        if (timeout < 10 || timeout > 600)
            throw new ArgumentOutOfRangeException(nameof(timeout), "Timeout must be 10 to 600 seconds.");
        string statePath = Path.GetFullPath(args.GetProperty("window_state_file").GetString());
        using (var state = JsonDocument.Parse(File.ReadAllText(statePath)))
        {
            if (state.RootElement.GetProperty("process_id").GetInt32() != process.Id)
                throw new InvalidOperationException("Window state does not identify the attached OMSI process.");
        }
        string helper = Path.Combine(AppContext.BaseDirectory, "OpenMap.ps1");
        if (!File.Exists(helper)) throw new FileNotFoundException("The OMSI map helper is missing.", helper);
        string systemDirectory = Environment.Is64BitOperatingSystem && !Environment.Is64BitProcess
            ? Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.Windows), "Sysnative")
            : Environment.GetFolderPath(Environment.SpecialFolder.System);
        string powershell = Path.Combine(systemDirectory, "WindowsPowerShell", "v1.0", "powershell.exe");
        var start = new ProcessStartInfo(powershell)
        {
            UseShellExecute = false,
            CreateNoWindow = true,
            RedirectStandardOutput = true,
            RedirectStandardError = true
        };
        foreach (string value in new[] { "-NoProfile", "-NonInteractive", "-File", helper,
            "-WindowStateFile", statePath, "-MapName", args.GetProperty("map_name").GetString(),
            "-SpawnName", args.GetProperty("spawn_name").GetString(), "-TimeoutSeconds", timeout.ToString(),
            "-AllowPersistentChanges" })
            start.ArgumentList.Add(value);
        using var helperProcess = Process.Start(start) ?? throw new InvalidOperationException("Could not start the OMSI map helper.");
        Task<string> stdout = helperProcess.StandardOutput.ReadToEndAsync();
        Task<string> stderr = helperProcess.StandardError.ReadToEndAsync();
        using var cancellation = new CancellationTokenSource(TimeSpan.FromSeconds(timeout + 15));
        try { await helperProcess.WaitForExitAsync(cancellation.Token); }
        catch (OperationCanceledException ex)
        {
            helperProcess.Kill();
            await helperProcess.WaitForExitAsync();
            throw new TimeoutException("Map helper timed out; OMSI may still be loading and the outcome is unknown.", ex);
        }
        string output = await stdout;
        string error = await stderr;
        if (helperProcess.ExitCode != 0)
            throw new InvalidOperationException($"OMSI map helper failed (exit {helperProcess.ExitCode}): {error.Trim()}");
        using var result = JsonDocument.Parse(output);
        CheckAttached();
        return result.RootElement.Clone();
    }

    private async Task<object> CallNative(JsonElement args)
    {
        CheckAttached();
        if (native == null) throw new InvalidOperationException("Native RPC is not connected.");
        try
        {
            int result = await native.Call(args.GetProperty("method").GetString(),
                Convert.FromBase64String(args.GetProperty("arguments_base64").GetString()),
                args.GetProperty("timeout_ms").GetInt32());
            return new { value = result };
        }
        catch (IOException)
        {
            native = null;
            throw;
        }
    }

    private async Task<object> InvokeNative(JsonElement args)
    {
        CheckAttached();
        if (native == null) throw new InvalidOperationException("Native RPC is not connected.");
        uint address = args.GetProperty("address").GetUInt32();
        if (address == 0) throw new ArgumentOutOfRangeException(nameof(address), "Function address cannot be zero.");
        uint[] stack = args.GetProperty("stack_args").EnumerateArray().Select(e => e.GetUInt32()).ToArray();
        if (stack.Length > 32) throw new ArgumentOutOfRangeException(nameof(stack), "At most 32 stack words are supported.");
        byte[] arguments = new byte[148];
        BinaryPrimitives.WriteUInt32LittleEndian(arguments.AsSpan(0, 4), address);
        BinaryPrimitives.WriteUInt32LittleEndian(arguments.AsSpan(4, 4), args.GetProperty("eax").GetUInt32());
        BinaryPrimitives.WriteUInt32LittleEndian(arguments.AsSpan(8, 4), args.GetProperty("edx").GetUInt32());
        BinaryPrimitives.WriteUInt32LittleEndian(arguments.AsSpan(12, 4), args.GetProperty("ecx").GetUInt32());
        BinaryPrimitives.WriteInt32LittleEndian(arguments.AsSpan(16, 4), stack.Length);
        for (int i = 0; i < stack.Length; i++)
            BinaryPrimitives.WriteUInt32LittleEndian(arguments.AsSpan(20 + 4 * i, 4), stack[i]);
        try
        {
            int result = await native.Call("InvokeBorland", arguments, args.GetProperty("timeout_ms").GetInt32());
            return new { value = result };
        }
        catch (IOException)
        {
            native = null;
            throw;
        }
    }

    private static int Address(JsonElement args) => unchecked((int)args.GetProperty("address").GetUInt32());
    private object Read(JsonElement args)
    {
        CheckAttached();
        int length = args.GetProperty("length").GetInt32();
        if (length < 1 || length > 1024 * 1024) throw new ArgumentOutOfRangeException(nameof(length), "Length must be 1 to 1048576 bytes.");
        byte[] bytes = new byte[length];
        var read = memory.ReadMemory(Address(args), length, bytes);
        if (read.Count != length) throw new IOException($"Partial read: {read.Count} of {length} bytes.");
        return new { data_base64 = Convert.ToBase64String(bytes) };
    }

    private object WriteMemory(JsonElement args)
    {
        CheckAttached();
        byte[] bytes = Convert.FromBase64String(args.GetProperty("data_base64").GetString());
        if (bytes.Length < 1 || bytes.Length > 1024 * 1024) throw new ArgumentOutOfRangeException(nameof(bytes), "Length must be 1 to 1048576 bytes.");
        if (!WriteProcessMemory(memory.OmsiProcessHandle, new IntPtr(Address(args)), bytes, bytes.Length, out int written))
            throw new System.ComponentModel.Win32Exception(Marshal.GetLastWin32Error(), "Writing OMSI process memory failed.");
        if (written != bytes.Length) throw new IOException($"Partial write: {written} of {bytes.Length} bytes.");
        return new { bytes_written = written };
    }

    public void Dispose()
    {
        native?.Dispose();
        ReleaseMemory(memory);
    }

    private static void ReleaseMemory(Memory value)
    {
        if (value == null) return;
        value.OmsiProcess?.Dispose();
        if (value.OmsiProcessHandle != IntPtr.Zero && !CloseHandle(value.OmsiProcessHandle))
            throw new System.ComponentModel.Win32Exception(Marshal.GetLastWin32Error(), "Closing the OMSI process handle failed.");
    }

    [DllImport("kernel32.dll", SetLastError = true)]
    private static extern bool CloseHandle(IntPtr handle);

    [DllImport("kernel32.dll", SetLastError = true)]
    private static extern bool WriteProcessMemory(IntPtr process, IntPtr address, byte[] buffer, int size, out int written);

    private sealed class ProtocolException : Exception
    {
        public int Code { get; }
        public ProtocolException(int code, string message) : base(message) => Code = code;
    }

    private static async Task Main()
    {
        using var server = new Server();
        await server.Run();
    }
}

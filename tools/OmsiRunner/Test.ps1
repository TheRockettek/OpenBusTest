[CmdletBinding()]
param(
    [string]$Executable = (Join-Path $PSScriptRoot 'bin\Release\net7.0-windows\win-x86\publish\OmsiRunner.exe'),
    [switch]$ProcessIntegration
)

$ErrorActionPreference = 'Stop'
if (-not (Test-Path -LiteralPath $Executable -PathType Leaf)) {
    throw "MCP executable missing; run Build.ps1 first: $Executable"
}

$requests = @(
    '{"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"2024-11-05","capabilities":{},"clientInfo":{"name":"probe","version":"1"}}}'
    '{"jsonrpc":"2.0","method":"notifications/initialized"}'
    '{"jsonrpc":"2.0","id":2,"method":"tools/list","params":{}}'
    '{"jsonrpc":"2.0","id":3,"method":"tools/call","params":{"name":"status","arguments":{}}}'
    ('{"jsonrpc":"2.0","id":4,"method":"tools/call","params":{"name":"attach","arguments":{"pid":' + $PID + '}}}')
    '{"jsonrpc":"2.0","id":5,"method":"tools/call","params":{"name":"memory_read","arguments":{"address":1,"length":1}}}'
    '{"jsonrpc":"2.0","id":6,"method":"tools/call","params":{"name":"missing","arguments":{}}}'
    '{"jsonrpc":"2.0","id":7,"method":"missing","params":{}}'
    '{"jsonrpc":"2.0","id":8,"method":"tools/call","params":{"name":"sdk_get","arguments":{"handle":"globals","member":"Time"}}}'
    '{"jsonrpc":"2.0","id":9,"method":"tools/call","params":{"name":"detach","arguments":{}}}'
    '{invalid json'
)
$lines = @($requests | & $Executable)
if ($LASTEXITCODE -ne 0) { throw "MCP process exited with $LASTEXITCODE." }
if ($lines.Count -ne 10) { throw "Expected ten protocol responses; got $($lines.Count)." }
$responses = @{}
$parseError = $null
foreach ($line in $lines) {
    $message = $line | ConvertFrom-Json
    if ($null -eq $message.id) { $parseError = $message } else { $responses[[int]$message.id] = $message }
}
if ($responses[1].result.protocolVersion -ne '2024-11-05') { throw 'MCP initialization failed.' }
$names = @($responses[2].result.tools | ForEach-Object { $_.name })
foreach ($expected in @('attach', 'detach', 'status', 'sdk_members', 'sdk_get', 'sdk_set', 'sdk_call', 'sdk_array', 'sdk_index_get', 'sdk_index_set', 'connect_native', 'native_methods', 'native_call', 'native_invoke', 'open_map', 'memory_read', 'memory_write')) {
    if ($expected -notin $names) { throw "Missing MCP tool $expected." }
}
$state = $responses[3].result.content[0].text | ConvertFrom-Json
if ($state.attached) { throw 'Unexpected attached status.' }
foreach ($id in @(4, 5, 6, 8)) {
    if (-not $responses[$id].result.isError) { throw "Expected a tool error for request $id." }
}
if ($responses[7].error.code -ne -32601) { throw 'Unknown protocol method did not return method-not-found.' }
if ($responses[9].result.isError) { throw 'Detach without a connection failed.' }
if ($null -eq $parseError -or $parseError.error.code -ne -32700) { throw 'Invalid JSON did not return a parse error.' }
Write-Output 'MCP stdio initialization, discovery, status, and rejection tests passed.'

if ($ProcessIntegration) {
    if (Get-Process -Name Omsi -ErrorAction SilentlyContinue) {
        throw 'Close any running OMSI process before starting the disposable process test.'
    }
    $hostProject = Join-Path $PSScriptRoot '..\..\tests\OmsiRunnerHost\OmsiRunnerHost.csproj'
    & dotnet publish $hostProject -c Release -r win-x86 --self-contained true `
        --source 'https://api.nuget.org/v3/index.json'
    if ($LASTEXITCODE -ne 0) { throw 'Disposable process test build failed.' }
    $hostExecutable = Join-Path $PSScriptRoot '..\..\tests\OmsiRunnerHost\bin\Release\net7.0-windows\win-x86\publish\Omsi.exe'
    $start = [System.Diagnostics.ProcessStartInfo]::new()
    $start.FileName = [System.IO.Path]::GetFullPath($hostExecutable)
    $start.UseShellExecute = $false
    $start.CreateNoWindow = $true
    $start.RedirectStandardInput = $true
    $start.RedirectStandardOutput = $true
    $start.RedirectStandardError = $true
    $nativeInvoker = Join-Path $PSScriptRoot 'NativePlugin\bin\x86\Release\net5.0-windows\OpenBusNativeInvoker.dll'
    if (-not (Test-Path -LiteralPath $nativeInvoker -PathType Leaf)) {
        throw 'Build the native plugin with -Framework net5.0-windows before -ProcessIntegration.'
    }
    $start.EnvironmentVariables['OPENBUS_TEST_NATIVE_INVOKER'] = [System.IO.Path]::GetFullPath($nativeInvoker)
    $hostProcess = [System.Diagnostics.Process]::Start($start)
    try {
        $address = [uint32]$hostProcess.StandardOutput.ReadLine()
        if ($address -eq 0) { throw 'Disposable process did not return a valid test buffer.' }
        $hostProcess.StandardInput.WriteLine('invoke-test')
        $hostProcess.StandardInput.Flush()
        if ($hostProcess.StandardOutput.ReadLine() -ne 'invoke-passed') { throw 'Native register/stack invocation test failed.' }
        $hostProcess.StandardInput.WriteLine('timer-test')
        $hostProcess.StandardInput.Flush()
        if ($hostProcess.StandardOutput.ReadLine() -ne 'timer-passed') { throw 'Window-thread dispatcher test failed.' }
        $hostProcess.StandardInput.WriteLine('fixture')
        $hostProcess.StandardInput.Flush()
        $arrayAddress = [uint32]$hostProcess.StandardOutput.ReadLine()
        if ($arrayAddress -eq 0) { throw 'Disposable process did not return a valid SDK array address.' }
        $hostProcess.StandardInput.WriteLine('rpc-start')
        $hostProcess.StandardInput.Flush()
        if ($hostProcess.StandardOutput.ReadLine() -ne 'rpc-ready') { throw 'Disposable RPC server did not start.' }
        $rawRequests = @(
            ('{"jsonrpc":"2.0","id":1,"method":"tools/call","params":{"name":"attach","arguments":{"pid":' + $hostProcess.Id + '}}}')
            ('{"jsonrpc":"2.0","id":2,"method":"tools/call","params":{"name":"memory_read","arguments":{"address":' + $address + ',"length":4}}}')
            ('{"jsonrpc":"2.0","id":3,"method":"tools/call","params":{"name":"memory_write","arguments":{"address":' + $address + ',"data_base64":"CQgHBg=="}}}')
            ('{"jsonrpc":"2.0","id":4,"method":"tools/call","params":{"name":"memory_read","arguments":{"address":' + $address + ',"length":4}}}')
            '{"jsonrpc":"2.0","id":5,"method":"tools/call","params":{"name":"memory_read","arguments":{"address":0,"length":1}}}'
            '{"jsonrpc":"2.0","id":6,"method":"tools/call","params":{"name":"connect_native","arguments":{}}}'
            '{"jsonrpc":"2.0","id":7,"method":"tools/call","params":{"name":"native_call","arguments":{"method":"GetMem","arguments_base64":"KgAAAA==","timeout_ms":1000}}}'
            '{"jsonrpc":"2.0","id":35,"method":"tools/call","params":{"name":"native_invoke","arguments":{"address":4096,"eax":1,"edx":2,"ecx":3,"stack_args":[4,5],"timeout_ms":1000}}}'
            '{"jsonrpc":"2.0","id":36,"method":"tools/call","params":{"name":"native_invoke","arguments":{"address":0,"eax":1,"edx":2,"ecx":3,"stack_args":[],"timeout_ms":1000}}}'
            ('{"jsonrpc":"2.0","id":37,"method":"tools/call","params":{"name":"native_invoke","arguments":{"address":4096,"eax":0,"edx":0,"ecx":0,"stack_args":[' + ((1..33) -join ',') + '],"timeout_ms":1000}}}')
            ('{"jsonrpc":"2.0","id":38,"method":"tools/call","params":{"name":"native_call","arguments":{"method":"InvokeBorland","arguments_base64":"' + [Convert]::ToBase64String([byte[]]::new(148)) + '","timeout_ms":1000}}}')
            '{"jsonrpc":"2.0","id":39,"method":"tools/call","params":{"name":"open_map","arguments":{"window_state_file":"missing.json","map_name":"Grundorf","spawn_name":"Test","timeout_seconds":30,"allow_persistent_changes":false}}}'
            '{"jsonrpc":"2.0","id":40,"method":"tools/call","params":{"name":"open_map","arguments":{"window_state_file":"missing.json","map_name":"Grundorf","spawn_name":"Test","timeout_seconds":1,"allow_persistent_changes":true}}}'
            '{"jsonrpc":"2.0","id":41,"method":"tools/call","params":{"name":"open_map","arguments":{"window_state_file":"missing.json","map_name":"Grundorf","spawn_name":"Test","timeout_seconds":30,"allow_persistent_changes":true}}}'
            '{"jsonrpc":"2.0","id":8,"method":"tools/call","params":{"name":"native_call","arguments":{"method":"GetMem","arguments_base64":"Kg==","timeout_ms":1000}}}'
            '{"jsonrpc":"2.0","id":9,"method":"tools/call","params":{"name":"status","arguments":{}}}'
            '{"jsonrpc":"2.0","id":10,"method":"tools/call","params":{"name":"native_call","arguments":{"method":"GetMem","arguments_base64":"/////w==","timeout_ms":200}}}'
            '{"jsonrpc":"2.0","id":11,"method":"tools/call","params":{"name":"status","arguments":{}}}'
            ('{"jsonrpc":"2.0","id":13,"method":"tools/call","params":{"name":"sdk_array","arguments":{"address":' + $arrayAddress + ',"storage_type":"OmsiHook.OmsiTTLogDetailedInternal","element_type":"OmsiHook.OmsiTTLogDetailed"}}}')
            '{"jsonrpc":"2.0","id":14,"method":"tools/call","params":{"name":"sdk_members","arguments":{"handle":"object-1"}}}'
            '{"jsonrpc":"2.0","id":15,"method":"tools/call","params":{"name":"sdk_index_get","arguments":{"handle":"object-1","parameter_types":["System.Int32"],"indices":[0]}}}'
            '{"jsonrpc":"2.0","id":16,"method":"tools/call","params":{"name":"sdk_get","arguments":{"handle":"object-2","member":"eta"}}}'
            '{"jsonrpc":"2.0","id":17,"method":"tools/call","params":{"name":"sdk_index_get","arguments":{"handle":"object-1","parameter_types":["System.Int32"],"indices":[1]}}}'
            '{"jsonrpc":"2.0","id":18,"method":"tools/call","params":{"name":"sdk_get","arguments":{"handle":"object-1","member":"WrappedArray"}}}'
            '{"jsonrpc":"2.0","id":19,"method":"tools/call","params":{"name":"sdk_index_get","arguments":{"handle":"object-3","parameter_types":["System.Int32"],"indices":[0]}}}'
            '{"jsonrpc":"2.0","id":20,"method":"tools/call","params":{"name":"sdk_set","arguments":{"handle":"object-4","member":"eta","value":456}}}'
            '{"jsonrpc":"2.0","id":21,"method":"tools/call","params":{"name":"sdk_index_set","arguments":{"handle":"object-3","parameter_types":["System.Int32"],"indices":[0],"value":{"$handle":"object-4"}}}}'
            '{"jsonrpc":"2.0","id":22,"method":"tools/call","params":{"name":"sdk_index_get","arguments":{"handle":"object-3","parameter_types":["System.Int32"],"indices":[0]}}}'
            '{"jsonrpc":"2.0","id":23,"method":"tools/call","params":{"name":"sdk_get","arguments":{"handle":"object-5","member":"eta"}}}'
            '{"jsonrpc":"2.0","id":24,"method":"tools/call","params":{"name":"sdk_index_get","arguments":{"handle":"object-3","parameter_types":["System.String"],"indices":["0"]}}}'
            ('{"jsonrpc":"2.0","id":25,"method":"tools/call","params":{"name":"sdk_array","arguments":{"address":' + $arrayAddress + ',"storage_type":"System.Int32","element_type":"System.Int32"}}}')
            '{"jsonrpc":"2.0","id":26,"method":"tools/call","params":{"name":"sdk_index_set","arguments":{"handle":"object-6","parameter_types":["System.Int32"],"indices":[0],"value":42}}}'
            '{"jsonrpc":"2.0","id":27,"method":"tools/call","params":{"name":"sdk_index_get","arguments":{"handle":"object-6","parameter_types":["System.Int32"],"indices":[0]}}}'
            '{"jsonrpc":"2.0","id":28,"method":"tools/call","params":{"name":"sdk_index_set","arguments":{"handle":"object-6","parameter_types":["System.Int32"],"indices":[0],"value":0}}}'
            ('{"jsonrpc":"2.0","id":29,"method":"tools/call","params":{"name":"sdk_array","arguments":{"address":' + $arrayAddress + ',"storage_type":"OmsiHook.OmsiTTLogDetailed","element_type":"OmsiHook.OmsiTTLogDetailed"}}}')
            '{"jsonrpc":"2.0","id":30,"method":"tools/call","params":{"name":"sdk_array","arguments":{"address":0,"storage_type":"System.Int32","element_type":"System.Int32"}}}'
            '{"jsonrpc":"2.0","id":31,"method":"tools/call","params":{"name":"sdk_members","arguments":{"handle":"memory"}}}'
            ('{"jsonrpc":"2.0","id":32,"method":"tools/call","params":{"name":"sdk_call","arguments":{"handle":"memory","member":"ReadMemory","generic_types":["System.UInt32"],"parameter_types":["System.UInt32"],"arguments":[' + $address + ']}}}')
            ('{"jsonrpc":"2.0","id":33,"method":"tools/call","params":{"name":"sdk_call","arguments":{"handle":"memory","member":"ReadMemory","generic_types":["System.String"],"parameter_types":["System.UInt32"],"arguments":[' + $address + ']}}}')
            ('{"jsonrpc":"2.0","id":34,"method":"tools/call","params":{"name":"sdk_call","arguments":{"handle":"memory","member":"ReadMemory","generic_types":["OmsiHook.OmsiTTLogDetailed"],"parameter_types":["System.UInt32"],"arguments":[' + $address + ']}}}')
            '{"jsonrpc":"2.0","id":12,"method":"tools/call","params":{"name":"detach","arguments":{}}}'
        )
        $rawLines = @($rawRequests | & $Executable)
        if ($LASTEXITCODE -ne 0 -or $rawLines.Count -ne 41) { throw 'Disposable process MCP session failed.' }
        $raw = @{}
        foreach ($line in $rawLines) {
            $message = $line | ConvertFrom-Json
            $raw[[int]$message.id] = $message
        }
        foreach ($id in @(1, 2, 3, 4, 6, 7, 9, 11, 12, 13, 14, 15, 16, 18, 19, 20, 21, 22, 23, 25, 26, 27, 28, 31, 32, 35)) {
            if ($raw[$id].error -or $raw[$id].result.isError) { throw "Disposable process request $id failed: $($raw[$id] | ConvertTo-Json -Depth 10 -Compress)" }
        }
        if (-not $raw[5].result.isError) { throw 'Reading an invalid address unexpectedly succeeded.' }
        if (-not $raw[8].result.isError) { throw 'Invalid native RPC argument length was accepted.' }
        if (-not $raw[17].result.isError -or -not $raw[24].result.isError -or
            -not $raw[29].result.isError -or -not $raw[30].result.isError -or
            -not $raw[33].result.isError -or -not $raw[34].result.isError -or
            -not $raw[36].result.isError -or -not $raw[37].result.isError -or -not $raw[38].result.isError -or
            -not $raw[39].result.isError -or -not $raw[40].result.isError -or -not $raw[41].result.isError) {
            throw 'Invalid SDK array access was accepted.'
        }
        $memoryMembers = $raw[31].result.content[0].text | ConvertFrom-Json
        $genericRead = $raw[32].result.content[0].text | ConvertFrom-Json
        if (@($memoryMembers.methods | Where-Object { $_.Name -eq 'ReadMemory' -and $_.generic_parameters.Count -eq 1 }).Count -lt 1 -or
            $genericRead.value -ne [BitConverter]::ToUInt32([byte[]]@(9, 8, 7, 6), 0)) {
            throw 'Generic SDK method discovery or invocation returned incorrect values.'
        }
        $members = $raw[14].result.content[0].text | ConvertFrom-Json
        $itemValue = $raw[16].result.content[0].text | ConvertFrom-Json
        $updatedValue = $raw[23].result.content[0].text | ConvertFrom-Json
        $remoteValue = $raw[27].result.content[0].text | ConvertFrom-Json
        if (@($members.indexers | Where-Object { $_.parameters[0].type -eq 'System.Int32' }).Count -ne 1 -or
            $itemValue.value -ne 123 -or $updatedValue.value -ne 456 -or $remoteValue.value -ne 42) {
            throw 'SDK indexer discovery or read/write returned incorrect values.'
        }
        if (-not $raw[10].result.isError -or $raw[10].result.content[0].text -notmatch 'outcome is unknown') {
            throw 'Timed-out native RPC did not report an unknown outcome.'
        }
        $nativeResult = $raw[7].result.content[0].text | ConvertFrom-Json
        $invokeResult = $raw[35].result.content[0].text | ConvertFrom-Json
        $beforeTimeout = $raw[9].result.content[0].text | ConvertFrom-Json
        $afterTimeout = $raw[11].result.content[0].text | ConvertFrom-Json
        if ($nativeResult.value -ne 43 -or $invokeResult.value -ne 60 -or -not $beforeTimeout.native_connected -or $afterTimeout.native_connected) {
            throw 'Native RPC result or connection state was incorrect.'
        }
        $before = $raw[2].result.content[0].text | ConvertFrom-Json
        $written = $raw[3].result.content[0].text | ConvertFrom-Json
        $after = $raw[4].result.content[0].text | ConvertFrom-Json
        if ($before.data_base64 -ne 'AQIDBA==' -or $written.bytes_written -ne 4 -or $after.data_base64 -ne 'CQgHBg==') {
            throw 'Disposable process raw-memory values did not match.'
        }
        $hostProcess.StandardInput.WriteLine('rpc-wait')
        $hostProcess.StandardInput.Flush()
        if ($hostProcess.StandardOutput.ReadLine() -ne 'rpc-stopped') { throw 'Fake RPC server did not stop.' }
        $hostProcess.StandardInput.WriteLine('rpc-start-mismatch')
        $hostProcess.StandardInput.Flush()
        if ($hostProcess.StandardOutput.ReadLine() -ne 'rpc-ready') { throw 'Mismatch RPC server did not start.' }
        $mismatchRequests = @(
            ('{"jsonrpc":"2.0","id":1,"method":"tools/call","params":{"name":"attach","arguments":{"pid":' + $hostProcess.Id + '}}}')
            '{"jsonrpc":"2.0","id":2,"method":"tools/call","params":{"name":"connect_native","arguments":{}}}'
            '{"jsonrpc":"2.0","id":3,"method":"tools/call","params":{"name":"status","arguments":{}}}'
            '{"jsonrpc":"2.0","id":4,"method":"tools/call","params":{"name":"detach","arguments":{}}}'
        )
        $mismatchLines = @($mismatchRequests | & $Executable)
        if ($LASTEXITCODE -ne 0 -or $mismatchLines.Count -ne 4) { throw 'Mismatched pipe session failed.' }
        $mismatch = @{}
        foreach ($line in $mismatchLines) {
            $message = $line | ConvertFrom-Json
            $mismatch[[int]$message.id] = $message
        }
        $mismatchState = $mismatch[3].result.content[0].text | ConvertFrom-Json
        if ($mismatch[1].result.isError -or -not $mismatch[2].result.isError -or
            $mismatch[2].result.content[0].text -notmatch 'different server sessions' -or
            $mismatchState.native_connected -or $mismatch[4].result.isError) {
            throw 'Mismatched RPC pipes were not rejected cleanly.'
        }
        $hostProcess.StandardInput.WriteLine('rpc-wait')
        $hostProcess.StandardInput.Flush()
        if ($hostProcess.StandardOutput.ReadLine() -ne 'rpc-stopped') { throw 'Mismatch RPC server did not stop.' }
        $foreignRx = [System.IO.Pipes.NamedPipeServerStream]::new(
            'OpenBusOmsiRPC_RX_v1', [System.IO.Pipes.PipeDirection]::InOut, 1,
            [System.IO.Pipes.PipeTransmissionMode]::Byte, [System.IO.Pipes.PipeOptions]::Asynchronous)
        $foreignTx = [System.IO.Pipes.NamedPipeServerStream]::new(
            'OpenBusOmsiRPC_TX_v1', [System.IO.Pipes.PipeDirection]::InOut, 1,
            [System.IO.Pipes.PipeTransmissionMode]::Byte, [System.IO.Pipes.PipeOptions]::Asynchronous)
        try {
            $acceptRx = $foreignRx.WaitForConnectionAsync()
            $acceptTx = $foreignTx.WaitForConnectionAsync()
            $foreignLines = @($mismatchRequests | & $Executable)
            if ($LASTEXITCODE -ne 0 -or $foreignLines.Count -ne 4) { throw 'Foreign pipe server session failed.' }
            $foreign = @{}
            foreach ($line in $foreignLines) {
                $message = $line | ConvertFrom-Json
                $foreign[[int]$message.id] = $message
            }
            $foreignState = $foreign[3].result.content[0].text | ConvertFrom-Json
            if (-not $acceptRx.Wait(1000) -or -not $acceptTx.Wait(1000) -or
                $foreign[1].result.isError -or -not $foreign[2].result.isError -or
                $foreign[2].result.content[0].text -notmatch 'does not match OMSI PID' -or
                $foreignState.native_connected -or $foreign[4].result.isError) {
                throw 'Foreign RPC pipe server was not rejected cleanly.'
            }
        } finally {
            $foreignRx.Dispose()
            $foreignTx.Dispose()
        }
        $hostProcess.StandardInput.WriteLine('read')
        $hostProcess.StandardInput.Flush()
        if ($hostProcess.StandardOutput.ReadLine() -ne 'CQgHBg==') { throw 'The target process did not observe the written bytes.' }
        $hostProcess.StandardInput.WriteLine('exit')
        $hostProcess.StandardInput.Flush()
        if (-not $hostProcess.WaitForExit(10000) -or $hostProcess.ExitCode -ne 0) { throw 'Disposable process did not exit cleanly.' }
        Write-Output 'Disposable x86 process memory, SDK indexers, paired RPC, mismatch, foreign PID, timeout, and detach tests passed.'
    } finally {
        if (-not $hostProcess.HasExited) { $hostProcess.Kill(); $hostProcess.WaitForExit() }
        $hostProcess.Dispose()
    }
}

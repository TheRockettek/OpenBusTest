extern "C" __declspec(dllexport) __declspec(naked) int __cdecl OpenBusInvoke(
    unsigned int address, unsigned int regEax, unsigned int regEdx, unsigned int regEcx,
    const unsigned int* stackArguments, int stackCount)
{
    __asm {
        push ebp
        mov ebp, esp
        push ebx
        push esi
        push edi
        mov ebx, [ebp + 28]
        mov esi, [ebp + 24]
    copy_arguments:
        test ebx, ebx
        jz invoke_target
        dec ebx
        push dword ptr [esi + ebx * 4]
        jmp copy_arguments
    invoke_target:
        mov eax, [ebp + 12]
        mov edx, [ebp + 16]
        mov ecx, [ebp + 20]
        call dword ptr [ebp + 8]
        lea esp, [ebp - 12]
        pop edi
        pop esi
        pop ebx
        pop ebp
        ret
    }
}

extern "C" __declspec(dllexport) __declspec(naked) int __cdecl OpenBusInvokeTestTarget()
{
    __asm {
        add eax, edx
        add eax, ecx
        add eax, [esp + 4]
        mov edx, [esp + 8]
        imul edx, 10
        add eax, edx
        ret 8
    }
}

extern "C" __declspec(dllexport) __declspec(naked) int __cdecl OpenBusInvokeTestZero()
{
    __asm {
        add eax, edx
        add eax, ecx
        ret
    }
}

extern "C" __declspec(dllexport) __declspec(naked) int __cdecl OpenBusInvokeTestMaximum()
{
    __asm {
        add eax, [esp + 4]
        add eax, [esp + 128]
        ret
    }
}

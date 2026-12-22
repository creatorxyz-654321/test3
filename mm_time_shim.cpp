// mm_time_shim.cpp -- makes the ASI load on Windows 7 / Vista-era systems.
//
// PROBLEM: the MSVC toolchain on the GitHub runner links a static C++ runtime (/MT) whose time code imports
// KERNEL32!GetSystemTimePreciseAsFileTime, which exists only on Windows 8+. On older Windows the game shows
// "The procedure entry point GetSystemTimePreciseAsFileTime could not be located in KERNEL32.dll" and refuses to start.
//
// FIX (inside the ASI, nothing to install): mm_time_shim.asm defines the import-table slot
// __imp__GetSystemTimePreciseAsFileTime@4 itself and points it at the function below. The linker therefore never
// creates a KERNEL32 import for that name. The shim uses the real API when Windows has it and falls back to
// GetSystemTimeAsFileTime (millisecond-class precision, plenty for the STL's needs) when it does not.
#include <windows.h>

extern "C" void __stdcall MmPreciseTimeShim(LPFILETIME ft) {
    typedef VOID(WINAPI* Fn)(LPFILETIME);
    static Fn fn = (Fn)(INT_PTR)-1;                       // -1 = not resolved yet (benign race: same result every time)
    if (fn == (Fn)(INT_PTR)-1) {
        HMODULE k = GetModuleHandleW(L"kernel32.dll");
        fn = k ? (Fn)GetProcAddress(k, "GetSystemTimePreciseAsFileTime") : nullptr;
    }
    if (fn) fn(ft);
    else    GetSystemTimeAsFileTime(ft);
}

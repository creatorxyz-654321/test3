; mm_time_shim.asm -- defines the import-table slot for GetSystemTimePreciseAsFileTime (x86, stdcall, 1 arg)
; Assemble: ml /nologo /c /coff /safeseh /Fo mm_time_shim_asm.obj mm_time_shim.asm
.386
.MODEL FLAT
EXTERN _MmPreciseTimeShim@4:PROC
PUBLIC __imp__GetSystemTimePreciseAsFileTime@4
.DATA
__imp__GetSystemTimePreciseAsFileTime@4 DD _MmPreciseTimeShim@4
END

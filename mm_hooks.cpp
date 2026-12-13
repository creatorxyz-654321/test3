// mm_hooks.cpp -- SafetyHook + Zydis (+ Zycore) module. Compiled WITHOUT Plugin-SDK headers (see mm_hooks.h).
// Official repos: cursey/safetyhook, zyantific/zydis, zyantific/zycore-c.   Needs C++23 (SafetyHook uses std::expected).
#include <cstdint>
#include <cstddef>
#include <utility>
#include <safetyhook.hpp>
#include <Zydis/Zydis.h>
#include "mm_hooks.h"

namespace mmhook {

void*    g_playerClump = nullptr;
unsigned g_tick = 0;
bool     g_inOwnBlend = false;
unsigned g_gameBlendTick = 0;
unsigned g_gameBlendCount = 0;
unsigned g_ownSeen = 0;
bool     g_installed = false;

static LogFn     s_log = nullptr;
static bool      s_verified = false, s_tried = false;
static uintptr_t s_target = 0;
static safetyhook::InlineHook s_hk;

// GTA SA 1.0 US executable code range (image base 0x400000)
static inline bool InGameText(uintptr_t a) { return a >= 0x401000 && a < 0x858000; }

// Decodes a function of OUR module and returns the first game-text address it calls or jumps to
// (call rel32, jmp rel32, or mov reg,imm32 + call reg). Follows up to 3 levels of calls into our own module, because
// the SDK wrapper may sit behind a thunk.
static uintptr_t ResolveGameTarget(const uint8_t* fn, int depth) {
    if (!fn || depth > 3) return 0;
    ZydisDecoder dec;
    if (!ZYAN_SUCCESS(ZydisDecoderInit(&dec, ZYDIS_MACHINE_MODE_LEGACY_32, ZYDIS_STACK_WIDTH_32))) return 0;
    uintptr_t lastImm = 0;
    size_t off = 0;
    for (int n = 0; n < 48 && off < 256; ++n) {
        ZydisDecodedInstruction ins; ZydisDecodedOperand op[ZYDIS_MAX_OPERAND_COUNT];
        if (!ZYAN_SUCCESS(ZydisDecoderDecodeFull(&dec, fn + off, 15, &ins, op))) return 0;
        if (ins.mnemonic == ZYDIS_MNEMONIC_MOV && op[0].type == ZYDIS_OPERAND_TYPE_REGISTER &&
            op[1].type == ZYDIS_OPERAND_TYPE_IMMEDIATE && !op[1].imm.is_relative) {
            uintptr_t v = (uintptr_t)op[1].imm.value.u;
            if (InGameText(v)) lastImm = v;
        } else if (ins.mnemonic == ZYDIS_MNEMONIC_CALL || ins.mnemonic == ZYDIS_MNEMONIC_JMP) {
            uintptr_t tgt = 0;
            if (op[0].type == ZYDIS_OPERAND_TYPE_IMMEDIATE) {
                ZyanU64 abs = 0;
                if (ZYAN_SUCCESS(ZydisCalcAbsoluteAddress(&ins, &op[0], (ZyanU64)(uintptr_t)(fn + off), &abs))) tgt = (uintptr_t)abs;
            } else if (op[0].type == ZYDIS_OPERAND_TYPE_REGISTER) {
                tgt = lastImm;
            }
            if (InGameText(tgt)) return tgt;
            if (tgt) { uintptr_t r = ResolveGameTarget((const uint8_t*)tgt, depth + 1); if (r) return r; }
        } else if (ins.mnemonic == ZYDIS_MNEMONIC_RET) {
            return 0;
        }
        off += ins.length;
    }
    return 0;
}

// Hook body. Signature of the hierarchy overload: CAnimBlendAssociation* __cdecl (RpClump*, CAnimBlendHierarchy*, unsigned, float)
static void* __cdecl HkBlend(void* clump, void* hier, unsigned flags, float delta) {
    if (clump && clump == g_playerClump) {
        if (g_inOwnBlend) ++g_ownSeen;
        else {
            g_gameBlendTick = g_tick; ++g_gameBlendCount;
            if (g_gameBlendCount <= 40 && s_log) s_log("hook: GAME blended hier=%p flags=0x%X delta=%.2f", hier, flags, delta);
        }
    }
    return s_hk.call<void*>(clump, hier, flags, delta);
}

// SafetyHook returns the hook directly or std::expected<hook, Error> depending on version: accept both.
template <class R>
static bool TakeHook(R&& r, safetyhook::InlineHook& out) {
    if constexpr (requires { r.has_value(); r.value(); }) {
        if (!r.has_value()) return false;
        out = std::move(r.value());
        return true;
    } else {
        out = std::move(r);
        return (bool)out;
    }
}

void Install(LogFn log, const void* probeFn) {
    if (s_tried) return;
    s_tried = true; s_log = log;
    uintptr_t t = ResolveGameTarget((const uint8_t*)probeFn, 0);
    if (!t) { log("hook: could not resolve the game address of BlendAnimation from the SDK wrapper; hook NOT installed"); return; }
    s_target = t;
    {   // the target must decode as code for at least 4 instructions
        ZydisDecoder dec; ZydisDecoderInit(&dec, ZYDIS_MACHINE_MODE_LEGACY_32, ZYDIS_STACK_WIDTH_32);
        size_t off = 0; int ok = 0;
        for (int i = 0; i < 4; ++i) {
            ZydisDecodedInstruction ins; ZydisDecodedOperand op[ZYDIS_MAX_OPERAND_COUNT];
            if (!ZYAN_SUCCESS(ZydisDecoderDecodeFull(&dec, (const uint8_t*)t + off, 15, &ins, op))) break;
            off += ins.length; ++ok;
        }
        if (ok < 4) { log("hook: resolved address 0x%X does not decode as code; hook NOT installed", (unsigned)t); return; }
    }
    if (!TakeHook(safetyhook::create_inline((void*)t, (void*)&HkBlend), s_hk)) { log("hook: SafetyHook failed to hook 0x%X", (unsigned)t); return; }
    g_installed = true;
    log("hook: SafetyHook inline hook installed on CAnimManager::BlendAnimation @0x%X (address decoded by Zydis); awaiting self-check", (unsigned)t);
}

void VerifyAfterOwnCall(unsigned before) {
    if (!g_installed || s_verified) return;
    if (g_ownSeen > before) { s_verified = true; if (s_log) s_log("hook: self-check PASSED (own BlendAnimation call observed)"); }
    else {
        if (s_log) s_log("hook: self-check FAILED (own call not observed) -> removing hook; address 0x%X was wrong", (unsigned)s_target);
        s_hk.reset(); g_installed = false;
    }
}

} // namespace mmhook

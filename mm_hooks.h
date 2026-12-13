// =============================================================================
//  mm_hooks.h  --  v11: interface to the SafetyHook + Zydis (+ Zycore) hook module     [only with /DMM_SAFETYHOOK]
//
//  The implementation lives in mm_hooks.cpp, compiled as a SEPARATE translation unit that never sees Plugin-SDK
//  headers. Reason (from the CI log): Plugin-SDK bundles its own safetyhook.hpp and plugin.h includes it, so the
//  official SafetyHook headers cannot be included in the same file as the SDK (C2011 redefinitions).
//  This header therefore contains no library types at all.
//
//  WHAT IT DOES: observes every CAnimManager::BlendAnimation call the GAME makes for the player (SafetyHook inline
//  hook; Zydis decodes the SDK wrapper to find the game address, and SafetyHook uses it to relocate instructions),
//  so a playing turn clip can yield when the game starts an animation of its own (the v10 "random stop animation"
//  bug). The hook only observes and forwards; it never changes gameplay. It self-verifies on our first own call.
// =============================================================================
#pragma once
#ifdef MM_SAFETYHOOK
namespace mmhook {
typedef void (*LogFn)(const char* fmt, ...);

extern void*    g_playerClump;      // set by main.cpp every tick (opaque RpClump*)
extern unsigned g_tick;             // set by main.cpp every tick
extern bool     g_inOwnBlend;       // main.cpp sets this around its own BlendAnimation calls
extern unsigned g_gameBlendTick;
extern unsigned g_gameBlendCount;
extern unsigned g_ownSeen;
extern bool     g_installed;

// probeFn = out-of-line function in main.cpp that calls CAnimManager::BlendAnimation through the SDK wrapper.
void Install(LogFn log, const void* probeFn);
void VerifyAfterOwnCall(unsigned ownSeenBefore);

inline bool GameBlendedRecently(unsigned ticks) { return g_installed && g_gameBlendCount > 0 && (g_tick - g_gameBlendTick) <= ticks; }
} // namespace mmhook
#endif

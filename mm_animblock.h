// =============================================================================
// mm_animblock.h  --  MotionMatching v15.3: "while one of these animations plays, BodyLean and WASD movement are off"
// =============================================================================
// SDK-free (tools/test_animblock.cpp exercises it offline). The game side (main.cpp) only collects the player's animation associations
// (group, id, name hash, blend amount, playing) and feeds them to Blocker::Update every tick.
//
// INI section [AnimDisable]: any number of slots, nothing to count or to renumber. Every line is a slot (or several, separated by commas):
//     Anim=JUMP_LAUNCH            an animation NAME (case does not matter; matched through the name hash of the animation, so animations that
//                                 mods add with their own IFP work too)
//     Anim=50                     an animation ID (the game's own anim id, any group)
//     Anim=0:50                   group 0 (default ped block) + id 50          Anim=default:50   the group by NAME
//     Anim=70:*                   every animation of group 70 (the jetpack)    Anim=jetpack:*
//     Anim=0x2F1C3A5B             the raw name hash (printed by the F9 dump for every playing animation)
//     Anim1=..., Anim2=..., Anim=... again, or just a bare line   FLY_loop      all work: any key that starts with "Anim", or a line without '='.
// Lines starting with ';' are comments. Settings of the section (Enabled, MinBlend, ReleaseDelay, FadeTime, KeepMouseTilt) are not slots.
// =============================================================================
#pragma once
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <vector>

namespace mmab {

// CKeyGen::GetUppercaseKey: CRC-32 (reflected, poly 0xEDB88320) of the UPPER-CASED string, start 0xFFFFFFFF, no final inversion.
// The game stores this as CAnimBlendHierarchy::m_hashKey (first dword of the hierarchy).
inline uint32_t UpperKey(const char* s) {
    static uint32_t table[256]; static bool init = false;
    if (!init) {
        for (uint32_t i = 0; i < 256; ++i) { uint32_t c = i; for (int k = 0; k < 8; ++k) c = (c & 1) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1); table[i] = c; }
        init = true;
    }
    uint32_t key = 0xFFFFFFFFu;
    for (; *s; ++s) { unsigned char ch = (unsigned char)*s; if (ch >= 'a' && ch <= 'z') ch = (unsigned char)(ch - 32); key = table[(ch ^ key) & 0xFF] ^ (key >> 8); }
    return key;
}

enum Kind { K_NAME = 0, K_HASH = 1, K_ID = 2, K_GROUP_ID = 3 };
struct Entry {
    int      kind;
    int      group;          // K_GROUP_ID: numeric group, or -1 when the group was given by name
    char     groupName[32];  // lower case, when given by name
    int      id;             // -1 = any id (the "*" form)
    uint32_t hash;
    char     text[64];       // what the user typed (for the log)
    unsigned hits;           // how many ticks this slot matched
};
struct Assoc { int group; int id; uint32_t hash; float blend; bool playing; const char* groupName; };

inline char Low(char c) { return (c >= 'A' && c <= 'Z') ? (char)(c + 32) : c; }
inline bool EqNoCase(const char* a, const char* b) { for (; *a && *b; ++a, ++b) if (Low(*a) != Low(*b)) return false; return *a == *b; }
inline bool IsNumber(const char* s) { if (*s == '-') ++s; if (!*s) return false; for (; *s; ++s) if (*s < '0' || *s > '9') return false; return true; }
inline bool IsHex(const char* s) { if (s[0] != '0' || (s[1] != 'x' && s[1] != 'X') || !s[2]) return false; for (s += 2; *s; ++s) if (!((*s >= '0' && *s <= '9') || (*s >= 'a' && *s <= 'f') || (*s >= 'A' && *s <= 'F'))) return false; return true; }
inline bool IsName(const char* s) { if (!*s) return false; for (; *s; ++s) { char c = *s; if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_' || c == '.' || c == '-')) return false; } return true; }

// one token ("JUMP_LAUNCH", "50", "0:50", "jetpack:*", "0x2F1C3A5B") -> Entry. false = not understood.
inline bool ParseToken(const char* tok, Entry* e) {
    memset(e, 0, sizeof *e); e->group = -1; e->id = -1;
    size_t L = strlen(tok);
    if (L == 0 || L >= sizeof e->text) return false;
    memcpy(e->text, tok, L + 1);
    const char* colon = strchr(tok, ':');
    if (colon) {
        char left[40], right[40]; size_t ll = (size_t)(colon - tok), rl = strlen(colon + 1);
        if (ll == 0 || ll >= sizeof left || rl == 0 || rl >= sizeof right) return false;
        memcpy(left, tok, ll); left[ll] = 0; memcpy(right, colon + 1, rl + 1);
        e->kind = K_GROUP_ID;
        if (IsNumber(left)) e->group = atoi(left);
        else if (IsName(left) && strlen(left) < sizeof e->groupName) { for (size_t i = 0; left[i]; ++i) e->groupName[i] = Low(left[i]); }
        else return false;
        if (strcmp(right, "*") == 0) e->id = -1;
        else if (IsNumber(right)) e->id = atoi(right);
        else return false;
        return true;
    }
    if (IsHex(tok)) { e->kind = K_HASH; e->hash = (uint32_t)strtoul(tok, 0, 16); return e->hash != 0; }
    if (IsNumber(tok)) { e->kind = K_ID; e->id = atoi(tok); return e->id >= 0; }
    if (IsName(tok)) { e->kind = K_NAME; e->hash = UpperKey(tok); return true; }
    return false;
}

// one INI line ("Anim=JUMP_LAUNCH, 50", "FLY_loop", "; comment", "Enabled=1") -> slots added to `out`; *bad counts tokens that were not understood.
inline int ParseLine(const char* in, std::vector<Entry>& out, int* bad = 0) {
    char line[512]; size_t n = strlen(in); if (n >= sizeof line) n = sizeof line - 1; memcpy(line, in, n); line[n] = 0;
    char* sc = strchr(line, ';'); if (sc) *sc = 0;                                      // trailing / whole-line comment
    char* s = line; while (*s == ' ' || *s == '\t' || *s == '\r') ++s;
    if (!*s || *s == '#') return 0;
    char* val = s;
    char* eq = strchr(s, '=');
    if (eq) {
        *eq = 0;
        if (!(Low(s[0]) == 'a' && Low(s[1]) == 'n' && Low(s[2]) == 'i' && Low(s[3]) == 'm')) return 0;   // a setting (Enabled, MinBlend ...), not a slot
        val = eq + 1;
    }
    int added = 0;
    char* t = val;
    while (*t) {                                                                         // tokens separated by commas / blanks
        while (*t == ',' || *t == ' ' || *t == '\t' || *t == '\r') ++t;
        if (!*t) break;
        char* te = t; while (*te && *te != ',' && *te != ' ' && *te != '\t' && *te != '\r') ++te;
        char save = *te; *te = 0;
        Entry e;
        if (ParseToken(t, &e)) { out.push_back(e); ++added; } else if (bad) ++*bad;
        *te = save; t = te;
    }
    return added;
}
// a whole [AnimDisable] section as GetPrivateProfileSection returns it: lines separated by '\0', ended by a double '\0'. Any number of slots.
inline int ParseSection(const char* buf, std::vector<Entry>& out, int* bad = 0) {
    int added = 0;
    for (const char* p = buf; *p; p += strlen(p) + 1) added += ParseLine(p, out, bad);
    return added;
}
// plain text with '\n' line breaks (tests, tools)
inline int ParseText(const char* text, std::vector<Entry>& out, int* bad = 0) {
    int added = 0; const char* p = text;
    while (*p) {
        const char* q = p; while (*q && *q != '\n') ++q;
        std::vector<char> l(p, q); l.push_back(0);
        added += ParseLine(l.data(), out, bad);
        p = *q ? q + 1 : q;
    }
    return added;
}

inline bool Matches(const Entry& e, const Assoc& a) {
    switch (e.kind) {
        case K_NAME: case K_HASH: return a.hash != 0 && a.hash == e.hash;
        case K_ID:   return a.id == e.id;
        case K_GROUP_ID: {
            bool g = false;
            if (e.group >= 0) g = (a.group == e.group);
            else g = a.groupName && EqNoCase(a.groupName, e.groupName);
            return g && (e.id < 0 || a.id == e.id);
        }
    }
    return false;
}

struct Config {
    int   enabled       = 1;
    float minBlend      = 0.10f;   // an animation counts as playing above this blend amount (the game fades clips in / out)
    float releaseDelay  = 0.0f;    // s the lean / WASD stay off after the last listed animation ended (0 = back at once)
    float fadeTime      = 0.10f;   // s to fade the lean out / in (0 = instant)
    int   keepMouseTilt = 0;       // 1: only the movement lean + WASD steering are off, the mouse-driven yaw of hips / torso / head stays
};

class Blocker {
public:
    Config cfg;
    std::vector<Entry> entries;
    bool  active = false;          // a listed animation is playing (or ReleaseDelay has not run out)
    float weight = 0.0f;           // 0..1 fade of the block (1 = fully blocked)
    int   lastEntry = -1;          // slot that matched this tick (-1 none)
    int   lastGroup = -1, lastId = -1; uint32_t lastHash = 0;
    int   firstHit = -1;           // set once when a slot matches for the first time (the caller logs it, then calls ClearFirstHit)
    bool  edge = false;            // active changed this tick

    int Load(const char* sectionBuf, int* bad = 0) { entries.clear(); return ParseSection(sectionBuf, entries, bad); }   // GetPrivateProfileSection buffer

    void Update(const Assoc* list, int n, float dt) {
        lastEntry = -1;
        bool raw = false;
        if (cfg.enabled && !entries.empty()) {
            for (int i = 0; i < n && !raw; ++i) {
                const Assoc& a = list[i];
                if (!a.playing || !(a.blend > cfg.minBlend)) continue;
                for (size_t k = 0; k < entries.size(); ++k) {
                    if (Matches(entries[k], a)) {
                        raw = true; lastEntry = (int)k; lastGroup = a.group; lastId = a.id; lastHash = a.hash;
                        if (entries[k].hits++ == 0) firstHit = (int)k;
                        break;
                    }
                }
            }
        }
        if (raw) hold = cfg.releaseDelay;
        else if (hold > 0.0f) hold -= dt;
        bool act = raw || hold > 0.0f;
        edge = (act != active);
        active = act;
        float target = active ? 1.0f : 0.0f;
        if (cfg.fadeTime <= 0.001f) weight = target;
        else {
            float step = dt / cfg.fadeTime;
            if (weight < target) { weight += step; if (weight > target) weight = target; }
            else if (weight > target) { weight -= step; if (weight < target) weight = target; }
        }
    }
    void ClearFirstHit() { firstHit = -1; }
    void Reset() { active = false; weight = 0.0f; hold = 0.0f; lastEntry = -1; edge = false; }
private:
    float hold = 0.0f;
};

}   // namespace mmab

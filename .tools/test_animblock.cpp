// tools/test_animblock.cpp -- offline tests of mm_animblock.h.   g++ -std=c++17 -I.. tools/test_animblock.cpp -o test_animblock && ./test_animblock
#include <string>
#include "../mm_animblock.h"
using namespace mmab;
static int fails = 0, passes = 0;
#define CHECK(c, ...) do { if (c) ++passes; else { ++fails; printf("  FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)
static Assoc A(int g, int id, const char* name, float blend = 1.0f, const char* gn = "default", bool playing = true) { Assoc a; a.group = g; a.id = id; a.hash = name ? UpperKey(name) : 0; a.blend = blend; a.playing = playing; a.groupName = gn; return a; }

int main() {
    printf("[hash]\n");
    CHECK(UpperKey("123456789") == ~0xCBF43926u, "CRC-32 of 123456789 without the final inversion: %08X", UpperKey("123456789"));
    CHECK(UpperKey("jump_launch") == UpperKey("JUMP_LAUNCH") && UpperKey("Walk_Player") == UpperKey("WALK_PLAYER"), "case does not matter");
    CHECK(UpperKey("A") != UpperKey("B"), "differs");

    printf("[parsing]\n");
    std::vector<Entry> v; int bad = 0;
    int n = ParseText("; comment\nEnabled=1\nMinBlend=0.1\nAnim=JUMP_LAUNCH\nAnim=50, 0:51 ,jetpack:*\nAnim7 = 0x2F1C3A5B\nFLY_loop\n  anim = fall_fall   ; trailing comment\nAnim=70:*,default:12\nAnim=??bad\nAnim=:3\nAnim=4:x\n", v, &bad);
    CHECK(n == 9 && (int)v.size() == 9, "9 slots: %d", n);
    CHECK(bad == 3, "3 tokens not understood: %d", bad);
    CHECK(v[0].kind == K_NAME && v[1].kind == K_ID && v[1].id == 50 && v[2].kind == K_GROUP_ID && v[2].group == 0 && v[2].id == 51, "kinds");
    CHECK(v[3].kind == K_GROUP_ID && v[3].group == -1 && strcmp(v[3].groupName, "jetpack") == 0 && v[3].id == -1, "group by name + any id");
    CHECK(v[4].kind == K_HASH && v[4].hash == 0x2F1C3A5Bu, "hash");
    CHECK(v[5].kind == K_NAME && strcmp(v[5].text, "FLY_loop") == 0, "bare line");
    CHECK(v[6].kind == K_NAME && v[6].hash == UpperKey("FALL_FALL"), "case-insensitive key, trailing comment");
    CHECK(v[7].kind == K_GROUP_ID && v[7].group == 70 && v[7].id == -1, "70:*");
    // NUL separated buffer as GetPrivateProfileSection returns it
    { const char buf[] = "Enabled=1\0Anim=A_ONE\0Anim=22\0Anim=B_TWO,33\0"; std::vector<Entry> w; int nn = ParseSection(buf, w);
      CHECK(nn == 4, "NUL separated section: %d", nn); }
    // unlimited
    { std::string txt; for (int i = 0; i < 5000; ++i) { char b[48]; snprintf(b, sizeof b, "Anim=ANIM_%d\n", i); txt += b; }
      std::vector<Entry> w; int nn = ParseText(txt.c_str(), w); CHECK(nn == 5000 && w.size() == 5000, "5000 slots: %d", nn); }

    printf("[matching]\n");
    Blocker b; b.cfg.fadeTime = 0.1f; b.Load("Anim=JUMP_LAUNCH\0Anim=777\0Anim=2:*\0Anim=muscular:9\0Anim=0x1234ABCD\0\0", &bad);
    // the C string above stops at the first NUL: use the text parser for the multi line form
    b.entries.clear(); ParseText("Anim=JUMP_LAUNCH\nAnim=777\nAnim=2:*\nAnim=muscular:9\nAnim=0x1234ABCD\nAnim=jetpack:*\n", b.entries);
    const float dt = 0.016f;
    Assoc none[2] = { A(56, 0, "WALK_PLAYER", 1.0f, "muscular"), A(0, 55, "IDLE_STANCE", 1.0f) };
    b.Update(none, 2, dt); CHECK(!b.active && b.weight == 0.0f, "locomotion does not block");
    Assoc byName[2] = { A(56, 0, "WALK_PLAYER", 1.0f, "muscular"), A(0, 50, "jump_launch") };
    b.Update(byName, 2, dt); CHECK(b.active && b.lastEntry == 0 && b.firstHit == 0, "by name");
    CHECK(b.weight > 0.0f && b.weight < 1.0f, "fades in (%f)", b.weight);
    for (int i = 0; i < 20; ++i) b.Update(byName, 2, dt); CHECK(b.weight == 1.0f, "fully blocked");
    Assoc quiet[1] = { A(56, 0, "WALK_PLAYER", 1.0f, "muscular") };
    b.Update(quiet, 1, dt); CHECK(!b.active && b.edge, "released as soon as the animation is gone");
    for (int i = 0; i < 20; ++i) b.Update(quiet, 1, dt); CHECK(b.weight == 0.0f, "back to normal");
    Assoc byId[1] = { A(5, 777, "X") }; b.Update(byId, 1, dt); CHECK(b.active && b.lastEntry == 1, "by id, any group");
    Assoc byGroup[1] = { A(2, 3, "Y") }; b.Update(byGroup, 1, dt); CHECK(b.active && b.lastEntry == 2, "whole group");
    Assoc byGroupName[1] = { A(56, 9, "Z", 1.0f, "Muscular") }; b.Update(byGroupName, 1, dt); CHECK(b.active && b.lastEntry == 3, "group by name + id");
    Assoc wrongGroup[1] = { A(56, 8, "Z", 1.0f, "muscular") }; b.Update(wrongGroup, 1, dt); CHECK(!b.active, "right group, other id");
    Assoc byHash[1]; byHash[0] = A(1, 1, 0); byHash[0].hash = 0x1234ABCDu; b.Update(byHash, 1, dt); CHECK(b.active && b.lastEntry == 4, "by raw hash");
    Assoc nameless[1] = { A(1, 1, 0) }; b.Update(nameless, 1, dt); CHECK(!b.active, "an animation whose name hash is unknown never matches a name slot");
    Assoc fading[1] = { A(0, 50, "JUMP_LAUNCH", 0.05f) }; b.Update(fading, 1, dt); CHECK(!b.active, "below MinBlend (fading out) is not playing");
    Assoc stopped[1] = { A(0, 50, "JUMP_LAUNCH", 1.0f, "default", false) }; b.Update(stopped, 1, dt); CHECK(!b.active, "not playing");
    // midair: nothing in the matcher knows about the ground, the same slots apply
    Assoc air[3] = { A(0, 55, "IDLE_STANCE"), A(0, 50, "JUMP_GLIDE"), A(70, 1, "JETPACK_IDLE", 1.0f, "jetpack") };
    b.Update(air, 3, dt); CHECK(b.active && b.lastEntry == 5, "jetpack group slot also matches in the air");

    printf("[release delay / fade / disabled]\n");
    { Blocker c; c.cfg.fadeTime = 0.0f; c.cfg.releaseDelay = 0.3f; ParseText("Anim=FOO\n", c.entries);
      Assoc on[1] = { A(0, 1, "FOO") }, off[1] = { A(0, 2, "BAR") };
      c.Update(on, 1, dt); CHECK(c.active && c.weight == 1.0f, "instant when FadeTime=0");
      float t = 0; while (t < 0.25f) { c.Update(off, 1, dt); t += dt; } CHECK(c.active, "held during ReleaseDelay");
      while (t < 0.40f) { c.Update(off, 1, dt); t += dt; } CHECK(!c.active && c.weight == 0.0f, "released after ReleaseDelay");
      c.cfg.enabled = 0; c.Update(on, 1, dt); CHECK(!c.active, "Enabled=0"); }
    { Blocker c; c.cfg.enabled = 1; Assoc on[1] = { A(0, 1, "FOO") }; c.Update(on, 1, dt); CHECK(!c.active, "empty list blocks nothing"); }

    printf("\n%d checks passed, %d failed\n", passes, fails);
    return fails ? 1 : 0;
}

// =============================================================================
//  Tsunami.asi  -  GTA San Andreas 1.0 US (x86) tsunami disaster plugin
//  Built on DK22Pac Plugin-SDK.  UNTESTED: written against the SDK headers,
//  never compiled or run by its author.  See README.md for honest limits.
//
//  Unit notes used throughout:
//    * World units are metres.  Z=0 is sea level.
//    * CPhysical::m_vecMoveSpeed is "metres per game step"; 1 step = 1/50 s,
//      so  m/s = speed * 50  and  dv(units) = a(m/s^2) * dt(s) / 50.
//    * SA's effective gravity is 0.008 units/step^2 = 20 m/s^2 (kGravity).
// =============================================================================
#include <plugin.h>
#include <CWorld.h>
#include <CPools.h>
#include <CTimer.h>
#include <CWeather.h>
#include <CCamera.h>
#include <CMessages.h>
#include <CVehicle.h>
#include <CHeli.h>
#include <CPed.h>
#include <CObject.h>
#include <CObjectInfo.h>
#include <CStreaming.h>
#include <CCarCtrl.h>
#include <CPopulation.h>
#include <CAnimManager.h>
#include <CColModel.h>
#include <CTaskManager.h>
#include <CPedIntelligence.h>
#include <CTaskSimpleStandStill.h>
#include <CTaskComplexLeaveCar.h>
#include <CAutoPilot.h>
#include <CPlayerPed.h>
#include "eCarMission.h"
#include "eAnimations.h"

#include <mmsystem.h>
#include <vector>
#include <unordered_map>
#include <string>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <cstring>

#ifdef min
#undef min
#endif
#ifdef max
#undef max
#endif

#pragma comment(lib, "winmm.lib")

using namespace plugin;

// ----------------------------------------------------------------------------
// small math helpers
// ----------------------------------------------------------------------------
static const float kPI = 3.14159265f;
static const float kGravity = 20.0f;      // SA effective gravity in m/s^2
static const float kWaterDensity = 1000.0f;
static float frand(float a, float b) { return a + (b - a) * (float(rand()) / float(RAND_MAX)); }
static float clampf(float v, float a, float b) { return v < a ? a : (v > b ? b : v); }
static float lerpf(float a, float b, float t) { return a + (b - a) * t; }
static float smooth01(float t) { t = clampf(t, 0.0f, 1.0f); return t * t * (3.0f - 2.0f * t); }
static float approachf(float cur, float tgt, float rate, float dt) {
    float d = tgt - cur, m = rate * dt;
    if (d > m) return cur + m;
    if (d < -m) return cur - m;
    return tgt;
}

// ----------------------------------------------------------------------------
// Tiny log file (Tsunami.log in the game folder) to find where a crash happens
// ----------------------------------------------------------------------------
static void Log(const char* msg) {
    FILE* f = nullptr;
    if (fopen_s(&f, "Tsunami.log", "a") == 0 && f) { fprintf(f, "%s\n", msg); fclose(f); }
}

// ----------------------------------------------------------------------------
// Configuration (Tsunami.ini)
// ----------------------------------------------------------------------------
struct Config {
    // General
    bool ModEnabled = true, DebugMode = false, RandomTsunami = true, AutomaticActivation = false;
    float ActivationDelay = 180.0f, MinimumEventInterval = 600.0f, MaximumEventInterval = 1500.0f;
    std::string TsunamiMode = "RandomSeverity";   // Manual, Random, RandomSeverity, Extreme
    // Wave
    float WaveHeight = 60, WaveWidth = 1800, WaveSpeed = 55, WaveIntensity = 1.0f, WaveDirection = -1;
    bool MultipleWaves = true;
    float ExtremeTsunamiChance = 0.20f, MinimumWaveHeight = 8, MaximumWaveHeight = 140;
    int MaximumWaves = 3;
    float WaveGapSeconds = 40;
    // Flooding
    bool FloodEnabled = true, PersistentFlooding = true, FloodRecessionEnabled = true;
    float FloodSpeed = 1.5f, MaximumFloodLevel = 30, FloodRetentionTime = 150;
    float MinimumFloodDuration = 60, MaximumFloodDuration = 600, WaterRecessionSpeed = 0.12f;
    // Physics
    bool VehicleInteraction = true, PedestrianInteraction = true, ObjectInteraction = true;
    bool BuoyancyEnabled = true, FloatingDebris = true;
    float CurrentStrength = 14;
    int MaximumTrackedEntities = 400;
    float TrackingRadius = 700;
    // AI
    bool PedestrianPanic = true, PedestrianSpeech = true, PedestrianAnimations = true;
    bool VehicleEscapeAI = true, RescueAI = true;
    int SpeechContextScream = 0, SpeechContextHelp = 0, SpeechContextShout = 0;
    // Audio
    bool WarningSirens = true, EmergencyAnnouncements = true, PedestrianScreams = true;
    bool WindAudio = true, StormAudio = true, HelicopterAudio = true;
    float AudioVolume = 0.7f, WarningInterval = 12.0f;
    // Atmosphere
    bool WindEnabled = true, WindGusts = true, CJClothingWindEffects = true;
    bool PedestrianClothingWindEffects = true, TreeWindEffects = true, CloudEffects = true;
    bool DynamicSky = true, StormEffects = true, RainEffects = true, LightningEffects = true;
    float WindSpeed = 0.35f, WindDirection = -1, MaximumWindIntensity = 1.0f;
    // News and rescue
    bool NewsHelicopters = true, RescueVehicles = true, RescuePersonnel = true, HelicopterRescue = false;
    int MaximumNewsHelicopters = 2, MaximumRescueVehicles = 3;
    // Aftermath
    bool PersistentAftermath = true, PersistentDebris = true, PersistentDamagedVehicles = true;
    bool PersistentBodies = true, AutomaticWaterRecession = true, AutomaticCleanup = false, FullResetEnabled = true;
    int MaximumAftermathVehicles = 40;
    // Controls
    int StartKey = VK_F10, StopKey = VK_F11, ResetKey = VK_F12;
} G;

static int ParseKey(const char* s, int def) {
    if (!s || !s[0]) return def;
    if ((s[0] == 'F' || s[0] == 'f') && s[1] >= '0' && s[1] <= '9') {
        int n = atoi(s + 1);
        if (n >= 1 && n <= 24) return VK_F1 + n - 1;
    }
    if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) return (int)strtol(s, nullptr, 16);
    if (!s[1]) return toupper((unsigned char)s[0]);
    return def;
}

static void LoadConfig() {
    char path[MAX_PATH] = {0};
    HMODULE hm = nullptr;
    if (GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                           (LPCSTR)&LoadConfig, &hm)) {
        GetModuleFileNameA(hm, path, MAX_PATH);
        char* slash = strrchr(path, '\\');
        if (slash) *(slash + 1) = 0;
    }
    std::string base = path;
    std::string candidates[3] = { base + "Tsunami.ini", base + "scripts\\Tsunami.ini", "Tsunami.ini" };
    std::string ini = candidates[0];
    for (auto& c : candidates) { if (GetFileAttributesA(c.c_str()) != INVALID_FILE_ATTRIBUTES) { ini = c; break; } }

    auto S = [&](const char* sec, const char* key, const char* def) {
        char b[128]; GetPrivateProfileStringA(sec, key, def, b, 128, ini.c_str()); return std::string(b); };
    auto F = [&](const char* sec, const char* key, float def) { char d[32]; sprintf_s(d, "%g", def); return (float)atof(S(sec, key, d).c_str()); };
    auto I = [&](const char* sec, const char* key, int def) { return (int)GetPrivateProfileIntA(sec, key, def, ini.c_str()); };
    auto B = [&](const char* sec, const char* key, bool def) { return GetPrivateProfileIntA(sec, key, def ? 1 : 0, ini.c_str()) != 0; };

    G.ModEnabled = B("General", "ModEnabled", G.ModEnabled);
    G.DebugMode = B("General", "DebugMode", G.DebugMode);
    G.RandomTsunami = B("General", "RandomTsunami", G.RandomTsunami);
    G.AutomaticActivation = B("General", "AutomaticActivation", G.AutomaticActivation);
    G.ActivationDelay = F("General", "ActivationDelay", G.ActivationDelay);
    G.MinimumEventInterval = F("General", "MinimumEventInterval", G.MinimumEventInterval);
    G.MaximumEventInterval = F("General", "MaximumEventInterval", G.MaximumEventInterval);
    G.TsunamiMode = S("General", "TsunamiMode", G.TsunamiMode.c_str());

    G.WaveHeight = F("Wave", "WaveHeight", G.WaveHeight);
    G.WaveWidth = F("Wave", "WaveWidth", G.WaveWidth);
    G.WaveSpeed = F("Wave", "WaveSpeed", G.WaveSpeed);
    G.WaveIntensity = F("Wave", "WaveIntensity", G.WaveIntensity);
    G.WaveDirection = F("Wave", "WaveDirection", G.WaveDirection);
    G.MultipleWaves = B("Wave", "MultipleWaves", G.MultipleWaves);
    G.MaximumWaves = I("Wave", "MaximumWaves", G.MaximumWaves);
    G.WaveGapSeconds = F("Wave", "WaveGapSeconds", G.WaveGapSeconds);
    G.ExtremeTsunamiChance = F("Wave", "ExtremeTsunamiChance", G.ExtremeTsunamiChance);
    G.MinimumWaveHeight = F("Wave", "MinimumWaveHeight", G.MinimumWaveHeight);
    G.MaximumWaveHeight = F("Wave", "MaximumWaveHeight", G.MaximumWaveHeight);

    G.FloodEnabled = B("Flooding", "FloodEnabled", G.FloodEnabled);
    G.FloodSpeed = F("Flooding", "FloodSpeed", G.FloodSpeed);
    G.MaximumFloodLevel = F("Flooding", "MaximumFloodLevel", G.MaximumFloodLevel);
    G.FloodRetentionTime = F("Flooding", "FloodRetentionTime", G.FloodRetentionTime);
    G.MinimumFloodDuration = F("Flooding", "MinimumFloodDuration", G.MinimumFloodDuration);
    G.MaximumFloodDuration = F("Flooding", "MaximumFloodDuration", G.MaximumFloodDuration);
    G.WaterRecessionSpeed = F("Flooding", "WaterRecessionSpeed", G.WaterRecessionSpeed);
    G.PersistentFlooding = B("Flooding", "PersistentFlooding", G.PersistentFlooding);
    G.FloodRecessionEnabled = B("Flooding", "FloodRecessionEnabled", G.FloodRecessionEnabled);

    G.VehicleInteraction = B("Physics", "VehicleInteraction", G.VehicleInteraction);
    G.PedestrianInteraction = B("Physics", "PedestrianInteraction", G.PedestrianInteraction);
    G.ObjectInteraction = B("Physics", "ObjectInteraction", G.ObjectInteraction);
    G.BuoyancyEnabled = B("Physics", "BuoyancyEnabled", G.BuoyancyEnabled);
    G.CurrentStrength = F("Physics", "CurrentStrength", G.CurrentStrength);
    G.FloatingDebris = B("Physics", "FloatingDebris", G.FloatingDebris);
    G.MaximumTrackedEntities = I("Physics", "MaximumTrackedEntities", G.MaximumTrackedEntities);
    G.TrackingRadius = F("Physics", "TrackingRadius", G.TrackingRadius);

    G.PedestrianPanic = B("AI", "PedestrianPanic", G.PedestrianPanic);
    G.PedestrianSpeech = B("AI", "PedestrianSpeech", G.PedestrianSpeech);
    G.PedestrianAnimations = B("AI", "PedestrianAnimations", G.PedestrianAnimations);
    G.VehicleEscapeAI = B("AI", "VehicleEscapeAI", G.VehicleEscapeAI);
    G.RescueAI = B("AI", "RescueAI", G.RescueAI);
    G.SpeechContextScream = I("AI", "SpeechContextScream", G.SpeechContextScream);
    G.SpeechContextHelp = I("AI", "SpeechContextHelp", G.SpeechContextHelp);
    G.SpeechContextShout = I("AI", "SpeechContextShout", G.SpeechContextShout);

    G.WarningSirens = B("Audio", "WarningSirens", G.WarningSirens);
    G.EmergencyAnnouncements = B("Audio", "EmergencyAnnouncements", G.EmergencyAnnouncements);
    G.PedestrianScreams = B("Audio", "PedestrianScreams", G.PedestrianScreams);
    G.WindAudio = B("Audio", "WindAudio", G.WindAudio);
    G.StormAudio = B("Audio", "StormAudio", G.StormAudio);
    G.HelicopterAudio = B("Audio", "HelicopterAudio", G.HelicopterAudio);
    G.AudioVolume = F("Audio", "AudioVolume", G.AudioVolume);
    G.WarningInterval = F("Audio", "WarningInterval", G.WarningInterval);

    G.WindEnabled = B("Atmosphere", "WindEnabled", G.WindEnabled);
    G.WindSpeed = F("Atmosphere", "WindSpeed", G.WindSpeed);
    G.WindDirection = F("Atmosphere", "WindDirection", G.WindDirection);
    G.WindGusts = B("Atmosphere", "WindGusts", G.WindGusts);
    G.MaximumWindIntensity = F("Atmosphere", "MaximumWindIntensity", G.MaximumWindIntensity);
    G.CJClothingWindEffects = B("Atmosphere", "CJClothingWindEffects", G.CJClothingWindEffects);
    G.PedestrianClothingWindEffects = B("Atmosphere", "PedestrianClothingWindEffects", G.PedestrianClothingWindEffects);
    G.TreeWindEffects = B("Atmosphere", "TreeWindEffects", G.TreeWindEffects);
    G.CloudEffects = B("Atmosphere", "CloudEffects", G.CloudEffects);
    G.DynamicSky = B("Atmosphere", "DynamicSky", G.DynamicSky);
    G.StormEffects = B("Atmosphere", "StormEffects", G.StormEffects);
    G.RainEffects = B("Atmosphere", "RainEffects", G.RainEffects);
    G.LightningEffects = B("Atmosphere", "LightningEffects", G.LightningEffects);

    G.NewsHelicopters = B("NewsAndRescue", "NewsHelicopters", G.NewsHelicopters);
    G.MaximumNewsHelicopters = I("NewsAndRescue", "MaximumNewsHelicopters", G.MaximumNewsHelicopters);
    G.RescueVehicles = B("NewsAndRescue", "RescueVehicles", G.RescueVehicles);
    G.MaximumRescueVehicles = I("NewsAndRescue", "MaximumRescueVehicles", G.MaximumRescueVehicles);
    G.RescuePersonnel = B("NewsAndRescue", "RescuePersonnel", G.RescuePersonnel);
    G.HelicopterRescue = B("NewsAndRescue", "HelicopterRescue", G.HelicopterRescue);

    G.PersistentAftermath = B("Aftermath", "PersistentAftermath", G.PersistentAftermath);
    G.PersistentDebris = B("Aftermath", "PersistentDebris", G.PersistentDebris);
    G.PersistentDamagedVehicles = B("Aftermath", "PersistentDamagedVehicles", G.PersistentDamagedVehicles);
    G.PersistentBodies = B("Aftermath", "PersistentBodies", G.PersistentBodies);
    G.AutomaticWaterRecession = B("Aftermath", "AutomaticWaterRecession", G.AutomaticWaterRecession);
    G.AutomaticCleanup = B("Aftermath", "AutomaticCleanup", G.AutomaticCleanup);
    G.FullResetEnabled = B("Aftermath", "FullResetEnabled", G.FullResetEnabled);
    G.MaximumAftermathVehicles = I("Aftermath", "MaximumAftermathVehicles", G.MaximumAftermathVehicles);

    G.StartKey = ParseKey(S("Controls", "StartKey", "F10").c_str(), VK_F10);
    G.StopKey = ParseKey(S("Controls", "StopKey", "F11").c_str(), VK_F11);
    G.ResetKey = ParseKey(S("Controls", "ResetKey", "F12").c_str(), VK_F12);

    G.AudioVolume = clampf(G.AudioVolume, 0.0f, 1.0f);
    G.MaximumTrackedEntities = std::max(20, std::min(G.MaximumTrackedEntities, 1500));
    G.MaximumWaves = std::max(1, std::min(G.MaximumWaves, 4));
    G.MaximumNewsHelicopters = std::max(0, std::min(G.MaximumNewsHelicopters, 4));
    G.MaximumRescueVehicles = std::max(0, std::min(G.MaximumRescueVehicles, 6));
}

// ----------------------------------------------------------------------------
// Audio: procedurally generated sounds played through winmm waveOut channels.
// No external sound files are needed.
// ----------------------------------------------------------------------------
enum { CH_SIREN, CH_WIND, CH_RAIN, CH_RUMBLE, CH_BOOM, CH_COUNT };
enum { SND_SIREN, SND_WIND_LOW, SND_WIND_HIGH, SND_RAIN, SND_RUMBLE, SND_THUNDER, SND_BOOM, SND_COUNT };

struct Channel {
    HWAVEOUT h = nullptr;
    WAVEHDR hdr;
    bool prepared = false, loop = false;
    const std::vector<short>* cur = nullptr;
    int curId = -1;

    bool Open() {
        WAVEFORMATEX wf; ZeroMemory(&wf, sizeof wf);
        wf.wFormatTag = WAVE_FORMAT_PCM; wf.nChannels = 1; wf.nSamplesPerSec = 22050;
        wf.wBitsPerSample = 16; wf.nBlockAlign = 2; wf.nAvgBytesPerSec = 22050 * 2;
        return waveOutOpen(&h, WAVE_MAPPER, &wf, 0, 0, CALLBACK_NULL) == MMSYSERR_NOERROR;
    }
    void Queue() {
        ZeroMemory(&hdr, sizeof hdr);
        hdr.lpData = (LPSTR)cur->data();
        hdr.dwBufferLength = (DWORD)(cur->size() * sizeof(short));
        if (waveOutPrepareHeader(h, &hdr, sizeof hdr) == MMSYSERR_NOERROR) {
            prepared = true;
            waveOutWrite(h, &hdr, sizeof hdr);
        }
    }
    void Stop() {
        if (!h) return;
        waveOutReset(h);
        if (prepared) { waveOutUnprepareHeader(h, &hdr, sizeof hdr); prepared = false; }
        loop = false; cur = nullptr; curId = -1;
    }
    void Play(const std::vector<short>* b, int id, bool lp) {
        if (!h || !b || b->empty()) return;
        Stop();
        cur = b; curId = id; loop = lp;
        Queue();
    }
    bool Busy() const { return prepared && !(hdr.dwFlags & WHDR_DONE); }
    void Update() {
        if (cur && loop && prepared && (hdr.dwFlags & WHDR_DONE)) {
            waveOutUnprepareHeader(h, &hdr, sizeof hdr); prepared = false; Queue();
        }
    }
    void Close() { if (h) { Stop(); waveOutClose(h); h = nullptr; } }
};

struct AudioSystem {
    Channel ch[CH_COUNT];
    std::vector<short> snd[SND_COUNT];
    bool ready = false;
    unsigned rng = 12345u;

    float Noise() { rng = rng * 1664525u + 1013904223u; return ((rng >> 8) & 0xFFFF) / 32768.0f - 1.0f; }

    void Build() {
        const int sr = 22050;
        const float vol = G.AudioVolume;
        auto toS = [&](float v) { return (short)(clampf(v, -1.0f, 1.0f) * 30000.0f * vol); };
        // siren: triangular sweep 600..1200 Hz, 3 seconds
        { int n = sr * 3; snd[SND_SIREN].resize(n); float ph = 0;
          for (int i = 0; i < n; i++) { float t = i / (float)sr; float k = fabsf(fmodf(t / 1.5f, 2.0f) - 1.0f);
              float f = 600.0f + 600.0f * k; ph += 2 * kPI * f / sr; snd[SND_SIREN][i] = toS(0.55f * sinf(ph) + 0.15f * sinf(2 * ph)); } }
        // wind (low / high), 6 s loops of low-passed noise with slow modulation
        for (int v = 0; v < 2; v++) { int n = sr * 6; auto& b = snd[v == 0 ? SND_WIND_LOW : SND_WIND_HIGH]; b.resize(n);
          float y = 0, a = v == 0 ? 0.035f : 0.07f, amp = v == 0 ? 0.55f : 0.95f;
          for (int i = 0; i < n; i++) { y += a * (Noise() - y); float t = i / (float)sr;
              float m = 0.65f + 0.35f * sinf(2 * kPI * t / 6.0f * 2.0f); float edge = std::min(1.0f, std::min(i, n - i) / 800.0f);
              b[i] = toS(y * 5.0f * amp * m * edge); } }
        // rain: brighter noise, 4 s loop
        { int n = sr * 4; snd[SND_RAIN].resize(n); float y = 0;
          for (int i = 0; i < n; i++) { float x = Noise(); y += 0.35f * (x - y); float edge = std::min(1.0f, std::min(i, n - i) / 800.0f);
              snd[SND_RAIN][i] = toS((x - y) * 0.55f * edge); } }
        // rumble: low rolling roar, 4 s loop
        { int n = sr * 4; snd[SND_RUMBLE].resize(n); float y = 0;
          for (int i = 0; i < n; i++) { y += 0.012f * (Noise() - y); float t = i / (float)sr; float edge = std::min(1.0f, std::min(i, n - i) / 800.0f);
              snd[SND_RUMBLE][i] = toS((y * 9.0f + 0.25f * sinf(2 * kPI * 38.0f * t)) * 0.7f * edge); } }
        // thunder: crack + decaying roll, 4 s
        { int n = sr * 4; snd[SND_THUNDER].resize(n); float y = 0;
          for (int i = 0; i < n; i++) { float t = i / (float)sr; y += 0.03f * (Noise() - y);
              float env = expf(-t * 0.9f) * smooth01(t / 0.03f); float crack = expf(-t * 25.0f) * Noise();
              snd[SND_THUNDER][i] = toS((y * 6.0f * env + crack * 0.6f)); } }
        // boom: wave impact, 3 s
        { int n = sr * 3; snd[SND_BOOM].resize(n); float y = 0;
          for (int i = 0; i < n; i++) { float t = i / (float)sr; y += 0.02f * (Noise() - y);
              float env = expf(-t * 1.4f) * smooth01(t / 0.02f);
              snd[SND_BOOM][i] = toS((y * 8.0f + 0.5f * sinf(2 * kPI * 45.0f * t)) * env); } }
    }
    void Init() {
        Build();
        int opened = 0;
        for (int i = 0; i < CH_COUNT; i++) if (ch[i].Open()) opened++;
        ready = opened > 0;
    }
    void Play(int c, int s, bool loop) { if (ready) ch[c].Play(&snd[s], s, loop); }
    void StopCh(int c) { if (ready) ch[c].Stop(); }
    bool Playing(int c, int s) const { return ready && ch[c].curId == s && ch[c].cur; }
    void Update() { if (ready) for (auto& c : ch) c.Update(); }
    void StopAll() { if (ready) for (auto& c : ch) c.Stop(); }
    void Shutdown() { for (auto& c : ch) c.Close(); ready = false; }
} Aud;

// ----------------------------------------------------------------------------
// Event model
// ----------------------------------------------------------------------------
enum Phase { PH_IDLE, PH_WARNING, PH_APPROACH, PH_FLOOD, PH_RECEDE, PH_CLEARING };
static const char* kSevName[4] = { "SMALL", "MEDIUM", "LARGE", "EXTREME" };

struct Wave { bool spawned = false, active = false, impacted = false; float front = 0, crest = 40, speed = 50, spawnAt = 0; };

struct Event {
    Phase phase = PH_IDLE;
    int sev = 0;
    float tPhase = 0, tEvent = 0;
    float height = 40, width = 1500, speed = 50, intensity = 1, dirAngle = 0, floodMax = 10, current = 10, storm = 0.8f;
    int nWaves = 1; float gap = 40;
    float ox = 0, oy = 0, dx = 1, dy = 0, px = 0, py = 1, lat0 = 0, startDist = 2000;
    Wave w[4];
    float floodH = 0, floodTarget = 0, floodFront = -1.0e9f, hold = 0, holdDur = 0;
    float currentLevel = 0;
    bool stopped = false, warnedMsg[3] = {false, false, false};
    float warnTimer = 0;
} E;

static float g_stormLevel = 0, g_windLevel = 0, g_rainLevel = 0, g_gust = 0, g_gustTimer = 3, g_windDirAngle = 0;
static float g_lightningTimer = 8, g_flashTimer = 0, g_thunderDelay = -1;
static bool g_weatherOwned = false; static short g_baseWeather = 0;
static float g_autoTimer = 0; static bool g_autoArmed = false;
static float g_shakeTimer = 0, g_debugTimer = 0;
static bool g_keyPrev[3] = {false, false, false};

static float WaveLf(float crest) { return clampf(crest * 1.6f, 25.0f, 260.0f); }
static float WaveLb(float crest) { return std::max(150.0f, crest * 6.0f); }
static float WaveCrestNow(const Wave& w) {
    float travelled = std::max(0.0f, w.front - E.startDist);
    return std::max(w.crest * (1.0f - 0.00007f * travelled), std::max(E.floodH * 1.1f, 1.0f));
}
static void ToLocal(float x, float y, float& u, float& v) {
    float rx = x - E.ox, ry = y - E.oy;
    u = rx * E.dx + ry * E.dy;
    v = rx * E.px + ry * E.py - E.lat0;
}
// Height profile of one wave at distance s from its front (s<0 is ahead of the crest).
static float WaveProfile(float s, float crest, float plateau) {
    float Lf = WaveLf(crest), Lb = WaveLb(crest);
    if (s < -Lf) return -1000.0f;
    if (s < 0.0f) return crest * powf((s + Lf) / Lf, 2.4f);
    return plateau + (crest - plateau) * expf(-s / (0.22f * Lb));
}
// Absolute water surface height (metres above sea level) at a world position, or -1000 if dry.
static float SurfaceAt(float x, float y) {
    if (E.phase == PH_IDLE && E.floodH <= 0.01f) return -1000.0f;
    float u, v; ToLocal(x, y, u, v);
    float best = -1000.0f;
    float halfW = E.width * 0.5f;
    for (int i = 0; i < E.nWaves; i++) {
        const Wave& w = E.w[i];
        if (!w.spawned) continue;
        float av = fabsf(v) / halfW;
        if (av > 1.0f) continue;
        if (w.active) {
            float crest = WaveCrestNow(w);
            float prof = WaveProfile(w.front - u, crest, E.floodH);
            if (prof > -500.0f) {
                float taper = 1.0f - smooth01((av - 0.85f) / 0.15f);
                float h = prof > E.floodH ? E.floodH + (prof - E.floodH) * taper : prof;
                best = std::max(best, h);
            }
        }
    }
    if (E.floodH > 0.01f && u < E.floodFront && fabsf(v) < halfW * 1.05f) best = std::max(best, E.floodH);
    return best;
}

// ----------------------------------------------------------------------------
// Event generation
// ----------------------------------------------------------------------------
static void ShowMsg(const char* text, unsigned ms) { CMessages::AddMessageJumpQ(text, ms, 0); }

static void GenerateEvent(int forcedSev) {
    E = Event();
    bool manual = (G.TsunamiMode == "Manual") || !G.RandomTsunami;
    int sev = 1;
    if (G.TsunamiMode == "Extreme") sev = 3;
    else if (forcedSev >= 0) sev = forcedSev;
    else if (!manual) {
        float r = frand(0, 1);
        if (r < G.ExtremeTsunamiChance) sev = 3;
        else { r = frand(0, 1); sev = r < 0.35f ? 0 : (r < 0.70f ? 1 : 2); }
    }
    static const float hMin[4] = {8, 16, 32, 70}, hMax[4] = {16, 32, 70, 140};
    static const float wMin[4] = {400, 800, 1200, 2000}, wMax[4] = {900, 1400, 2200, 3600};
    static const float sMin[4] = {30, 40, 50, 60}, sMax[4] = {45, 55, 70, 85};
    static const float iMin[4] = {0.3f, 0.5f, 0.75f, 1.0f}, iMax[4] = {0.5f, 0.75f, 1.0f, 1.5f};
    static const float fMin[4] = {3, 6, 12, 22}, fMax[4] = {6, 12, 22, 35};
    static const float cMin[4] = {4, 8, 14, 22}, cMax[4] = {8, 14, 22, 34};
    static const int nMin[4] = {1, 1, 2, 2}, nMax[4] = {1, 2, 3, 4};
    static const float stMin[4] = {0.4f, 0.6f, 0.8f, 1.0f}, stMax[4] = {0.6f, 0.8f, 1.0f, 1.0f};
    if (manual && forcedSev < 0 && G.TsunamiMode != "Extreme") {
        E.height = G.WaveHeight; E.width = G.WaveWidth; E.speed = G.WaveSpeed; E.intensity = G.WaveIntensity;
        sev = E.height < 16 ? 0 : (E.height < 32 ? 1 : (E.height < 70 ? 2 : 3));
        E.floodMax = clampf(E.height * 0.35f, 2.0f, 40.0f); E.current = G.CurrentStrength;
        E.nWaves = G.MultipleWaves ? std::min(G.MaximumWaves, 2) : 1; E.storm = 0.4f + 0.2f * sev;
    } else {
        E.height = frand(hMin[sev], hMax[sev]); E.width = frand(wMin[sev], wMax[sev]);
        E.speed = frand(sMin[sev], sMax[sev]); E.intensity = frand(iMin[sev], iMax[sev]);
        E.floodMax = frand(fMin[sev], fMax[sev]); E.current = frand(cMin[sev], cMax[sev]) * (G.CurrentStrength / 14.0f);
        E.nWaves = nMin[sev] + rand() % (nMax[sev] - nMin[sev] + 1); E.storm = frand(stMin[sev], stMax[sev]);
        if (!G.MultipleWaves) E.nWaves = 1;
    }
    E.sev = sev;
    E.height = clampf(E.height, G.MinimumWaveHeight, G.MaximumWaveHeight);
    E.floodMax = clampf(E.floodMax, 1.0f, G.MaximumFloodLevel);
    E.nWaves = std::max(1, std::min(E.nWaves, G.MaximumWaves));
    E.gap = G.WaveGapSeconds * frand(0.8f, 1.3f);
    float ang = (G.WaveDirection >= 0.0f) ? G.WaveDirection * kPI / 180.0f : frand(0, 2 * kPI);
    E.dirAngle = ang; E.dx = cosf(ang); E.dy = sinf(ang); E.px = -E.dy; E.py = E.dx;
    CVector pl = FindPlayerCoors();
    E.startDist = std::max(1500.0f, E.speed * 45.0f);
    E.ox = pl.x - E.dx * E.startDist; E.oy = pl.y - E.dy * E.startDist;
    E.lat0 = frand(-0.12f, 0.12f) * E.width;
    for (int i = 0; i < E.nWaves; i++) {
        E.w[i].crest = E.height * (i == 0 ? 1.0f : (1.0f + frand(-0.2f, 0.35f) * i));
        E.w[i].crest = clampf(E.w[i].crest, G.MinimumWaveHeight, G.MaximumWaveHeight);
        E.w[i].speed = E.speed * frand(0.95f, 1.1f);
        E.w[i].spawnAt = i * E.gap;
    }
    static const float warnDur[4] = {15, 25, 35, 45};
    E.holdDur = clampf(G.FloodRetentionTime * frand(0.8f, 1.25f), G.MinimumFloodDuration, G.MaximumFloodDuration);
    E.phase = PH_WARNING; E.tPhase = 0; E.warnTimer = 0;
    E.floodTarget = 0;
    // reuse tPhase as countdown limit through warnDur
    E.tEvent = warnDur[sev];
}

// ----------------------------------------------------------------------------
// Entity tracking
// ----------------------------------------------------------------------------
struct Tr {
    int type = 0;                      // 0 vehicle, 1 ped, 2 object
    float sub = 0, subTime = 0, air = 0.9f;
    bool affected = false, released = false, hasOrig = false;
    unsigned hitMask = 0;
    float oPos[3] = {0, 0, 0}, oR[3] = {1, 0, 0}, oU[3] = {0, 1, 0}, oA[3] = {0, 0, 1}, oHealth = 0;
    float vol = 1, mass = 100, height = 1, bottomOff = 0;
    int seen = 0;
    // ped AI
    int reaction = -1; float nextAct = 0, noticeAt = 0, speechCd = 0;
    // vehicle AI
    float aiCd = 0; bool escaping = false, abandoned = false;
};
static std::unordered_map<CPhysical*, Tr> g_tr;
static int g_frame = 0;

struct AftermathVeh { int model; float pos[3], r[3], u[3], a[3]; float health; bool spawned; };
static std::vector<AftermathVeh> g_after;
static std::unordered_map<CVehicle*, int> g_afterLive;   // live respawned vehicle -> record index
static std::vector<CVehicle*> g_news, g_rescue;
static std::vector<CPed*> g_medics;
static float g_newsAngle = 0, g_newsTimer = 0, g_rescueTimer = 0, g_afterTimer = 0, g_newsCaptionTimer = 0;
static const unsigned char kPedMission = 2;   // CPed::m_nCreatedBy value for mission peds (not auto-removed)

static void SaveOrig(CPhysical* e, Tr& t) {
    if (t.hasOrig || !e->m_matrix) return;
    CMatrixLink* m = e->m_matrix;
    t.oPos[0] = m->pos.x; t.oPos[1] = m->pos.y; t.oPos[2] = m->pos.z;
    t.oR[0] = m->right.x; t.oR[1] = m->right.y; t.oR[2] = m->right.z;
    t.oU[0] = m->up.x; t.oU[1] = m->up.y; t.oU[2] = m->up.z;
    t.oA[0] = m->at.x; t.oA[1] = m->at.y; t.oA[2] = m->at.z;
    t.hasOrig = true;
}
static void RestoreOrig(CPhysical* e, Tr& t) {
    if (!t.hasOrig || !e->m_matrix) return;
    CWorld::Remove(e);
    CMatrixLink* m = e->m_matrix;
    m->pos = CVector(t.oPos[0], t.oPos[1], t.oPos[2]);
    m->right = CVector(t.oR[0], t.oR[1], t.oR[2]);
    m->up = CVector(t.oU[0], t.oU[1], t.oU[2]);
    m->at = CVector(t.oA[0], t.oA[1], t.oA[2]);
    e->m_vecMoveSpeed = CVector(0, 0, 0); e->m_vecTurnSpeed = CVector(0, 0, 0);
    CWorld::Add(e);
}

static bool ObjectEligible(CObject* o) {
    if (!G.ObjectInteraction || !o->m_pObjectInfo) return false;
    float m = o->m_pObjectInfo->m_fMass;
    return m > 0.0f && m < 2500.0f;
}
static void ReleaseObject(CObject* o, Tr& t) {
    if (t.released) return;
    t.released = true;
    bool wasStatic = o->bIsStatic;
    o->bIsStatic = false; o->bInfiniteMass = false; o->bDisableMoveForce = false;
    o->bDisableTurnForce = false; o->bApplyGravity = true;
    o->m_fMass = o->m_pObjectInfo->m_fMass;
    o->m_fTurnMass = o->m_pObjectInfo->m_fTurnMass;
    if (wasStatic) o->AddToMovingList();
}

static void CapSpeed(CPhysical* e, float maxUnits) {
    float s = sqrtf(e->m_vecMoveSpeed.x * e->m_vecMoveSpeed.x + e->m_vecMoveSpeed.y * e->m_vecMoveSpeed.y + e->m_vecMoveSpeed.z * e->m_vecMoveSpeed.z);
    if (s > maxUnits) { float k = maxUnits / s; e->m_vecMoveSpeed.x *= k; e->m_vecMoveSpeed.y *= k; e->m_vecMoveSpeed.z *= k; }
}

static bool Registered(CPhysical* e) { return g_tr.find(e) != g_tr.end(); }

static void Register(CPhysical* e, int type) {
    Tr t; t.type = type; t.seen = g_frame;
    float h = type == 1 ? 1.8f : (type == 0 ? 1.6f : 1.0f), vol = type == 1 ? 0.12f : 2.0f, bo = -h * 0.5f;
    CColModel* cm = e->GetColModel();
    if (cm) {
        CVector mn = cm->m_boundBox.m_vecMin, mx = cm->m_boundBox.m_vecMax;
        float sx = mx.x - mn.x, sy = mx.y - mn.y, sz = mx.z - mn.z;
        if (sz > 0.1f && sz < 400.0f) { h = sz; bo = mn.z; }
        if (sx > 0.05f && sy > 0.05f && sz > 0.05f && sx < 400.0f && sy < 400.0f) vol = sx * sy * sz;
    }
    t.height = std::max(h, 0.3f); t.bottomOff = bo; t.vol = vol;
    t.mass = e->m_fMass > 1.0f ? e->m_fMass : (type == 1 ? 70.0f : 300.0f);
    t.noticeAt = frand(0.5f, 6.0f);
    g_tr.emplace(e, t);
}

// ----------------------------------------------------------------------------
// Pedestrian helpers
// ----------------------------------------------------------------------------
static void QuietPed(CPed* p, int ms) {
    if (!p->m_pIntelligence) return;
    CTask* t = new CTaskSimpleStandStill(ms, false, false, 8.0f);
    p->m_pIntelligence->m_TaskMgr.SetTask(t, TASK_PRIMARY_EVENT_RESPONSE_TEMP, false);
}
static void FaceDir(CPed* p, float dx, float dy) {
    float h = atan2f(-dx, dy);
    p->m_fHeadingGoal = h; p->m_fHeadingCurrent = h;
}
static void PlayPedAnim(CPed* p, int anim) {
    if (!G.PedestrianAnimations || !p->m_pRwClump) return;
    CAnimManager::BlendAnimation(p->m_pRwClump, ANIM_GROUP_DEFAULT, anim, 4.0f);
}
static void PedSay(CPed* p, Tr& t, int ctx) {
    if (!G.PedestrianSpeech || !G.PedestrianScreams || ctx <= 0 || t.speechCd > 0.0f) return;
    p->Say((unsigned short)ctx, 0, 1.0f, false, false, false);
    t.speechCd = frand(6.0f, 16.0f);
}

// ----------------------------------------------------------------------------
// Wind
// ----------------------------------------------------------------------------
static float WindTotal() { return clampf(g_windLevel + (G.WindGusts ? g_gust * std::max(0.25f, g_windLevel) : 0.0f), 0.0f, 1.6f); }

// ----------------------------------------------------------------------------
// Per-entity processing
// ----------------------------------------------------------------------------
static void ProcessTracked(CPhysical* e, Tr& t, float dt) {
    CVector pos = e->GetPosition();
    CPlayerPed* player = FindPlayerPed();
    bool isPlayerEnt = (e == (CPhysical*)player) || (player && FindPlayerVehicle() == (CVehicle*)e);

    // --- wind push (loose objects, exposed pedestrians, CJ)
    float wt = WindTotal();
    if (G.WindEnabled && wt > 0.3f) {
        float a = 0.0f;
        if (t.type == 2 && ObjectEligible((CObject*)e) && t.released) a = wt * wt * 40.0f / std::max(t.mass, 5.0f);
        else if (t.type == 1 && wt > 0.6f && ((isPlayerEnt && G.CJClothingWindEffects) || (!isPlayerEnt && G.PedestrianClothingWindEffects))) a = (wt - 0.6f) * 6.0f;
        if (a > 0.0f && t.sub < 0.2f) {
            float wx = cosf(g_windDirAngle), wy = sinf(g_windDirAngle);
            e->m_vecMoveSpeed.x += wx * a * dt / 50.0f; e->m_vecMoveSpeed.y += wy * a * dt / 50.0f;
        }
    }

    float surf = G.FloodEnabled ? SurfaceAt(pos.x, pos.y) : -1000.0f;
    float sub = 0.0f;
    if (surf > -500.0f) sub = clampf((surf - (pos.z + t.bottomOff)) / t.height, 0.0f, 1.0f);
    t.sub = sub;

    bool allowed = (t.type == 0 && G.VehicleInteraction) || (t.type == 1 && G.PedestrianInteraction) || (t.type == 2 && G.ObjectInteraction);
    if (!allowed) return;
    if (t.type == 2 && !ObjectEligible((CObject*)e)) return;

    // --- crest impact (pushes, damages, tumbles)
    for (int i = 0; i < E.nWaves; i++) {
        Wave& w = E.w[i];
        if (!w.active) continue;
        float u, v; ToLocal(pos.x, pos.y, u, v);
        if (fabsf(v) > E.width * 0.5f) continue;
        float s = w.front - u, Lf = WaveLf(WaveCrestNow(w));
        if (s > -Lf * 0.6f && s < 60.0f && pos.z < WaveCrestNow(w)) {
            if (!t.affected) { SaveOrig(e, t); t.affected = true; t.oHealth = t.type == 0 ? ((CVehicle*)e)->m_fHealth : (t.type == 1 ? ((CPed*)e)->m_fHealth : 0.0f); }
            if (t.type == 2) ReleaseObject((CObject*)e, t);
            float targetV = w.speed * 0.55f * E.intensity;
            float vAlong = (e->m_vecMoveSpeed.x * E.dx + e->m_vecMoveSpeed.y * E.dy) * 50.0f;
            float resp = t.type == 1 ? 0.6f : (t.type == 2 ? 1.5f : 1.0f);
            float a = clampf(2.5f * (targetV - vAlong), 0.0f, 60.0f) * resp;
            e->m_vecMoveSpeed.x += E.dx * a * dt / 50.0f; e->m_vecMoveSpeed.y += E.dy * a * dt / 50.0f;
            e->m_vecMoveSpeed.z += 5.0f * dt / 50.0f * E.intensity;
            if (!(t.hitMask & (1u << i))) {
                t.hitMask |= (1u << i);
                float dmg = E.intensity * (110.0f + 4.0f * WaveCrestNow(w));
                if (t.type == 0 && !isPlayerEnt) {
                    CVehicle* veh = (CVehicle*)e; veh->m_fHealth = std::max(1.0f, veh->m_fHealth - dmg);
                }
                if (t.type == 1 && !isPlayerEnt) { CPed* p = (CPed*)e; p->m_fHealth -= dmg * 0.12f; }
                float roll = frand(-1.0f, 1.0f) * 0.02f * E.intensity;
                e->m_vecTurnSpeed.x += roll; e->m_vecTurnSpeed.y += frand(-1.0f, 1.0f) * 0.02f * E.intensity;
            }
        }
    }

    if (sub <= 0.01f) { t.subTime = std::max(0.0f, t.subTime - dt * 0.5f); return; }

    if (!t.affected) { SaveOrig(e, t); t.affected = true; t.oHealth = t.type == 0 ? ((CVehicle*)e)->m_fHealth : (t.type == 1 ? ((CPed*)e)->m_fHealth : 0.0f); }
    if (t.type == 2) ReleaseObject((CObject*)e, t);
    if (t.type == 1 && ((CPed*)e)->bInVehicle) return;

    // --- current (horizontal drag toward flow velocity)
    float cur = E.currentLevel;
    float k = 1.2f, resp = t.type == 1 ? 0.6f : (t.type == 2 ? 1.5f : 1.0f);
    float vx = e->m_vecMoveSpeed.x * 50.0f, vy = e->m_vecMoveSpeed.y * 50.0f;
    float ax = k * (E.dx * cur - vx) * sub * resp, ay = k * (E.dy * cur - vy) * sub * resp;
    e->m_vecMoveSpeed.x += ax * dt / 50.0f; e->m_vecMoveSpeed.y += ay * dt / 50.0f;

    // --- buoyancy
    if (G.BuoyancyEnabled) {
        float air = 1.0f, fill = 0.6f;
        if (t.type == 0) {
            if (sub > 0.6f) t.subTime += dt; else t.subTime = std::max(0.0f, t.subTime - dt * 0.3f);
            t.air = std::max(0.12f, 0.9f - 0.075f * t.subTime); air = t.air; fill = 0.5f;
        }
        float aUp;
        if (t.type == 1) {
            // pedestrians tread water near the surface
            aUp = kGravity * 1.05f * smooth01((sub - 0.4f) / 0.5f);
            CPed* p = (CPed*)e;
            if (sub > 0.55f && p->m_fHealth > 0.0f && t.reaction != 9) { PlayPedAnim(p, ANIM_DEFAULT_SWIM_TREAD); }
            if (sub > 0.85f && p->m_fHealth > 0.0f && !isPlayerEnt) p->m_fHealth -= dt * (2.0f + 3.0f * E.intensity);
        } else {
            aUp = kGravity * (kWaterDensity * t.vol * fill * sub * air) / std::max(t.mass, 5.0f);
            if (t.type == 2 && !G.FloatingDebris) aUp = 0.0f;
        }
        aUp = clampf(aUp, 0.0f, kGravity * 3.0f);
        e->m_vecMoveSpeed.z += aUp * dt / 50.0f;
        float damp = clampf(1.8f * dt * sub, 0.0f, 0.5f);
        e->m_vecMoveSpeed.z *= (1.0f - damp);
        e->m_vecTurnSpeed.x *= (1.0f - damp * 0.5f); e->m_vecTurnSpeed.y *= (1.0f - damp * 0.5f); e->m_vecTurnSpeed.z *= (1.0f - damp * 0.5f);
        if (t.type == 2 && sub > 0.2f) {   // tumbling debris
            e->m_vecTurnSpeed.x += frand(-1.0f, 1.0f) * 0.0006f * sub * (cur / 10.0f);
            e->m_vecTurnSpeed.y += frand(-1.0f, 1.0f) * 0.0006f * sub * (cur / 10.0f);
        }
    }
    CapSpeed(e, 1.2f);
}

// ----------------------------------------------------------------------------
// Pedestrian and vehicle AI during the event
// ----------------------------------------------------------------------------
// Distance (m) before a point is hit: positive = wave still to arrive, negative = already passed.
static float DistToWave(const CVector& p) {
    float u, v; ToLocal(p.x, p.y, u, v);
    float best = 1.0e9f;
    for (int i = 0; i < E.nWaves; i++) {
        if (!E.w[i].spawned || !E.w[i].active) continue;
        float d = u - E.w[i].front;
        if (d >= -50.0f) best = std::min(best, d);
    }
    if (best > 1.0e8f) return E.w[0].spawned ? -1000.0f : u;   // not spawned yet: front starts at u=0
    return best;
}

static void ProcessPedAI(CPed* p, Tr& t, float dt) {
    if (!G.PedestrianPanic || p->m_fHealth <= 0.0f || p->bInVehicle) return;
    if (p == (CPed*)FindPlayerPed()) return;
    if (t.speechCd > 0.0f) t.speechCd -= dt;
    t.nextAct -= dt;
    CVector pos = p->GetPosition();
    float d = DistToWave(pos);
    bool inFlood = t.sub > 0.3f;
    if (E.phase == PH_WARNING || E.phase == PH_APPROACH) {
        if (E.phase == PH_APPROACH && (d > 1800.0f || d < -50.0f)) return;
        t.noticeAt -= dt;
        if (t.noticeAt > 0.0f) return;
        if (t.reaction < 0) {
            int pers = (int)(((((uintptr_t)p) >> 4) * 2654435761u) % 100u);
            t.reaction = pers < 40 ? 0 : pers < 65 ? 1 : pers < 75 ? 2 : pers < 85 ? 3 : pers < 95 ? 4 : 5;
            if (E.phase == PH_WARNING && t.reaction == 0) t.reaction = 1;   // most only stare during the siren
        }
        float panic = (E.phase == PH_WARNING) ? 0.15f + 0.4f * clampf(E.tPhase / std::max(1.0f, E.tEvent), 0.0f, 1.0f) : clampf(1.0f - d / 1000.0f, 0.0f, 1.0f);
        if (t.reaction == 1 && panic > 0.7f) t.reaction = 0;   // starers break and run when it gets close
        if (t.nextAct > 0.0f) return;
        t.nextAct = frand(1.2f, 2.5f);
        switch (t.reaction) {
        case 0: { // run inland, slightly off-axis
            float ang = E.dirAngle + ((((uintptr_t)p) >> 6) & 1 ? 0.7f : -0.7f);
            FaceDir(p, cosf(ang), sinf(ang)); QuietPed(p, 3000); PlayPedAnim(p, ANIM_DEFAULT_SPRINT_PANIC);
            PedSay(p, t, G.SpeechContextScream); break; }
        case 1: FaceDir(p, -E.dx, -E.dy); QuietPed(p, 3000); PlayPedAnim(p, ANIM_DEFAULT_IDLE_TIRED); break;
        case 2: FaceDir(p, -E.dx, -E.dy); QuietPed(p, 3000); PlayPedAnim(p, ANIM_DEFAULT_HANDSUP); PedSay(p, t, G.SpeechContextShout); break;
        case 3: QuietPed(p, 3000); PlayPedAnim(p, ANIM_DEFAULT_DUCK_COWER); PedSay(p, t, G.SpeechContextHelp); break;
        case 4: FaceDir(p, -E.dx, -E.dy); QuietPed(p, 3000); PlayPedAnim(p, ANIM_DEFAULT_HANDSCOWER); if (panic > 0.45f) t.reaction = 0; break;
        default: QuietPed(p, 3000); PlayPedAnim(p, ANIM_DEFAULT_IDLE_TIRED); PedSay(p, t, G.SpeechContextShout); if (panic > 0.5f) t.reaction = 0; break;
        }
    } else if (E.phase >= PH_FLOOD) {
        if (t.nextAct > 0.0f) return;
        t.nextAct = frand(2.0f, 4.0f);
        if (inFlood) { PlayPedAnim(p, ANIM_DEFAULT_SWIM_TREAD); PedSay(p, t, G.SpeechContextHelp); }
        else if (p->m_fHealth < 40.0f) { PlayPedAnim(p, ANIM_DEFAULT_DUCK_COWER); }
        else if (t.reaction >= 0 && t.reaction != 9) {
            // survivors look at the destruction
            FaceDir(p, -E.dx, -E.dy); QuietPed(p, 4000); PlayPedAnim(p, ANIM_DEFAULT_IDLE_TIRED); t.reaction = 9;
        }
    }
}

static void ProcessVehicleAI(CVehicle* v, Tr& t, float dt) {
    if (!G.VehicleEscapeAI || !v->m_pDriver || v == FindPlayerVehicle()) return;
    if (v->m_pDriver == (CPed*)FindPlayerPed()) return;
    t.aiCd -= dt;
    if (t.aiCd > 0.0f) return;
    t.aiCd = frand(4.0f, 6.0f);
    CVector pos = v->GetPosition();
    float d = DistToWave(pos);
    if (E.phase == PH_WARNING || E.phase == PH_APPROACH) {
        if (E.phase == PH_APPROACH && (d > 1600.0f || d < -30.0f)) return;
        if (E.phase == PH_WARNING && E.tPhase < E.tEvent * 0.5f) return;   // traffic reacts in the second half of the warning
        float ang = E.dirAngle + frand(-0.6f, 0.6f);
        if (frand(0, 1) < 0.15f) ang += kPI;         // a few drivers turn around and go the wrong way
        v->m_autoPilot.m_nCarMission = MISSION_GOTOCOORDS;
        v->m_autoPilot.m_vecDestinationCoors = CVector(pos.x + cosf(ang) * 700.0f, pos.y + sinf(ang) * 700.0f, pos.z);
        v->m_autoPilot.m_nCruiseSpeed = (char)(55 + rand() % 35);
        v->m_autoPilot.m_nCarDrivingStyle = (rand() % 3 == 0) ? DRIVINGSTYLE_PLOUGH_THROUGH : DRIVINGSTYLE_AVOID_CARS;
        t.escaping = true;
    }
    // abandon the car if it is stuck or flooding
    if ((t.sub > 0.35f || (d < 80.0f && d > -30.0f)) && !t.abandoned && v->m_pDriver->m_pIntelligence) {
        t.abandoned = true;
        CTask* task = new CTaskComplexLeaveCar(v, 0, 0, true, true);
        v->m_pDriver->m_pIntelligence->m_TaskMgr.SetTask(task, TASK_PRIMARY_PRIMARY, false);
    }
}

// ----------------------------------------------------------------------------
// Entity scan
// ----------------------------------------------------------------------------
template <class P> static void ScanPool(P* pool, int type, const CVector& pl, float radius, float dt) {
    if (!pool) return;
    for (int i = 0; i < pool->m_nSize; i++) {
        auto* o = pool->GetAt(i);
        if (!o) continue;
        CPhysical* e = (CPhysical*)o;
        auto it = g_tr.find(e);
        if (it == g_tr.end()) {
            if ((int)g_tr.size() >= G.MaximumTrackedEntities) continue;
            CVector p = e->GetPosition();
            float dx = p.x - pl.x, dy = p.y - pl.y;
            if (dx * dx + dy * dy > radius * radius) continue;
            if (type == 2 && !ObjectEligible((CObject*)e)) continue;
            Register(e, type);
            it = g_tr.find(e);
            if (it == g_tr.end()) continue;
        }
        Tr& t = it->second;
        t.seen = g_frame;
        ProcessTracked(e, t, dt);
        if (type == 1) ProcessPedAI((CPed*)e, t, dt);
        if (type == 0) ProcessVehicleAI((CVehicle*)e, t, dt);
        if (type == 1 && G.PersistentBodies && G.PersistentAftermath && ((CPed*)e)->m_fHealth <= 0.0f && t.affected)
            ((CPed*)e)->m_nCreatedBy = kPedMission;
        if (type == 0 && G.PersistentDamagedVehicles && G.PersistentAftermath && t.affected)
            ((CVehicle*)e)->m_nCreatedBy = MISSION_VEHICLE;
    }
}

static void ScanEntities(float dt) {
    g_frame++;
    CVector pl = FindPlayerCoors();
    float radius = G.TrackingRadius;
    ScanPool(CPools::ms_pVehiclePool, 0, pl, radius, dt);
    ScanPool(CPools::ms_pPedPool, 1, pl, radius, dt);
    ScanPool(CPools::ms_pObjectPool, 2, pl, radius, dt);
    // drop entries that were not found in the pools this frame (streamed out); the destructor events
    // normally remove them first, this is the safety net.
    for (auto it = g_tr.begin(); it != g_tr.end();) {
        if (it->second.seen != g_frame) it = g_tr.erase(it); else ++it;
    }
}

// ----------------------------------------------------------------------------
// News helicopters and rescue
// ----------------------------------------------------------------------------
static CVehicle* SpawnVehicle(int model, const CVector& p) {
    CStreaming::RequestModel(model, 2);
    CStreaming::LoadAllRequestedModels(false);
    return CCarCtrl::CreateCarForScript(model, p, 0);
}

static void UpdateNews(float dt) {
    if (!G.NewsHelicopters || G.MaximumNewsHelicopters <= 0) return;
    bool active = (E.phase == PH_APPROACH || E.phase == PH_FLOOD || E.phase == PH_RECEDE || (E.phase == PH_WARNING && E.tPhase > 8.0f));
    CVector pl = FindPlayerCoors();
    if (active) {
        g_newsTimer -= dt;
        if (g_newsTimer <= 0.0f && (int)g_news.size() < G.MaximumNewsHelicopters) {
            g_newsTimer = 12.0f;
            CVehicle* h = SpawnVehicle(488, CVector(pl.x - E.dx * 800.0f + E.px * frand(-300, 300), pl.y - E.dy * 800.0f + E.py * frand(-300, 300), pl.z + 160.0f));
            if (h) {
                h->m_nCreatedBy = MISSION_VEHICLE;
                CPed* pilot = CPopulation::AddPedInCar(h, true, 0, 0, true, false);
                if (pilot) pilot->m_nCreatedBy = kPedMission;
                CHeli* heli = (CHeli*)h;
                heli->m_fMinAltitude = 100.0f; heli->m_fMaxAltitude = 220.0f;
                g_news.push_back(h);
            }
        }
        g_newsAngle += dt * 0.12f;
        int idx = 0;
        for (CVehicle* h : g_news) {
            float cx, cy, rad = 240.0f;
            if (E.phase <= PH_APPROACH) {
                float fr = E.w[0].spawned ? E.w[0].front : 0.0f;
                cx = E.ox + E.dx * (fr - 150.0f) + E.px * E.lat0; cy = E.oy + E.dy * (fr - 150.0f) + E.py * E.lat0; rad = 300.0f;
                if (!E.w[0].spawned) { cx = pl.x - E.dx * 300.0f; cy = pl.y - E.dy * 300.0f; }
            } else { cx = pl.x; cy = pl.y; }
            float a = g_newsAngle + idx * (2.0f * kPI / std::max(1, (int)g_news.size()));
            h->m_autoPilot.m_nCarMission = MISSION_HELI_FLYTOCOORS;
            h->m_autoPilot.m_vecDestinationCoors = CVector(cx + cosf(a) * rad, cy + sinf(a) * rad, pl.z + 130.0f);
            h->m_autoPilot.m_nCruiseSpeed = 40;
            idx++;
        }
        g_newsCaptionTimer -= dt;
        if (!g_news.empty() && g_newsCaptionTimer <= 0.0f && G.HelicopterAudio) {
            g_newsCaptionTimer = 40.0f;
            if (E.phase <= PH_APPROACH) ShowMsg("NEWS CHOPPER: WE HAVE A MASSIVE WAVE ON THE HORIZON. THIS IS NOT A DRILL.", 5000);
            else if (E.phase == PH_FLOOD) ShowMsg("NEWS CHOPPER: THE CITY IS UNDERWATER. RESCUE CREWS ARE STRUGGLING TO REACH SURVIVORS.", 5000);
            else ShowMsg("NEWS CHOPPER: THE WATER IS FINALLY DRAINING. THE DAMAGE IS ENORMOUS.", 5000);
        }
    } else if (E.phase == PH_CLEARING || E.phase == PH_IDLE) {
        // fly away and let the game clean them up
        for (CVehicle* h : g_news) {
            h->m_autoPilot.m_nCarMission = MISSION_HELI_FLYTOCOORS;
            h->m_autoPilot.m_vecDestinationCoors = CVector(pl.x - E.dx * 3000.0f, pl.y - E.dy * 3000.0f, pl.z + 300.0f);
            h->m_nCreatedBy = 1;   // eVehicleCreatedBy: RANDOM_VEHICLE, so the game may remove it
        }
        g_news.clear();
    }
}

static void UpdateRescue(float dt) {
    if (!G.RescueAI || !G.RescueVehicles || G.MaximumRescueVehicles <= 0) return;
    if (E.phase != PH_FLOOD && E.phase != PH_RECEDE) return;
    if (E.floodH < 0.5f && E.phase == PH_FLOOD) return;
    CVector pl = FindPlayerCoors();
    g_rescueTimer -= dt;
    if (g_rescueTimer <= 0.0f && (int)g_rescue.size() < G.MaximumRescueVehicles) {
        g_rescueTimer = 45.0f;
        float ang = frand(0, 2 * kPI), dist = frand(180, 280);
        float x = pl.x + cosf(ang) * dist, y = pl.y + sinf(ang) * dist;
        float gz = CWorld::FindGroundZForCoord(x, y);
        if (gz > E.floodH + 0.5f && gz < 900.0f) {
            CVehicle* a = SpawnVehicle(416, CVector(x, y, gz + 1.0f));   // 416 = Ambulance
            if (a) {
                a->m_nCreatedBy = MISSION_VEHICLE; a->bSirenOrAlarm = true;
                if (G.RescuePersonnel) { CPed* m = CPopulation::AddPedInCar(a, true, 0, 0, true, false); if (m) { m->m_nCreatedBy = kPedMission; g_medics.push_back(m); } }
                a->m_autoPilot.m_nCarMission = MISSION_GOTOCOORDS;
                a->m_autoPilot.m_nCruiseSpeed = 45;
                a->m_autoPilot.m_nCarDrivingStyle = DRIVINGSTYLE_AVOID_CARS;
                g_rescue.push_back(a);
            }
        }
    }
    // keep ambulances driving toward the player's area (nearest accessible rescue point)
    for (CVehicle* a : g_rescue) {
        a->bSirenOrAlarm = true;
        a->m_autoPilot.m_vecDestinationCoors = CVector(pl.x, pl.y, pl.z);
    }
    // paramedics heal injured pedestrians that are nearby and out of the water
    for (CPed* m : g_medics) {
        CVector mp = m->GetPosition();
        for (auto& kv : g_tr) {
            if (kv.second.type != 1) continue;
            CPed* p = (CPed*)kv.first;
            if (p == m || p->m_fHealth <= 0.0f || p->m_fHealth > 60.0f) continue;
            CVector pp = p->GetPosition();
            float dx = pp.x - mp.x, dy = pp.y - mp.y;
            if (dx * dx + dy * dy < 15.0f * 15.0f) p->m_fHealth = std::min(100.0f, p->m_fHealth + dt * 8.0f);
        }
    }
}

// ----------------------------------------------------------------------------
// Aftermath manager
// ----------------------------------------------------------------------------
static void SaveAftermathVehicle(CVehicle* v, Tr& t, int existingIdx) {
    if (!G.PersistentAftermath || !G.PersistentDamagedVehicles || !v->m_matrix) return;
    if (v->m_nModelIndex < 400 || v->m_nModelIndex > 611) return;
    if (v == FindPlayerVehicle()) return;
    CMatrixLink* m = v->m_matrix;
    float dx = m->pos.x - t.oPos[0], dy = m->pos.y - t.oPos[1];
    bool displaced = dx * dx + dy * dy > 20.0f * 20.0f, flipped = m->up.z < 0.3f, damaged = v->m_fHealth < 700.0f;
    if (!(t.affected && (displaced || flipped || damaged))) return;
    AftermathVeh r; r.model = v->m_nModelIndex;
    r.pos[0] = m->pos.x; r.pos[1] = m->pos.y; r.pos[2] = m->pos.z;
    r.r[0] = m->right.x; r.r[1] = m->right.y; r.r[2] = m->right.z;
    r.u[0] = m->up.x; r.u[1] = m->up.y; r.u[2] = m->up.z;
    r.a[0] = m->at.x; r.a[1] = m->at.y; r.a[2] = m->at.z;
    r.health = v->m_fHealth; r.spawned = false;
    if (existingIdx >= 0 && existingIdx < (int)g_after.size()) g_after[existingIdx] = r;
    else if ((int)g_after.size() < G.MaximumAftermathVehicles) g_after.push_back(r);
}

static void UpdateAftermath(float dt) {
    if (!G.PersistentAftermath || g_after.empty()) return;
    g_afterTimer -= dt;
    if (g_afterTimer > 0.0f) return;
    g_afterTimer = 3.0f;
    if (E.phase == PH_WARNING || E.phase == PH_APPROACH) return;
    CVector pl = FindPlayerCoors();
    for (size_t i = 0; i < g_after.size(); i++) {
        AftermathVeh& r = g_after[i];
        if (r.spawned) continue;
        float dx = r.pos[0] - pl.x, dy = r.pos[1] - pl.y, d2 = dx * dx + dy * dy;
        if (d2 > 160.0f * 160.0f || d2 < 40.0f * 40.0f) continue;
        bool occupied = false;
        auto* pool = CPools::ms_pVehiclePool;
        for (int k = 0; pool && k < pool->m_nSize; k++) {
            CVehicle* o = pool->GetAt(k);
            if (!o) continue;
            CVector op = o->GetPosition();
            float ox = op.x - r.pos[0], oy = op.y - r.pos[1];
            if (o->m_nModelIndex == r.model && ox * ox + oy * oy < 6.0f * 6.0f) { occupied = true; break; }
        }
        if (occupied) { r.spawned = true; continue; }
        CVehicle* v = SpawnVehicle(r.model, CVector(r.pos[0], r.pos[1], r.pos[2] + 0.5f));
        if (!v || !v->m_matrix) continue;
        CWorld::Remove(v);
        v->m_matrix->pos = CVector(r.pos[0], r.pos[1], r.pos[2]);
        v->m_matrix->right = CVector(r.r[0], r.r[1], r.r[2]);
        v->m_matrix->up = CVector(r.u[0], r.u[1], r.u[2]);
        v->m_matrix->at = CVector(r.a[0], r.a[1], r.a[2]);
        v->m_vecMoveSpeed = CVector(0, 0, 0); v->m_vecTurnSpeed = CVector(0, 0, 0);
        v->m_fHealth = r.health; v->m_nCreatedBy = MISSION_VEHICLE;
        CWorld::Add(v);
        r.spawned = true; g_afterLive[v] = (int)i;
        break;   // at most one per pass: avoids streaming hitches
    }
}

// ----------------------------------------------------------------------------
// Atmosphere: wind, storm, clouds, rain, lightning
// ----------------------------------------------------------------------------
static void ReleaseWeather() {
    if (!g_weatherOwned) return;
    CWeather::OldWeatherType = g_baseWeather; CWeather::NewWeatherType = g_baseWeather;
    CWeather::InterpolationValue = 1.0f; CWeather::ForcedWeatherType = -1;
    g_weatherOwned = false;
}

static void UpdateAtmosphere(float dt) {
    float stormT = 0.0f, windT = 0.0f;
    switch (E.phase) {
    case PH_WARNING: stormT = 0.25f * E.storm * smooth01(E.tPhase / std::max(1.0f, E.tEvent)); windT = 0.3f * E.storm; break;
    case PH_APPROACH: stormT = 0.6f * E.storm; windT = 0.6f * E.storm; break;
    case PH_FLOOD: stormT = E.storm; windT = E.storm; break;
    case PH_RECEDE: stormT = 0.6f * E.storm; windT = 0.5f * E.storm; break;
    case PH_CLEARING: stormT = 0.0f; windT = 0.0f; break;
    default: break;
    }
    float rate = (E.phase == PH_CLEARING || E.phase == PH_RECEDE) ? 0.012f : 0.04f;
    g_stormLevel = approachf(g_stormLevel, stormT, rate, dt);
    g_windLevel = approachf(g_windLevel, windT * G.MaximumWindIntensity, rate * 1.5f, dt);
    g_rainLevel = approachf(g_rainLevel, g_stormLevel > 0.35f ? g_stormLevel : 0.0f, 0.05f, dt);

    // gusts
    g_gustTimer -= dt;
    if (g_gustTimer <= 0.0f) { g_gustTimer = frand(3.0f, 9.0f); g_gust = frand(0.3f, 1.0f) * (E.phase == PH_FLOOD ? 1.0f : 0.6f); }
    g_gust = approachf(g_gust, 0.0f, 0.2f, dt);
    float wdir = (G.WindDirection >= 0.0f) ? G.WindDirection * kPI / 180.0f : E.dirAngle;
    g_windDirAngle = wdir;

    bool active = (E.phase != PH_IDLE) || g_stormLevel > 0.005f;
    if (!active) { ReleaseWeather(); return; }

    if (G.WindEnabled && G.TreeWindEffects) {
        float w = clampf(std::max(G.WindSpeed * (g_stormLevel > 0.01f ? 1.0f : 0.0f), WindTotal()), 0.0f, 1.6f);
        CWeather::Wind = w; CWeather::WindClipped = clampf(w, 0.0f, 1.0f);
        CWeather::WindDir = CVector(cosf(wdir), sinf(wdir), 0.0f);
    }
    if (G.StormEffects && G.DynamicSky) {
        if (!g_weatherOwned) { g_baseWeather = CWeather::NewWeatherType; g_weatherOwned = true; }
        CWeather::ForcedWeatherType = -1;
        CWeather::OldWeatherType = g_baseWeather; CWeather::NewWeatherType = WEATHER_RAINY_SF;
        CWeather::InterpolationValue = clampf(g_stormLevel, 0.0f, 1.0f);
    }
    if (G.CloudEffects) CWeather::CloudCoverage = std::max(CWeather::CloudCoverage, clampf(g_stormLevel * 1.0f, 0.0f, 1.0f));
    if (G.RainEffects) CWeather::Rain = std::max(CWeather::Rain, clampf(g_rainLevel, 0.0f, 1.0f));
    CWeather::Foggyness = std::max(CWeather::Foggyness, 0.25f * g_stormLevel);

    // lightning + delayed thunder
    if (G.LightningEffects && g_stormLevel > 0.5f) {
        g_lightningTimer -= dt;
        if (g_lightningTimer <= 0.0f) { g_lightningTimer = frand(6.0f, 18.0f); g_flashTimer = 0.18f; g_thunderDelay = frand(0.4f, 3.0f); }
    }
    if (g_flashTimer > 0.0f) { g_flashTimer -= dt; CWeather::LightningFlash = true; } else if (CWeather::LightningFlash && g_stormLevel > 0.5f) CWeather::LightningFlash = false;
    if (g_thunderDelay >= 0.0f) { g_thunderDelay -= dt; if (g_thunderDelay < 0.0f) { if (G.StormAudio) Aud.Play(CH_BOOM, SND_THUNDER, false); g_thunderDelay = -1.0f; } }
}

static void UpdateAudio(float dt) {
    Aud.Update();
    if (!Aud.ready) return;
    if (E.phase == PH_WARNING || E.phase == PH_APPROACH) {
        E.warnTimer -= dt;
        if (G.WarningSirens && E.warnTimer <= 0.0f) {
            E.warnTimer = G.WarningInterval;
            Aud.Play(CH_SIREN, SND_SIREN, false);
        }
    }
    if (G.WindAudio) {
        int want = g_windLevel > 0.65f ? SND_WIND_HIGH : (g_windLevel > 0.2f ? SND_WIND_LOW : -1);
        if (want < 0) Aud.StopCh(CH_WIND); else if (!Aud.Playing(CH_WIND, want)) Aud.Play(CH_WIND, want, true);
    } else Aud.StopCh(CH_WIND);
    if (G.StormAudio && G.RainEffects) {
        if (g_rainLevel > 0.3f) { if (!Aud.Playing(CH_RAIN, SND_RAIN)) Aud.Play(CH_RAIN, SND_RAIN, true); } else Aud.StopCh(CH_RAIN);
    } else Aud.StopCh(CH_RAIN);
    // wave roar while any wave is close to the player
    CVector pl = FindPlayerCoors();
    bool waveNear = false;
    for (int i = 0; i < E.nWaves; i++) if (E.w[i].active) { float u, v; ToLocal(pl.x, pl.y, u, v); float d = u - E.w[i].front; if (d < 1100.0f && d > -700.0f) waveNear = true; }
    if (waveNear) { if (!Aud.Playing(CH_RUMBLE, SND_RUMBLE)) Aud.Play(CH_RUMBLE, SND_RUMBLE, true); } else Aud.StopCh(CH_RUMBLE);
}

// ----------------------------------------------------------------------------
// Event update (state machine)
// ----------------------------------------------------------------------------
static void StopWavesKeepFlood() {
    for (int i = 0; i < E.nWaves; i++) E.w[i].active = false;
    E.stopped = true;
    if (E.phase == PH_WARNING || E.phase == PH_APPROACH) { E.phase = (E.floodH > 0.2f) ? PH_FLOOD : PH_CLEARING; E.tPhase = 0; }
    E.hold = 0;
}

static void FullReset() {
    for (auto& kv : g_tr) {
        Tr& t = kv.second;
        if (!t.affected) continue;
        CPhysical* e = kv.first;
        RestoreOrig(e, t);
        if (t.type == 0) ((CVehicle*)e)->m_fHealth = std::max(t.oHealth, 300.0f);
        if (t.type == 1 && ((CPed*)e)->m_fHealth > 0.0f) ((CPed*)e)->m_fHealth = std::max(((CPed*)e)->m_fHealth, t.oHealth);
        t.affected = false; t.hitMask = 0; t.subTime = 0; t.reaction = -1; t.escaping = false; t.abandoned = false;
    }
    g_after.clear(); g_afterLive.clear();
    for (CVehicle* h : g_news) h->m_nCreatedBy = 1;
    for (CVehicle* a : g_rescue) { a->bSirenOrAlarm = false; a->m_nCreatedBy = 1; }
    g_news.clear(); g_rescue.clear(); g_medics.clear();
    ReleaseWeather();
    Aud.StopAll();
    E = Event();
    g_stormLevel = g_windLevel = g_rainLevel = g_gust = 0.0f;
    CWeather::LightningFlash = false;
    g_autoArmed = false;
}

static void StartEvent() {
    if (E.phase != PH_IDLE) return;
    GenerateEvent(-1);
    char b[160]; sprintf_s(b, "TSUNAMI WARNING (%s). EVACUATE TO HIGH GROUND IMMEDIATELY.", kSevName[E.sev]);
    if (G.EmergencyAnnouncements) ShowMsg(b, 6000);
    if (G.DebugMode) { sprintf_s(b, "Tsunami: %s h=%.0f w=%.0f v=%.0f waves=%d", kSevName[E.sev], E.height, E.width, E.speed, E.nWaves); ShowMsg(b, 4000); }
    g_afterTimer = 3.0f; g_rescueTimer = 20.0f; g_newsTimer = 5.0f;
}

static void UpdateEvent(float dt) {
    if (E.phase == PH_IDLE) {
        E.currentLevel = approachf(E.currentLevel, 0.0f, 3.0f, dt);
        return;
    }
    E.tPhase += dt;
    float warnLimit = E.tEvent;
    switch (E.phase) {
    case PH_WARNING: {
        if (G.EmergencyAnnouncements) {
            if (!E.warnedMsg[1] && E.tPhase > warnLimit * 0.45f) { E.warnedMsg[1] = true; ShowMsg("EMERGENCY BROADCAST: A TSUNAMI IS APPROACHING THE COAST. MOVE INLAND AND UPHILL NOW.", 6000); }
            if (!E.warnedMsg[2] && E.tPhase > warnLimit * 0.85f) { E.warnedMsg[2] = true; ShowMsg(E.sev >= 3 ? "EXTREME WAVE DETECTED. THIS IS A LIFE-THREATENING EVENT. GET TO THE HIGHEST GROUND YOU CAN." : "WAVE SIGHTED OFFSHORE. SEEK HIGH GROUND IMMEDIATELY.", 6000); }
        }
        if (E.tPhase >= warnLimit) { E.phase = PH_APPROACH; E.tPhase = 0; E.w[0].spawned = E.w[0].active = true; E.w[0].front = 0; }
        break; }
    case PH_APPROACH:
    case PH_FLOOD: {
        bool anyActive = false;
        for (int i = 0; i < E.nWaves; i++) {
            Wave& w = E.w[i];
            if (!w.spawned && !E.stopped && E.tPhase + 0.0f >= w.spawnAt && i > 0 && E.w[i - 1].spawned) { w.spawned = w.active = true; w.front = 0; }
            if (!w.active) continue;
            w.front += w.speed * dt;
            E.floodFront = std::max(E.floodFront, w.front);
            anyActive = true;
            if (!w.impacted && w.front >= E.startDist - 60.0f) {
                w.impacted = true;
                float plateau = clampf(E.floodMax * (0.6f + 0.4f * (w.crest / std::max(E.height, 1.0f))), 1.0f, G.MaximumFloodLevel);
                if (G.FloodEnabled) E.floodTarget = std::max(E.floodTarget, plateau);
                if (E.phase == PH_APPROACH) { E.phase = PH_FLOOD; E.tPhase = std::max(E.tPhase, w.spawnAt); }
                if (G.StormAudio) Aud.Play(CH_BOOM, SND_BOOM, false);
                if (G.EmergencyAnnouncements) ShowMsg(i == 0 ? "THE TSUNAMI HAS HIT!" : "ANOTHER WAVE IS HITTING THE CITY!", 5000);
            }
            if (w.front > E.startDist + 3500.0f) w.active = false;
        }
        // flood rises toward the target
        E.floodH = approachf(E.floodH, E.floodTarget, G.FloodSpeed * (0.6f + 0.4f * E.intensity), dt);
        bool allSpawned = true;
        for (int i = 0; i < E.nWaves; i++) if (!E.w[i].spawned && !E.stopped) allSpawned = false;
        if (E.phase == PH_FLOOD && !anyActive && allSpawned) {
            E.hold += dt;
            if (!G.PersistentFlooding) E.hold = std::max(E.hold, E.holdDur);
            if (E.hold >= E.holdDur) { E.phase = (G.FloodRecessionEnabled && G.AutomaticWaterRecession) ? PH_RECEDE : PH_FLOOD; E.tPhase = 0; if (E.phase == PH_FLOOD) E.hold = -1.0e9f; }
        }
        float curT = anyActive ? E.current : 0.45f * E.current;
        E.currentLevel = approachf(E.currentLevel, curT, 4.0f, dt);
        break; }
    case PH_RECEDE: {
        E.floodTarget = 0.0f;
        E.floodH = approachf(E.floodH, 0.0f, G.WaterRecessionSpeed, dt);
        E.currentLevel = approachf(E.currentLevel, 0.0f, 0.15f, dt);
        if (E.floodH <= 0.01f) { E.floodH = 0.0f; E.floodFront = -1.0e9f; E.phase = PH_CLEARING; E.tPhase = 0; }
        break; }
    case PH_CLEARING: {
        E.currentLevel = approachf(E.currentLevel, 0.0f, 1.0f, dt);
        if (g_stormLevel < 0.01f && g_windLevel < 0.01f) {
            E.phase = PH_IDLE; Aud.StopAll();
            ReleaseWeather();
            if (G.AutomaticCleanup) { g_after.clear(); }
            if (G.AutomaticActivation) { g_autoTimer = frand(G.MinimumEventInterval, G.MaximumEventInterval); g_autoArmed = true; }
        }
        break; }
    default: break;
    }

    // camera shake when a crest is close
    g_shakeTimer -= dt;
    if (g_shakeTimer <= 0.0f) {
        g_shakeTimer = 0.25f;
        CVector pl = FindPlayerCoors();
        for (int i = 0; i < E.nWaves; i++) if (E.w[i].active) {
            float u, v; ToLocal(pl.x, pl.y, u, v);
            float d = fabsf(E.w[i].front - u);
            if (d < 180.0f && fabsf(v) < E.width * 0.5f) TheCamera.CamShake(clampf(E.intensity * (1.0f - d / 180.0f) * 1.2f, 0.05f, 1.5f), pl.x, pl.y, pl.z);
        }
    }
}

// ----------------------------------------------------------------------------
// Rendering (RenderWare immediate mode, no textures, alpha blended)
// ----------------------------------------------------------------------------
static std::vector<RwIm3DVertex> g_vtx;
static std::vector<RwImVertexIndex> g_idx;

static void PushVert(float x, float y, float z, int r, int g, int b, int a) {
    RwIm3DVertex v; memset(&v, 0, sizeof v);
    RwIm3DVertexSetPos(&v, x, y, z);
    RwIm3DVertexSetRGBA(&v, r, g, b, a);
    RwIm3DVertexSetU(&v, 0.0f); RwIm3DVertexSetV(&v, 0.0f);
    g_vtx.push_back(v);
}
static void PushQuadGrid(int nx, int ny, int base) {   // indices for an (nx+1)x(ny+1) vertex grid
    for (int j = 0; j < ny; j++) for (int i = 0; i < nx; i++) {
        int a = base + j * (nx + 1) + i, b = a + 1, c = a + (nx + 1), d = c + 1;
        g_idx.push_back((RwImVertexIndex)a); g_idx.push_back((RwImVertexIndex)c); g_idx.push_back((RwImVertexIndex)b);
        g_idx.push_back((RwImVertexIndex)b); g_idx.push_back((RwImVertexIndex)c); g_idx.push_back((RwImVertexIndex)d);
    }
}
static void FlushMesh() {
    if (g_idx.empty() || g_vtx.empty() || g_vtx.size() > 60000) { g_vtx.clear(); g_idx.clear(); return; }
    RwRenderStateSet(rwRENDERSTATETEXTURERASTER, nullptr);
    RwRenderStateSet(rwRENDERSTATEVERTEXALPHAENABLE, (void*)1);
    RwRenderStateSet(rwRENDERSTATESRCBLEND, (void*)rwBLENDSRCALPHA);
    RwRenderStateSet(rwRENDERSTATEDESTBLEND, (void*)rwBLENDINVSRCALPHA);
    RwRenderStateSet(rwRENDERSTATEZTESTENABLE, (void*)1);
    RwRenderStateSet(rwRENDERSTATEZWRITEENABLE, (void*)0);
    RwRenderStateSet(rwRENDERSTATECULLMODE, (void*)rwCULLMODECULLNONE);
    if (RwIm3DTransform(g_vtx.data(), (RwUInt32)g_vtx.size(), nullptr, rwIM3D_VERTEXXYZ | rwIM3D_VERTEXRGBA)) {
        RwIm3DRenderIndexedPrimitive(rwPRIMTYPETRILIST, g_idx.data(), (RwInt32)g_idx.size());
        RwIm3DEnd();
    }
    RwRenderStateSet(rwRENDERSTATEZWRITEENABLE, (void*)1);
    RwRenderStateSet(rwRENDERSTATECULLMODE, (void*)rwCULLMODECULLBACK);
    g_vtx.clear(); g_idx.clear();
}

static void RenderWaterEffects() {
    if (!G.ModEnabled || E.phase == PH_IDLE) return;
    float t = CTimer::m_snTimeInMilliseconds * 0.001f;
    float halfW = E.width * 0.5f;
    CVector cam = TheCamera.GetPosition();
    float cu, cv; ToLocal(cam.x, cam.y, cu, cv);

    // --- wave walls
    const int NX = 36, NY = 24;
    for (int wi = 0; wi < E.nWaves; wi++) {
        Wave& w = E.w[wi];
        if (!w.active) continue;
        float crest = WaveCrestNow(w), Lf = WaveLf(crest), Lb = WaveLb(crest) * 0.6f;
        if (fabsf(w.front - cu) > 3000.0f) continue;
        int base = (int)g_vtx.size();
        for (int j = 0; j <= NY; j++) {
            float f = j / (float)NY;
            float s = -Lf + (Lf + Lb) * f;
            for (int i = 0; i <= NX; i++) {
                float v = -halfW + E.width * (i / (float)NX);
                float av = fabsf(v) / halfW;
                float taper = 1.0f - smooth01((av - 0.85f) / 0.15f);
                float prof = WaveProfile(s, crest, E.floodH);
                float h = prof > E.floodH ? E.floodH + (prof - E.floodH) * taper : prof;
                float turb = sinf(v * 0.021f + t * 1.7f) * 0.03f * crest * smooth01(h / std::max(crest, 1.0f)) + sinf(v * 0.05f - t * 2.3f + s * 0.02f) * 0.015f * crest;
                float z = std::max(0.0f, h + turb);
                float u = w.front - s;
                float x = E.ox + E.dx * u + E.px * (v + E.lat0), y = E.oy + E.dy * u + E.py * (v + E.lat0);
                float top = clampf(z / std::max(crest, 1.0f), 0.0f, 1.0f);
                float foam = smooth01((top - 0.82f) / 0.18f) + 0.25f * smooth01((Lf * 0.05f - fabsf(s)) / (Lf * 0.05f));
                foam = clampf(foam + 0.15f * sinf(v * 0.07f + t * 3.0f) * top, 0.0f, 1.0f);
                int r = (int)lerpf(24, 240, foam), g = (int)lerpf(82 + 40 * top, 248, foam), b = (int)lerpf(104 + 30 * top, 252, foam);
                int a = (int)lerpf(235, 250, foam);
                if (z < 0.05f) a = 0;
                PushVert(x, y, z, r, g, b, a);
            }
        }
        PushQuadGrid(NX, NY, base);
        // mist sheet above the crest
        int mb = (int)g_vtx.size();
        for (int k = 0; k < 2; k++) for (int i = 0; i <= NX; i++) {
            float v = -halfW + E.width * (i / (float)NX);
            float x = E.ox + E.dx * w.front + E.px * (v + E.lat0), y = E.oy + E.dy * w.front + E.py * (v + E.lat0);
            float zz = crest * (k == 0 ? 0.95f : 1.25f);
            PushVert(x, y, zz, 235, 242, 248, k == 0 ? 70 : 0);
        }
        PushQuadGrid(NX, 1, mb);
        FlushMesh();
    }

    // --- flood plane behind the wave front(s), clipped to the area around the camera
    if (E.floodH > 0.05f && E.floodFront > -1.0e8f) {
        float u0 = std::max(E.floodFront - 2400.0f, cu - 800.0f), u1 = std::min(E.floodFront, cu + 800.0f);
        float v0 = std::max(-halfW * 1.05f, cv - 800.0f), v1 = std::min(halfW * 1.05f, cv + 800.0f);
        if (u1 > u0 && v1 > v0) {
            const int GN = 18;
            int base = (int)g_vtx.size();
            for (int j = 0; j <= GN; j++) for (int i = 0; i <= GN; i++) {
                float u = lerpf(u0, u1, j / (float)GN), v = lerpf(v0, v1, i / (float)GN);
                float x = E.ox + E.dx * u + E.px * (v + E.lat0), y = E.oy + E.dy * u + E.py * (v + E.lat0);
                float rip = sinf(x * 0.03f + t * 1.3f) * 0.12f + sinf(y * 0.045f - t * 1.1f) * 0.1f;
                float sh = 0.5f + 0.5f * sinf(x * 0.02f + y * 0.017f + t * 0.8f);
                PushVert(x, y, E.floodH + rip, (int)lerpf(36, 70, sh), (int)lerpf(88, 120, sh), (int)lerpf(96, 120, sh), 175);
            }
            PushQuadGrid(GN, GN, base);
            FlushMesh();
        }
    }
}

// ----------------------------------------------------------------------------
// Plugin glue
// ----------------------------------------------------------------------------
static void HandleKeys() {
    HWND fg = GetForegroundWindow(); DWORD pid = 0;
    if (fg) GetWindowThreadProcessId(fg, &pid);
    if (pid != GetCurrentProcessId()) return;
    int keys[3] = { G.StartKey, G.StopKey, G.ResetKey };
    for (int i = 0; i < 3; i++) {
        bool down = (GetAsyncKeyState(keys[i]) & 0x8000) != 0;
        if (down && !g_keyPrev[i]) {
            if (i == 0) { if (E.phase == PH_IDLE) StartEvent(); }
            else if (i == 1) { if (E.phase != PH_IDLE) { StopWavesKeepFlood(); ShowMsg("TSUNAMI STOPPED. FLOODWATER AND DAMAGE REMAIN.", 3000); } }
            else if (i == 2 && G.FullResetEnabled) { FullReset(); ShowMsg("DISASTER RESET.", 3000); }
        }
        g_keyPrev[i] = down;
    }
}

static void OnGameProcess() {
    if (!G.ModEnabled) return;
    if (!FindPlayerPed()) return;
    static bool s_inited = false;
    if (!s_inited) {   // done here, NOT while the DLL is loading (loader lock can freeze the game)
        s_inited = true;
        Log("first game frame: initialising audio");
        Aud.Init();
        Log("audio ready");
    }
    HandleKeys();
    if (CTimer::m_UserPause || CTimer::m_CodePause) return;
    float dt = clampf(CTimer::ms_fTimeStep * 0.02f, 0.0f, 0.1f);
    if (dt <= 0.0f) return;

    if (G.AutomaticActivation && E.phase == PH_IDLE) {
        if (!g_autoArmed) { g_autoTimer = G.ActivationDelay; g_autoArmed = true; }
        g_autoTimer -= dt;
        if (g_autoTimer <= 0.0f) { g_autoArmed = false; StartEvent(); }
    }
    UpdateEvent(dt);
    UpdateAtmosphere(dt);
    UpdateAudio(dt);
    if (E.phase != PH_IDLE || E.floodH > 0.01f || !g_tr.empty()) ScanEntities(dt);
    UpdateNews(dt);
    UpdateRescue(dt);
    UpdateAftermath(dt);

    if (G.DebugMode) {
        g_debugTimer -= dt;
        if (g_debugTimer <= 0.0f) {
            g_debugTimer = 2.0f;
            char b[160]; sprintf_s(b, "TSU ph=%d flood=%.1f/%.1f tracked=%d after=%d", (int)E.phase, E.floodH, E.floodTarget, (int)g_tr.size(), (int)g_after.size());
            ShowMsg(b, 1800);
        }
    }
}

static void ClearPointers() {
    g_tr.clear(); g_after.clear(); g_afterLive.clear(); g_news.clear(); g_rescue.clear(); g_medics.clear();
}

struct TsunamiPlugin {
    TsunamiPlugin() {
        Log("Tsunami.asi loaded");
        srand((unsigned)GetTickCount());
        LoadConfig();
        Log("config loaded");
        if (!G.ModEnabled) return;
        Events::gameProcessEvent += OnGameProcess;
        Events::renderEffectsEvent += RenderWaterEffects;
        Events::restartGameEvent += [] { FullReset(); ClearPointers(); };
        Events::shutdownPoolsEvent += [] { ClearPointers(); E = Event(); g_weatherOwned = false; };
        Events::vehicleDtorEvent += [](CVehicle* v) {
            auto it = g_tr.find(v);
            int idx = -1; auto live = g_afterLive.find(v);
            if (live != g_afterLive.end()) { idx = live->second; g_afterLive.erase(live); }
            if (it != g_tr.end()) { SaveAftermathVehicle(v, it->second, idx); g_tr.erase(it); }
            g_news.erase(std::remove(g_news.begin(), g_news.end(), v), g_news.end());
            g_rescue.erase(std::remove(g_rescue.begin(), g_rescue.end(), v), g_rescue.end());
        };
        Events::pedDtorEvent += [](CPed* p) {
            g_tr.erase(p);
            g_medics.erase(std::remove(g_medics.begin(), g_medics.end(), p), g_medics.end());
        };
        Events::objectDtorEvent += [](CObject* o) { g_tr.erase(o); };
        Log("events registered");
    }
} g_tsunamiPlugin;

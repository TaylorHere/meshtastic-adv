#include "AdvUI.h"
#include "AdvBle.h"
#include "AdvImeLexicon.h"
#include "AdvVersion.h"
#include "AdvFont.h"
#include "BluetoothStatus.h"
#include "CyrillicFont.h"
#include "FSCommon.h"
#include "PowerStatus.h"
#include "configuration.h"
#include "mesh/Channels.h"
#include "mesh/MeshModule.h"
#include "mesh/MeshService.h"
#include "mesh/NodeDB.h"
#include "mesh/RadioLibInterface.h" // operating frequency for the Settings row
#include "mqtt/MQTT.h"              // broker link state for the MQTT page header
#include "mesh/Router.h"
#include "mesh/generated/meshtastic/admin.pb.h"
#include "mesh/mesh-pb-constants.h"
#include "gps/RTC.h" // getTime() for message timestamps
#include "graphics/emotes.h" // UTF-8 -> bitmap emoji table (forced in via EmotesData.cpp)
#include "main.h" // audioThread (I2S beep)
#include "modules/NodeInfoModule.h"
#include "modules/PositionModule.h"
#include "mesh/generated/meshtastic/telemetry.pb.h"
#if !MESHTASTIC_EXCLUDE_NEIGHBORINFO
#include "modules/NeighborInfoModule.h"
#endif
#if HAS_WIFI
#include "mesh/wifi/WiFiAPClient.h" // getWifiDisconnectReason()
#include <WiFi.h>                    // live WiFi.status()/localIP()/RSSI() for the settings page
#endif
#ifdef HAS_NEOPIXEL
#include "esp32-hal-rgb-led.h" // rgbLedWrite(): stateless RMT driver for the onboard RGB LED
#include <Esp.h>
#include <esp_heap_caps.h>
#endif
#include <algorithm>
#include <cctype>
#include <esp_random.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>

extern uint32_t rebootAtMsec; // main.cpp: set to a future millis() to schedule a reboot
int advui_max_num_nodes();    // AdvNodeCap.cpp; also injected everywhere as MAX_NUM_NODES

namespace advui
{

namespace
{

// LovyanGFX wrapper for the embedded Cyrillic font — used for message text.
const lgfx::U8g2font cyrFont(u8g2_font_9x15_t_cyrillic);

int utf8Len(unsigned char c); // defined with the message/UTF-8 helpers below
int lineWidthEmotes(lgfx::LGFXBase *g, const char *s);
int printLineEmotes(lgfx::LGFXBase *g, int x, int y, const char *s, uint16_t color, int emojiDy = 0);

const char *nodeName(const meshtastic_NodeInfoLite *n)
{
    return n->long_name[0] ? n->long_name : n->short_name;
}

// True when every UTF-8 sequence in s is complete (NodeInfoLite short_name is
// only 4 usable bytes — a 2-hanzi short gets truncated mid-character on disk).
bool utf8Complete(const char *s)
{
    while (*s) {
        int l = utf8Len((unsigned char)*s);
        for (int i = 1; i < l; i++) {
            if (!s[i] || ((unsigned char)s[i] & 0xC0) != 0x80)
                return false;
        }
        s += l;
    }
    return true;
}

// How peer names render in the node list and chat headers (Settings → Device → Names).
enum NameStyle : uint8_t { NAME_SHORT = 0, NAME_LONG = 1, NAME_ID = 2 };
uint8_t g_nameStyle = NAME_SHORT;

// List / chat display name: Settings → Device → Names (default short).
// Falls back through the other forms when the preferred field is empty or a
// truncated mid-UTF-8 short (common for CJK in the 4-byte short_name slot).
const char *nodeListName(const meshtastic_NodeInfoLite *n)
{
    static char idBuf[12];
    if (!n)
        return "";
    if (g_nameStyle == NAME_ID) {
        snprintf(idBuf, sizeof(idBuf), "!%08x", (unsigned)n->num);
        return idBuf;
    }
    auto ok = [](const char *s) { return s && s[0] && utf8Complete(s); };
    if (g_nameStyle == NAME_LONG) {
        if (ok(n->long_name))
            return n->long_name;
        if (ok(n->short_name))
            return n->short_name;
        if (n->long_name[0])
            return n->long_name;
        if (n->short_name[0])
            return n->short_name;
    } else { // NAME_SHORT
        if (ok(n->short_name))
            return n->short_name;
        if (ok(n->long_name))
            return n->long_name;
        if (n->short_name[0])
            return n->short_name;
        if (n->long_name[0])
            return n->long_name;
    }
    snprintf(idBuf, sizeof(idBuf), "!%08x", (unsigned)n->num);
    return idBuf;
}

bool isFav(const meshtastic_NodeInfoLite *n)
{
    return n->bitfield & NODEINFO_BITFIELD_IS_FAVORITE_MASK;
}

// Case-insensitive substring match; empty needle matches everything.
bool ciContains(const char *hay, const char *needle)
{
    if (!needle || !needle[0])
        return true;
    for (const char *p = hay; *p; ++p) {
        const char *a = p;
        const char *b = needle;
        while (*a && *b && tolower((unsigned char)*a) == tolower((unsigned char)*b)) {
            ++a;
            ++b;
        }
        if (!*b)
            return true;
    }
    return false;
}

// Incoming text messages, kept in a small RAM ring (oldest overwritten). Enough
// to show a node's recent thread and to know who we've talked to for sorting.
// MSG_SENT = handed to the mesh as a broadcast (no per-recipient ack possible),
// distinct from MSG_DELIVERED which is an ack-confirmed DM.
enum MsgStatus : uint8_t { MSG_IN = 0, MSG_SENDING = 1, MSG_DELIVERED = 2, MSG_FAILED = 3, MSG_SENT = 4 };

struct Msg {
    uint32_t from;
    uint32_t to; // 0xFFFFFFFF = broadcast/channel, else a DM to that node
    uint32_t rxTime;
    uint32_t id;     // our packet id (outgoing only), to match the delivery ACK
    uint8_t status;  // MsgStatus
    uint8_t err;     // routing error code when status == MSG_FAILED
    uint8_t ch;      // channel index for broadcasts (to == 0xFFFFFFFF)
    bool read;
    char text[236]; // fits the 233-byte wire maximum (DATA_PAYLOAD_LEN) + NUL;
                    // 160 used to cut long Cyrillic messages mid-word
};

// Short names for meshtastic_Routing_Error, shown next to a failed message.
const char *errName(uint8_t e)
{
    switch (e) {
    case 1:
        return "no route";
    case 2:
        return "nak";
    case 3:
        return "timeout";
    case 4:
        return "no iface";
    case 5:
        return "no ack";
    case 6:
        return "no chan";
    case 7:
        return "too big";
    case 8:
        return "no resp";
    case 9:
        return "duty lim";
    case 12:
        return "pki fail";
    case 13:
        return "no pubkey";
    default:
        return "fail";
    }
}

// UI sound effects over the I2S codec (stock ExternalNotification beep is silenced).
// Distinct short RTTTL phrases; higher priority interrupts lower. Pumped from runOnce.
enum Sfx : uint8_t {
    SFX_KEY = 0,  // typing / backspace click
    SFX_NAV,      // arrows, Tab, favourites
    SFX_CONFIRM,  // Enter / open / apply
    SFX_CANCEL,   // Esc / dismiss
    SFX_SEND,     // outgoing message
    SFX_MSG,      // ordinary incoming message
    SFX_FAV,      // favourite incoming message
    SFX_BOOT,     // boot chime
    SFX_ERROR,    // send failed / destructive confirm
    SFX_ACK       // delivery ACK (green check)
};
constexpr int kSfxCount = SFX_ACK + 1;
constexpr uint16_t kSfxMaskAll = (uint16_t)((1u << kSfxCount) - 1);
// Bit i enabled = play Sfx i. Default all on; persisted in /advui_ui.bin.
uint16_t g_sfxMask = kSfxMaskAll;
// Master volume 0..10 → I2S gain 0.00..0.50. Default 4 = stock SetGain(0.2).
uint8_t g_sfxVol = 4;
uint32_t g_volToastMs = 0; // Chats list shows "Vol N/10" briefly after a nudge
const char *const kSfxLabels[kSfxCount] = {"Key click", "Navigate", "Confirm", "Cancel", "Send",
                                           "Message",   "Favourite", "Boot",    "Error",  "Ack"};

#ifdef HAS_I2S
// Priority: key/nav < confirm/cancel < send/error/ack < msg < fav < boot.
// A weaker sound never cuts off a stronger one still playing.
const uint8_t kSfxPri[] = {1, 1, 2, 2, 3, 4, 5, 6, 3, 3};
const char kSfxKey[] = "k:d=32,o=6,b=480:c";
const char kSfxNav[] = "n:d=32,o=5,b=420:e";
const char kSfxConfirm[] = "c:d=16,o=6,b=260:c,e";
const char kSfxCancel[] = "x:d=16,o=5,b=260:e,c";
const char kSfxSend[] = "s:d=16,o=6,b=280:g,b";
// Ordinary = stock Cardputer Mesh Kit ringtone (USERPREFS_RINGTONE_RTTTL) verbatim.
// Favourite = bright ascending lead-in, then the same ringtone, so it is clearly
// related but harder to miss.
const char kSfxMsg[] =
    "m:d=32,o=5,b=565:f6,p,f6,4p,p,f6,p,f6,2p,p,b6,p,b6,p,b6,p,b6,p,b,p,b,p,b,p,b,p,b,p,b,p,b,p,b,1p.,2p.,p";
const char kSfxFav[] =
    "f:d=32,o=5,b=565:c7,p,e7,p,g7,4p,f6,p,f6,4p,p,f6,p,f6,2p,p,b6,p,b6,p,b6,p,b6,p,b,p,b,p,b,p,b,p,b,p,b,p,b,p,b,1p.,2p.,p";
const char kSfxBoot[] = "b:d=8,o=5,b=150:c,e,g,c6";
const char kSfxError[] = "e:d=16,o=4,b=150:a,a";
const char kSfxAck[] = "a:d=32,o=6,b=360:e,a"; // short uptick when a DM is acked
const char *const kSfxTone[] = {kSfxKey, kSfxNav, kSfxConfirm, kSfxCancel, kSfxSend,
                                kSfxMsg, kSfxFav, kSfxBoot, kSfxError, kSfxAck};

bool g_sfxPlaying = false;
uint8_t g_sfxPri = 0;
// Message ringtone nag (stock ExternalNotification): keep replaying until
// nag_timeout elapses or the user presses a key. Default 15 s matches
// default_ringtone_nag_secs when USERPREFS_RINGTONE_NAG_SECS is unset.
uint32_t g_sfxNagUntil = 0;
Sfx g_sfxNagTone = SFX_MSG;
constexpr uint32_t kSfxNagSecs = 15;

// One keypress often calls playSfx twice (e.g. KEY then NAV on Del-filter,
// CONFIRM then SEND on Enter). Starting the codec twice in one event is the
// crackle. Batch inside handleKey and flush a single winner at the end.
bool g_sfxKeyBatch = false;
uint8_t g_sfxBatch = 0xff; // Sfx or 0xff = none
bool g_sfxBatchForce = false;
// Auto-repeat (held arrow/backspace) must not retrigger UI clicks — the gap
// between short beeps is the "顿顿" stutter. Latch until navHeld() clears.
bool g_sfxHoldLatch = false;

void saveUiCfg(); // defined with the other UI prefs loaders below
void scheduleUiCfgSave();
void flushUiCfgSave();

void beginKeySfxBatch()
{
    g_sfxKeyBatch = true;
    g_sfxBatch = 0xff;
    g_sfxBatchForce = false;
}

void endKeySfxBatch(); // plays the winner — defined after playSfx

void applySfxGain()
{
    if (!audioThread)
        return;
    // ESP8266Audio SetGain stores f*64 as uint8. The old linear map
    // (vol*0.05) put step 1 at ~0.05 → multiplier 3, so RTTTL samples crush
    // to a few LSBs and sound harsh/crackly. Keep a higher floor; vol 4 is
    // still near stock 0.2.
    float g = 0.f;
    if (g_sfxVol)
        g = 0.08f + (float)g_sfxVol * 0.042f; // 1≈0.12 … 4≈0.25 … 10≈0.50
    audioThread->setGain(g);
}

void stopSfxNag()
{
    if (!g_sfxNagUntil)
        return;
    g_sfxNagUntil = 0;
    // Stock ExternalNotification stops the ringtone on any input.
    if (g_sfxPlaying && audioThread) {
        audioThread->stop();
        g_sfxPlaying = false;
        g_sfxPri = 0;
    }
}

// CommPuter palette: G6=1568, C7=2093. ampScale 1.0 ≈ their start chime;
// ~0.35 matches their quieter incoming-message beep.
void playCommPuterSfx(Sfx s)
{
    using Seg = AudioThread::Seg;
    constexpr float G6 = AudioThread::kG6;
    constexpr float C7 = AudioThread::kC7;
    switch (s) {
    case SFX_KEY: {
        const Seg p[] = {{C7, 18}};
        audioThread->beginSinePhrase(p, 1, 0.45f);
        break;
    }
    case SFX_NAV: {
        const Seg p[] = {{G6, 22}};
        audioThread->beginSinePhrase(p, 1, 0.40f);
        break;
    }
    case SFX_CONFIRM: {
        const Seg p[] = {{G6, 28}, {C7, 36}};
        audioThread->beginSinePhrase(p, 2, 0.55f);
        break;
    }
    case SFX_CANCEL: {
        const Seg p[] = {{C7, 28}, {G6, 36}};
        audioThread->beginSinePhrase(p, 2, 0.50f);
        break;
    }
    case SFX_SEND: {
        const Seg p[] = {{G6, 24}, {0, 8}, {C7, 40}};
        audioThread->beginSinePhrase(p, 3, 0.55f);
        break;
    }
    case SFX_MSG: {
        // Scaled-down CommPuter notification two-tone.
        const Seg p[] = {{G6, 70}, {C7, 90}};
        audioThread->beginSinePhrase(p, 2, 0.35f);
        break;
    }
    case SFX_FAV: {
        const Seg p[] = {{G6, 50}, {C7, 50}, {C7, 70}};
        audioThread->beginSinePhrase(p, 3, 0.55f);
        break;
    }
    case SFX_BOOT: {
        // CommPuter start chime proportions, shortened for boot splash.
        const Seg p[] = {{G6, 90}, {C7, 110}};
        audioThread->beginSinePhrase(p, 2, 0.85f);
        break;
    }
    case SFX_ERROR: {
        const Seg p[] = {{G6, 40}, {0, 20}, {G6, 50}};
        audioThread->beginSinePhrase(p, 3, 0.45f);
        break;
    }
    case SFX_ACK: {
        const Seg p[] = {{G6, 16}, {C7, 28}};
        audioThread->beginSinePhrase(p, 2, 0.50f);
        break;
    }
    default:
        break;
    }
}

void playSfx(Sfx s, bool force = false)
{
    if (!audioThread || s >= kSfxCount)
        return;
    if (!force && !(g_sfxMask & (1u << s)))
        return; // disabled in Settings → Sound
    if (!g_sfxVol)
        return; // muted
    uint8_t pri = kSfxPri[s];

    // Coalesce: keep the highest-priority tone for this keypress.
    // Same priority: KEY loses to everything else (NAV after KEY wins).
    if (g_sfxKeyBatch) {
        if (g_sfxBatch < kSfxCount) {
            uint8_t op = kSfxPri[g_sfxBatch];
            if (pri < op)
                return;
            if (pri == op) {
                if (s == SFX_KEY)
                    return;
                if (g_sfxBatch != SFX_KEY)
                    return; // keep the first non-KEY at this tier
            }
        }
        g_sfxBatch = (uint8_t)s;
        if (force)
            g_sfxBatchForce = true;
        return;
    }

    // Held arrow/backspace auto-repeats: one click per hold, not one per repeat.
    if (!force && (s == SFX_KEY || s == SFX_NAV)) {
        if (g_sfxHoldLatch)
            return;
        g_sfxHoldLatch = true;
    }

    if (g_sfxPlaying) {
        if (pri < g_sfxPri)
            return; // let the louder alert finish
        // Key/nav never cut into an in-progress tone.
        if (pri <= 1)
            return;
        if (pri == g_sfxPri)
            return;
    }
    applySfxGain();
    audioThread->stop();
    playCommPuterSfx(s);
    g_sfxPlaying = true;
    g_sfxPri = pri;
    // Incoming message tones nag like stock ExternalNotification (replay until timeout).
    if (s == SFX_MSG || s == SFX_FAV) {
        g_sfxNagTone = s;
        g_sfxNagUntil = millis() + kSfxNagSecs * 1000u;
    }
}

void endKeySfxBatch()
{
    g_sfxKeyBatch = false;
    if (g_sfxBatch >= kSfxCount)
        return;
    Sfx s = (Sfx)g_sfxBatch;
    bool force = g_sfxBatchForce;
    g_sfxBatch = 0xff;
    g_sfxBatchForce = false;
    playSfx(s, force);
}

void nudgeSfxVol(int delta)
{
    int v = (int)g_sfxVol + delta;
    if (v < 0)
        v = 0;
    if (v > 10)
        v = 10;
    g_sfxVol = (uint8_t)v;
    applySfxGain();
    scheduleUiCfgSave(); // don't hit LittleFS on every Ctrl+, tick
    g_volToastMs = millis();
    if (g_sfxVol)
        playSfx(SFX_NAV, true); // preview the new level (does not arm nag)
}
#else
void applySfxGain() {}
void stopSfxNag() {}
void nudgeSfxVol(int) {}
void playSfx(Sfx, bool = false) {}
void beginKeySfxBatch() {}
void endKeySfxBatch() {}
#endif

constexpr int kMaxMsgs = 32; // shared across all conversations; DMs are protected by the
                             // channel-first eviction (addMsg), not by size, so this stays small
                             // to keep the heap margin — a connected phone + BLE runs it thin
constexpr int kNumSettings = 35;

// The Settings menu is two-level: the top lists sections (plus WiFi/MQTT/Radio/Sound
// as direct entries); a section lists indices into the flat item table.
const uint8_t kSecNode[] = {0, 1};
const uint8_t kSecLora[] = {2, 3, 4, 5, 6, 7, 8, 9};
const uint8_t kSecPosition[] = {17, 24, 25, 26};
const uint8_t kSecChannels[] = {20, 21, 22, 23};
const uint8_t kSecBluetooth[] = {27};
const uint8_t kSecPower[] = {28, 29};
const uint8_t kSecDevice[] = {10, 16, 18, 34, 13, 15, 30, 31, 32};
constexpr int kTopCount = 12;
const uint8_t kModFields[] = {
#if !MESHTASTIC_EXCLUDE_NEIGHBORINFO
    0, 1,
#endif
#if !MESHTASTIC_EXCLUDE_EXTERNALNOTIFICATION
    2, 3,
#endif
    4, 5};
constexpr int kModCount = sizeof(kModFields) / sizeof(kModFields[0]);

const uint8_t *secItems(int sec, int &count)
{
    switch (sec) {
    case 0: count = sizeof(kSecNode); return kSecNode;
    case 1: count = sizeof(kSecLora); return kSecLora;
    case 2: count = sizeof(kSecPosition); return kSecPosition;
    case 3: count = sizeof(kSecChannels); return kSecChannels;
    case 4: count = sizeof(kSecBluetooth); return kSecBluetooth;
    case 5: count = sizeof(kSecPower); return kSecPower;
    default: count = sizeof(kSecDevice); return kSecDevice;
    }
}
Msg g_msgs[kMaxMsgs];
int g_msgCount = 0;         // populated slots (grows to kMaxMsgs)
bool g_msgsDirty = false;   // ring changed since the last flash save
uint32_t g_lastSaveMs = 0;  // when we last wrote the ring to flash

// Parallel to g_msgs: the packet id this slot's message replies to (0 = not a reply).
// A separate array so the Msg layout (and the saved-file magic) stays unchanged.
uint32_t g_msgReply[kMaxMsgs];

// Real epochs start past this; anything below is "the clock wasn't set". The
// range doubles as storage for clockless arrivals: they are stamped with the
// UPTIME second instead, and backfilled to real time once the clock syncs
// (see the transition check in runOnce). Uptime stamps from a previous boot
// can't be recovered (the powered-off gap is unknowable) and load as 0.
constexpr uint32_t kValidEpoch = 1600000000u;

void histAppend(const Msg &m, uint32_t replyId); // eviction victims go to the flash archive

void addMsg(uint32_t from, uint32_t to, uint8_t ch, uint32_t rxTime, bool unread, const char *text, uint32_t id,
           uint8_t status, uint32_t replyId = 0)
{
    if (id) // a loopback copy of a message we already hold (e.g. our own send
        for (int i = 0; i < g_msgCount; i++)
            if (g_msgs[i].id == id)
                return;
    if (rxTime < kValidEpoch) {
        // The engine quality-gates rx_time, so it hands us 0 even when the system
        // clock is actually fine (it survives soft resets). Prefer the live clock;
        // only truly clockless arrivals fall back to the uptime moment.
        uint32_t now = getTime(false);
        rxTime = now >= kValidEpoch ? now : millis() / 1000 + 1;
    }
    // The ring is a compact chronological array (index 0 = oldest). When it's full
    // we evict the oldest CHANNEL broadcast, not the oldest message — so a busy
    // channel can never push a quiet DM thread out. Only when there are no
    // broadcasts left (an all-DM ring) do we drop the oldest DM.
    int slot;
    if (g_msgCount < kMaxMsgs) {
        slot = g_msgCount++;
    } else {
        // Victim tiers: trim conversations before erasing them. A conversation's
        // NEWEST message is what keeps it on the Chats list (and previews it), so
        // it goes last: (1) an old broadcast with a newer same-channel message,
        // (2) an old DM with a newer same-peer message, (3) any broadcast,
        // (4) anything. Evicted content stays readable via the flash archive.
        auto samePair = [](const Msg &a, const Msg &b) {
            if ((a.to == NODENUM_BROADCAST) != (b.to == NODENUM_BROADCAST))
                return false;
            if (a.to == NODENUM_BROADCAST)
                return a.ch == b.ch;
            return (a.from == b.from && a.to == b.to) || (a.from == b.to && a.to == b.from);
        };
        auto hasNewer = [&](int i) {
            for (int j = i + 1; j < g_msgCount; j++)
                if (samePair(g_msgs[i], g_msgs[j]))
                    return true;
            return false;
        };
        int victim = -1;
        for (int pass = 0; pass < 4 && victim < 0; pass++)
            for (int i = 0; i < g_msgCount; i++) {
                bool bcast = g_msgs[i].to == NODENUM_BROADCAST;
                bool ok = pass == 0   ? (bcast && hasNewer(i))
                          : pass == 1 ? (!bcast && hasNewer(i))
                          : pass == 2 ? bcast
                                      : true;
                if (ok) {
                    victim = i;
                    break;
                }
            }
        histAppend(g_msgs[victim], g_msgReply[victim]); // evicted, not gone: pageable in the thread view
        int tail = g_msgCount - 1 - victim;
        memmove(&g_msgs[victim], &g_msgs[victim + 1], tail * sizeof(Msg));
        memmove(&g_msgReply[victim], &g_msgReply[victim + 1], tail * sizeof(uint32_t));
        slot = g_msgCount - 1;
    }
    g_msgReply[slot] = replyId;
    Msg &m = g_msgs[slot];
    m.from = from;
    m.to = to;
    m.ch = ch;
    m.rxTime = rxTime;
    m.id = id;
    m.status = status;
    m.err = 0;
    m.read = !unread;
    strncpy(m.text, text, sizeof(m.text) - 1);
    m.text[sizeof(m.text) - 1] = 0;
    g_msgsDirty = true;
}

// Mark the sent message whose id matches an incoming ACK/routing response.
// Skip MSG_IN: incoming messages now carry their sender's packet id (for reactions),
// and a random id collision must not flip their status.
void ackMsg(uint32_t reqId, uint8_t status, uint8_t err)
{
    for (int i = 0; i < g_msgCount; i++)
        if (g_msgs[i].id == reqId && g_msgs[i].id != 0 && g_msgs[i].status != MSG_IN) {
            g_msgs[i].status = status;
            g_msgs[i].err = err;
            g_msgsDirty = true;
            if (status == MSG_FAILED)
                playSfx(SFX_ERROR);
            else if (status == MSG_DELIVERED)
                playSfx(SFX_ACK);
            return;
        }
}

// --- Reactions (tapback) --------------------------------------------------------
// A reaction is a TEXT_MESSAGE_APP packet with emoji=1 and reply_id = the target
// message's packet id (same wire format the phone apps use). We keep them in their
// own small ring, attached to messages by id at render time.
struct Reaction {
    uint32_t msgId; // packet id of the message reacted to
    uint32_t from;
    char label[9]; // UTF-8 emoji sequence
};
constexpr int kMaxReacts = 32;
Reaction g_reacts[kMaxReacts];
int g_reactCount = 0;
int g_reactNext = 0;

void addReaction(uint32_t msgId, uint32_t from, const char *label)
{
    LOG_INFO("advui: reaction msgId=0x%08x from=0x%08x %s", (unsigned)msgId, (unsigned)from, label);
    for (int i = 0; i < g_reactCount; i++)
        if (g_reacts[i].msgId == msgId && g_reacts[i].from == from) { // replace their previous one
            strncpy(g_reacts[i].label, label, sizeof(g_reacts[i].label) - 1);
            g_reacts[i].label[sizeof(g_reacts[i].label) - 1] = 0;
            g_msgsDirty = true;
            return;
        }
    Reaction &r = g_reacts[g_reactNext];
    r.msgId = msgId;
    r.from = from;
    strncpy(r.label, label, sizeof(r.label) - 1);
    r.label[sizeof(r.label) - 1] = 0;
    g_reactNext = (g_reactNext + 1) % kMaxReacts;
    if (g_reactCount < kMaxReacts)
        g_reactCount++;
    g_msgsDirty = true;
}

// The quick-reaction strip (labels must exist in graphics::emotes[]).
const char *kQuickReacts[6] = {"\U0001F44D", "\U0001F44E", "\U00002764\U0000FE0F",
                               "\U0001F602", "\U00002753", "\U0001F525"};

int unreadCount()
{
    int c = 0;
    for (int i = 0; i < g_msgCount; i++)
        if (!g_msgs[i].read)
            c++;
    return c;
}

// Marks the DM thread with this node read. Only DMs: the node's channel broadcasts
// belong to the channel thread (same filter as hasUnreadFrom — marking them here
// silently killed the channel's unread state and its first-unread jump).
void markReadFrom(uint32_t nodeNum)
{
    for (int i = 0; i < g_msgCount; i++)
        if (g_msgs[i].from == nodeNum && g_msgs[i].to != NODENUM_BROADCAST && !g_msgs[i].read) {
            g_msgs[i].read = true;
            g_msgsDirty = true;
        }
}

// True if there's an unread message from this node (drives the envelope marker).
bool hasUnreadFrom(uint32_t nodeNum)
{
    for (int i = 0; i < g_msgCount; i++)
        if (g_msgs[i].from == nodeNum && g_msgs[i].to != NODENUM_BROADCAST && !g_msgs[i].read)
            return true;
    return false;
}

// Channel favourites are our own state (Meshtastic channels carry no favourite flag).
uint8_t g_favChannels = 0; // bitmask, bit i set = channel i favourited
bool chanFav(int i) { return g_favChannels & (1u << i); }

// User-set UTC offset (minutes) for message timestamps; the device has no GPS/tz.
int32_t g_utcOffsetMin = 0;

// Node-list sort mode (kSortOpts value), persisted in its own one-byte file so
// the message-file header stays format-frozen. Load/save live further down,
// after the option table that bounds the value.
uint8_t g_nodeSort = 1; // default: Last heard (kSortOpts index 1)
uint8_t g_nodeFilter = 0; // kFilterOpts value — All / Online / LoRa / …
const char *kUiCfgPath = "/advui_ui.bin";
void saveUiCfg(); // defined after the option tables it persists
int32_t g_screenOffSec = 300; // screen auto-off timeout; 0 = never

enum InputMode : uint8_t {
    INPUT_EN = 0,
    INPUT_RU = 1,
    INPUT_PY = 2,
    INPUT_SP = 3,
};

// Input layer mode (Fn+L cycles EN -> RU -> PY -> SP), persisted with messages.
InputMode g_inputMode = INPUT_EN;
inline bool inputIsRu() { return g_inputMode == INPUT_RU; }
inline bool inputIsZh() { return g_inputMode == INPUT_PY || g_inputMode == INPUT_SP; }
const char *inputModeTag()
{
    switch (g_inputMode) {
    case INPUT_RU: return "RU";
    case INPUT_PY: return "PY";
    case INPUT_SP: return "SP";
    default: return "EN";
    }
}
void cycleInputMode() { g_inputMode = (InputMode)(((uint8_t)g_inputMode + 1) % 4); }

// --- Radio mode (onboard / BLE companion), its own tiny file -------------------
constexpr uint32_t kRadioMagic = 0x41565231; // "AVR1"
const char *kRadioPath = "/advui_radio.bin";
bool g_radioCompanion = false;
char g_peerAddr[18] = {0}; // paired companion node (empty = not chosen yet)
char g_peerName[24] = {0};
uint8_t g_peerType = 0;    // its BLE address type (public/random) — needed to connect

void saveRadioCfg()
{
    auto f = FSCom.open(kRadioPath, FILE_O_WRITE);
    if (!f)
        return;
    uint32_t magic = kRadioMagic;
    uint8_t mode = g_radioCompanion ? 1 : 0;
    f.write((const uint8_t *)&magic, sizeof(magic));
    f.write(&mode, 1);
    f.write((const uint8_t *)g_peerAddr, sizeof(g_peerAddr));
    f.write((const uint8_t *)g_peerName, sizeof(g_peerName));
    f.write(&g_peerType, 1); // optional tail
    f.close();
}

// Crash guard for the companion link: the flag file exists while a connect attempt
// is in flight. If we boot and it's still there, the last attempt took the device
// down — skip the boot auto-connect so a crash can't loop, and go to the scan.
const char *kBleAttemptPath = "/advui_bleatt";

void bleAttemptMark()
{
    auto f = FSCom.open(kBleAttemptPath, FILE_O_WRITE);
    if (f) {
        uint8_t one = 1;
        f.write(&one, 1);
        f.close();
    }
}

void bleAttemptClear()
{
    FSCom.remove(kBleAttemptPath);
}

bool bleAttemptPending()
{
    auto f = FSCom.open(kBleAttemptPath, FILE_O_READ);
    if (f) {
        f.close();
        return true;
    }
    return false;
}

// --- Mesh-state abstraction: local engine vs companion link ---------------------
// In companion mode the radio lives in another node; the UI reads mesh state from
// the BLE config stream (g_compNodes/g_compChans) instead of the local nodeDB.

uint32_t myNodeNum()
{
    if (g_radioCompanion)
        return g_linkMyNode;
    return nodeDB ? nodeDB->getNodeNum() : 0;
}

// Synthesizes a NodeInfoLite view of a companion node so the existing row/name
// rendering keeps working unchanged. Sequential use only (one shared temp).
meshtastic_NodeInfoLite *compSynth(const CompNode &c)
{
    static meshtastic_NodeInfoLite tmp;
    memset(&tmp, 0, sizeof(tmp));
    tmp.num = c.num;
    tmp.snr = c.snr;
    tmp.last_heard = c.lastHeard;
    tmp.has_hops_away = c.hops != 255;
    tmp.hops_away = c.hops == 255 ? 0 : c.hops;
    snprintf(tmp.short_name, sizeof(tmp.short_name), "%s", c.shortName);
    snprintf(tmp.long_name, sizeof(tmp.long_name), "%s", c.longName);
    tmp.bitfield = 1 << 5; // NODEINFO_BITFIELD_HAS_USER: names are valid
    return &tmp;
}

meshtastic_NodeInfoLite *nodeByNum(uint32_t num)
{
    if (g_radioCompanion) {
        for (int i = 0; i < g_compNodeCount; i++)
            if (g_compNodes[i].num == num)
                return compSynth(g_compNodes[i]);
        return nullptr;
    }
    return nodeDB ? nodeDB->getMeshNode(num) : nullptr;
}

meshtastic_NodeInfoLite *nodeAt(uint16_t idx) // idx from filtered[]
{
    if (g_radioCompanion)
        return idx < (uint16_t)g_compNodeCount ? compSynth(g_compNodes[idx]) : nullptr;
    return nodeDB ? nodeDB->getMeshNodeByIndex(idx) : nullptr;
}

const char *presetName(meshtastic_Config_LoRaConfig_ModemPreset p); // defined below

const char *chanName(int i)
{
    if (g_radioCompanion) {
        if (g_compChans[i].has_settings && g_compChans[i].settings.name[0])
            return g_compChans[i].settings.name;
        // blank primary channel displays the modem preset, like stock does
        if (g_compChans[i].role == meshtastic_Channel_Role_PRIMARY)
            return presetName((meshtastic_Config_LoRaConfig_ModemPreset)g_compPreset);
        return "?";
    }
    return channels.getName(i);
}

bool chanEnabled(int i)
{
    if (g_radioCompanion)
        return g_compChans[i].role != meshtastic_Channel_Role_DISABLED;
    return channels.getByIndex(i).role != meshtastic_Channel_Role_DISABLED;
}

// Tiny Bluetooth rune for the companion-link indicator (green/yellow/red by state).
void drawBtGlyph(lgfx::LGFXBase *g, int x, int y, uint16_t color)
{
    g->drawFastVLine(x + 3, y, 9, color);
    g->drawLine(x + 3, y, x + 6, y + 2, color);
    g->drawLine(x + 6, y + 2, x, y + 6, color);
    g->drawLine(x + 3, y + 8, x + 6, y + 6, color);
    g->drawLine(x + 6, y + 6, x, y + 2, color);
}

// Charging bolt, drawn scanline by scanline so the zigzag is exact at this size:
// the upper stroke falls to the left, the waist juts back out, the lower stroke
// falls again to the point. 5x7, sitting level with the header text.
void drawBoltGlyph(lgfx::LGFXBase *g, int x, int y, uint16_t color)
{
    static const uint8_t kRows[][2] = {// {first pixel, width} per row
                                       {3, 2}, {2, 2}, {1, 2}, {0, 5}, {2, 2}, {1, 2}, {0, 2}};
    for (size_t i = 0; i < sizeof(kRows) / sizeof(kRows[0]); i++)
        g->drawFastHLine(x + kRows[i][0], y + (int)i, kRows[i][1], color);
}

// Compact GPS readout for the header, right-aligned ending at `right` (sits just
// left of the battery / charge bolt — the USB-power end of the Cardputer).
// Hidden when GPS is off/absent. Returns the pixel width used (0 if nothing drawn).
int drawGpsStatus(lgfx::LGFXBase *g, int right, int y)
{
#if defined(HAS_GPS) && !MESHTASTIC_EXCLUDE_GPS
    if (config.position.gps_mode == meshtastic_Config_PositionConfig_GpsMode_DISABLED ||
        config.position.gps_mode == meshtastic_Config_PositionConfig_GpsMode_NOT_PRESENT)
        return 0;
    char buf[10];
    uint16_t col;
    if (config.position.fixed_position) {
        strcpy(buf, "Fix");
        col = 0x07FF; // cyan: fixed position, no live fix needed
    } else if (!gpsStatus || !gpsStatus->getIsConnected()) {
        strcpy(buf, "GPS?");
        col = 0x8410; // gray: module quiet / not talking
    } else if (!gpsStatus->getHasLock()) {
        strcpy(buf, "GPS");
        col = 0xFFE0; // yellow: searching
    } else {
        snprintf(buf, sizeof(buf), "%usat", (unsigned)gpsStatus->getNumSatellites());
        col = 0x07E0; // green: locked
    }
    int tw = g->textWidth(buf);
    g->setTextColor(col);
    g->setCursor(right - tw, y);
    g->print(buf);
    return tw;
#else
    (void)g;
    (void)right;
    (void)y;
    return 0;
#endif
}

uint16_t linkColor()
{
    switch (g_linkState) {
    case BLE_CONNECTED: return 0x07E0;               // green
    case BLE_CONNECTING:
    case BLE_PAIRING:   return 0xFFE0;               // yellow: in progress
    default:            return 0xF800;               // red: no link
    }
}

void loadRadioCfg()
{
    auto f = FSCom.open(kRadioPath, FILE_O_READ);
    if (!f)
        return;
    uint32_t magic = 0;
    uint8_t mode = 0;
    f.read((uint8_t *)&magic, sizeof(magic));
    f.read(&mode, 1);
    f.read((uint8_t *)g_peerAddr, sizeof(g_peerAddr));
    size_t n = f.read((uint8_t *)g_peerName, sizeof(g_peerName));
    f.read(&g_peerType, 1); // optional tail (0 for older files)
    f.close();
    if (magic != kRadioMagic || n != sizeof(g_peerName)) {
        g_peerAddr[0] = 0;
        g_peerName[0] = 0;
        return;
    }
    g_radioCompanion = mode == 1;
    g_peerAddr[sizeof(g_peerAddr) - 1] = 0;
    g_peerName[sizeof(g_peerName) - 1] = 0;
}

#ifdef HAS_NEOPIXEL
// Notification LED (single onboard RGB on NEOPIXEL_DATA). We drive it with the core's
// stateless rgbLedWrite() (shares the core RMT manager with the stock ambient thread,
// so no begin()/channel conflict). A brief flash on incoming messages, cleared in runOnce.
uint32_t g_ledOffMs = 0;
void flashLed(uint8_t r, uint8_t g, uint8_t b)
{
    rgbLedWrite(NEOPIXEL_DATA, r, g, b);
    g_ledOffMs = millis() + 400;
}
#endif

// Unread on a channel = an unread broadcast we received on that channel index.
bool hasUnreadChannel(int chIdx)
{
    for (int i = 0; i < g_msgCount; i++)
        if (g_msgs[i].to == NODENUM_BROADCAST && g_msgs[i].ch == chIdx && !g_msgs[i].read)
            return true;
    return false;
}

void markReadChannel(int chIdx)
{
    for (int i = 0; i < g_msgCount; i++)
        if (g_msgs[i].to == NODENUM_BROADCAST && g_msgs[i].ch == chIdx && !g_msgs[i].read) {
            g_msgs[i].read = true;
            g_msgsDirty = true;
        }
}

// Persist the message ring (with delivery status + read flags) to flash, so a
// reboot keeps the conversation. Written debounced from runOnce.
constexpr uint32_t kMsgMagic = 0x41565334;   // "AVS4" — count-based, independent of kMaxMsgs
constexpr uint32_t kMsgMagicV3 = 0x41565333; // "AVS3" — the 160-byte-text Msg layout, migrated on load

// The pre-v0.4.8 Msg layout (text[160]); V3 files and V1 archives hold these.
struct MsgV3 {
    uint32_t from;
    uint32_t to;
    uint32_t rxTime;
    uint32_t id;
    uint8_t status;
    uint8_t err;
    uint8_t ch;
    bool read;
    char text[160];
};

void msgFromV3(Msg &out, const MsgV3 &in)
{
    out.from = in.from;
    out.to = in.to;
    out.rxTime = in.rxTime;
    out.id = in.id;
    out.status = in.status;
    out.err = in.err;
    out.ch = in.ch;
    out.read = in.read;
    memcpy(out.text, in.text, sizeof(in.text));
    out.text[sizeof(in.text)] = 0;
}
const char *kMsgPath = "/advui_msgs.bin";

// The message ring is a circular buffer; iterate it oldest-first (matches the
// chronological order the loaders write/read).
static int ringIdx(int i, int count, int next, int cap) { return count == cap ? (next + i) % cap : i; }

void saveMsgs()
{
    auto f = FSCom.open(kMsgPath, FILE_O_WRITE);
    if (!f)
        return;
    // Count-based layout: only the populated messages are written, oldest-first,
    // so the file size tracks history depth, not kMaxMsgs — growing the ring in a
    // future build keeps loading old saves (and vice-versa).
    uint32_t magic = kMsgMagic;
    int32_t cnt = g_msgCount;
    uint8_t inMode = (uint8_t)g_inputMode, rc = (uint8_t)g_reactCount;
    f.write((const uint8_t *)&magic, sizeof(magic));
    f.write((const uint8_t *)&cnt, sizeof(cnt));
    f.write((const uint8_t *)&g_favChannels, sizeof(g_favChannels));
    f.write((const uint8_t *)&g_utcOffsetMin, sizeof(g_utcOffsetMin));
    f.write((const uint8_t *)&g_screenOffSec, sizeof(g_screenOffSec));
    f.write(&inMode, 1);
    f.write(&rc, 1);
    for (int i = 0; i < g_msgCount; i++) {
        f.write((const uint8_t *)&g_msgs[i], sizeof(Msg));
        f.write((const uint8_t *)&g_msgReply[i], sizeof(uint32_t));
    }
    for (int i = 0; i < g_reactCount; i++) {
        int idx = ringIdx(i, g_reactCount, g_reactNext, kMaxReacts);
        f.write((const uint8_t *)&g_reacts[idx], sizeof(Reaction));
    }
    f.close();
}

// AVS3: the current count-based format. Messages/reactions were written
// oldest-first; keep the newest kMaxMsgs / kMaxReacts if an older, bigger save
// ever holds more than this build's ring.
static bool loadMsgsV4(File &f, bool v3)
{
    int32_t cnt = 0, off = 0, so = 0;
    uint8_t inMode = 0, rc = 0;
    if (f.read((uint8_t *)&cnt, 4) != 4 || cnt < 0)
        return false;
    f.read((uint8_t *)&g_favChannels, sizeof(g_favChannels));
    f.read((uint8_t *)&off, 4);
    f.read((uint8_t *)&so, 4);
    f.read(&inMode, 1);
    f.read(&rc, 1);

    // Same count-based format either way; a V3 file just holds the smaller
    // pre-v0.4.8 records, widened as they're read.
    size_t msz = v3 ? sizeof(MsgV3) : sizeof(Msg);
    int mskip = cnt > kMaxMsgs ? cnt - kMaxMsgs : 0;
    for (int i = 0; i < mskip; i++) { // discard the oldest overflow
        MsgV3 t;
        uint32_t r;
        if (f.read((uint8_t *)&t, msz) != (int)msz)
            return false;
        f.read((uint8_t *)&r, 4);
    }
    int mkeep = cnt - mskip;
    for (int i = 0; i < mkeep; i++) {
        bool ok;
        if (v3) {
            MsgV3 t;
            ok = f.read((uint8_t *)&t, sizeof(t)) == (int)sizeof(t);
            if (ok)
                msgFromV3(g_msgs[i], t);
        } else {
            ok = f.read((uint8_t *)&g_msgs[i], sizeof(Msg)) == (int)sizeof(Msg);
        }
        if (!ok)
            return false;
        if (f.read((uint8_t *)&g_msgReply[i], 4) != 4)
            g_msgReply[i] = 0;
    }
    g_msgCount = mkeep;

    int rkeep = rc > kMaxReacts ? kMaxReacts : rc;
    for (int i = 0; i < rc - rkeep; i++) {
        Reaction t;
        f.read((uint8_t *)&t, sizeof(Reaction));
    }
    int got = 0;
    for (int i = 0; i < rkeep; i++)
        if (f.read((uint8_t *)&g_reacts[i], sizeof(Reaction)) == (int)sizeof(Reaction))
            got++;
    g_reactCount = got;
    g_reactNext = got % kMaxReacts;

    g_utcOffsetMin = off;
    if (inMode <= INPUT_SP)
        g_inputMode = (InputMode)inMode;
    else
        g_inputMode = inMode ? INPUT_RU : INPUT_EN; // backward safety for legacy booleans
    if (so == 0 || (so >= 15 && so <= 3600))
        g_screenOffSec = so;
    return true;
}

void loadMsgs()
{
    auto f = FSCom.open(kMsgPath, FILE_O_READ);
    if (!f)
        return;
    uint32_t magic = 0;
    f.read((uint8_t *)&magic, sizeof(magic));
    if (magic == kMsgMagic)
        loadMsgsV4(f, false);
    else if (magic == kMsgMagicV3)
        loadMsgsV4(f, true); // pre-v0.4.8 records widen on the way in
    f.close();

    uint32_t me = myNodeNum();
    for (int i = 0; i < g_msgCount; i++) {
        // an outgoing DM still "sending" before the reboot can't get its ACK now
        if (g_msgs[i].status == MSG_SENDING)
            g_msgs[i].status = MSG_FAILED;
        // upgrade our own channel sends saved before MSG_SENT existed
        else if (g_msgs[i].status == MSG_IN && me && g_msgs[i].from == me && g_msgs[i].to == NODENUM_BROADCAST)
            g_msgs[i].status = MSG_SENT;
        // an uptime stamp from a previous boot: the powered-off gap is unknowable,
        // so the arrival time is permanently lost — 0 keeps it blank, not backfilled
        if (g_msgs[i].rxTime < kValidEpoch)
            g_msgs[i].rxTime = 0;
    }
}

// Evicted-message archive on the internal LittleFS. The RAM ring stays the
// small live window; eviction victims are appended here and the thread view
// pages back into them (16 at a time, a static staging buffer). Fixed
// 184-byte records — Msg + reply id — oldest first behind an "AVH1" magic;
// the newest kHistCap records are kept, compacting once the tail overgrows.
// Internal flash shares no bus with the LoRa cap, so paging can't stall RX.
const char *kHistPath = "/advui_hist.bin";
const char *kHistTmp = "/advui_hist.tmp";
constexpr uint32_t kHistMagic = 0x32485641;   // "AVH2"
constexpr uint32_t kHistMagicV1 = 0x31485641; // "AVH1" — pre-v0.4.8 records, migrated in place
struct HistRec {
    Msg m;
    uint32_t rid;
};
constexpr int kHistRec = (int)sizeof(HistRec); // Msg (256, no tail padding) + reply id
constexpr int kHistCap = 256;
constexpr int kHistSlack = 64;
constexpr int kHistWin = 8;   // staged slice size — RAM is precious on this board,
                              // so the window is small and slides often instead
constexpr int kHistSlide = 4; // half the slice: the anchor message survives every restage
// Lazily allocated on the first scroll into history: cardless-of-history users
// (and the tight boot window) never pay the ~1.5 KB. Kept once allocated.
Msg *g_arch = nullptr;
uint32_t *g_archReply = nullptr;
int g_histTotal = -1; // records on disk; -1 = not read yet

bool histStagingReady()
{
    if (g_arch)
        return true;
    g_arch = (Msg *)calloc(kHistWin, sizeof(Msg));
    g_archReply = (uint32_t *)calloc(kHistWin, sizeof(uint32_t));
    if (!g_arch || !g_archReply) { // heap too tight right now: history waits, UI lives
        free(g_arch);
        free(g_archReply);
        g_arch = nullptr;
        g_archReply = nullptr;
        return false;
    }
    return true;
}

void histMigrateV1(); // widen pre-v0.4.8 archive records once

int histTotal()
{
    if (g_histTotal >= 0)
        return g_histTotal;
    g_histTotal = 0;
    auto f = FSCom.open(kHistPath, FILE_O_READ);
    if (f) {
        uint32_t magic = 0;
        bool got = f.read((uint8_t *)&magic, 4) == 4;
        bool ok = got && magic == kHistMagic;
        bool v1 = got && magic == kHistMagicV1;
        if (ok)
            g_histTotal = (int)((f.size() - 4) / kHistRec);
        f.close();
        if (v1)
            histMigrateV1(); // sets g_histTotal itself
        else if (!ok)
            FSCom.remove(kHistPath); // unknown leftovers: start clean
    }
    return g_histTotal;
}

// One-shot: rewrite an AVH1 archive (MsgV3-sized records) into the current layout.
void histMigrateV1()
{
    auto in = FSCom.open(kHistPath, FILE_O_READ);
    if (!in)
        return;
    auto out = FSCom.open(kHistTmp, FILE_O_WRITE);
    if (!out) {
        in.close();
        return;
    }
    out.write((const uint8_t *)&kHistMagic, 4);
    in.seek(4);
    MsgV3 om;
    uint32_t rid;
    int kept = 0;
    while (in.read((uint8_t *)&om, sizeof(om)) == (int)sizeof(om) && in.read((uint8_t *)&rid, 4) == 4 &&
           kept < kHistCap) {
        HistRec rec;
        msgFromV3(rec.m, om);
        rec.rid = rid;
        out.write((const uint8_t *)&rec, sizeof(rec));
        kept++;
    }
    in.close();
    out.close();
    FSCom.remove(kHistPath);
    renameFile(kHistTmp, kHistPath);
    g_histTotal = kept;
}

bool histMatch(const Msg &m, bool isChan, uint8_t ch, uint32_t node)
{
    return isChan ? (m.to == NODENUM_BROADCAST && m.ch == ch)
                  : (m.to != NODENUM_BROADCAST && (m.from == node || m.to == node));
}

void histCompact()
{
    auto in = FSCom.open(kHistPath, FILE_O_READ);
    if (!in)
        return;
    auto out = FSCom.open(kHistTmp, FILE_O_WRITE);
    if (!out) {
        in.close();
        return;
    }
    out.write((const uint8_t *)&kHistMagic, 4);
    in.seek(4 + (uint32_t)(g_histTotal - kHistCap) * kHistRec);
    HistRec rec;
    int kept = 0;
    while (in.read((uint8_t *)&rec, kHistRec) == kHistRec && kept < kHistCap) {
        out.write((const uint8_t *)&rec, kHistRec);
        kept++;
    }
    in.close();
    out.close();
    FSCom.remove(kHistPath);
    renameFile(kHistTmp, kHistPath);
    g_histTotal = kept;
}

void histAppend(const Msg &m, uint32_t replyId)
{
    bool fresh = histTotal() == 0;
    auto f = FSCom.open(kHistPath, fresh ? FILE_O_WRITE : "a");
    if (!f)
        return;
    if (fresh)
        f.write((const uint8_t *)&kHistMagic, 4);
    Msg rec = m;
    rec.read = true; // history is read by definition
    if (rec.rxTime < kValidEpoch)
        rec.rxTime = 0; // an uptime stamp is meaningless once archived: honest blank
    f.write((const uint8_t *)&rec, sizeof(rec));
    f.write((const uint8_t *)&replyId, 4);
    f.close();
    if (++g_histTotal >= kHistCap + kHistSlack)
        histCompact();
}

int histCountFor(bool isChan, uint8_t ch, uint32_t node)
{
    int total = histTotal(), n = 0;
    if (!total)
        return 0;
    auto f = FSCom.open(kHistPath, FILE_O_READ);
    if (!f)
        return 0;
    f.seek(4);
    Msg m;
    for (int i = 0; i < total; i++) {
        if (f.read((uint8_t *)&m, sizeof(m)) != (int)sizeof(m))
            break;
        f.seek(f.position() + 4);
        if (histMatch(m, isChan, ch, node))
            n++;
    }
    f.close();
    return n;
}

// Stages into g_arch the `max` conversation messages that come right before the
// newest `skipNewest` matches (i.e. page p = skipNewest p*16). Returns the count.
int histLoadSlice(bool isChan, uint8_t ch, uint32_t node, int skipNewest, int max)
{
    if (!histStagingReady())
        return 0;
    int matches = histCountFor(isChan, ch, node);
    int end = matches - skipNewest; // exclusive match-index of the slice end
    int start = end - max;
    if (start < 0)
        start = 0;
    if (end <= 0)
        return 0;
    auto f = FSCom.open(kHistPath, FILE_O_READ);
    if (!f)
        return 0;
    f.seek(4);
    Msg m;
    uint32_t rid;
    int seen = 0, got = 0, total = histTotal();
    for (int i = 0; i < total && got < end - start; i++) {
        if (f.read((uint8_t *)&m, sizeof(m)) != (int)sizeof(m) || f.read((uint8_t *)&rid, 4) != 4)
            break;
        if (!histMatch(m, isChan, ch, node))
            continue;
        if (seen >= start) {
            g_arch[got] = m;
            g_archReply[got] = rid;
            got++;
        }
        seen++;
    }
    f.close();
    return got;
}

void histPurge(bool isChan, uint8_t ch, uint32_t node)
{
    int total = histTotal();
    if (!total)
        return;
    auto in = FSCom.open(kHistPath, FILE_O_READ);
    if (!in)
        return;
    auto out = FSCom.open(kHistTmp, FILE_O_WRITE);
    if (!out) {
        in.close();
        return;
    }
    out.write((const uint8_t *)&kHistMagic, 4);
    in.seek(4);
    HistRec rec;
    int kept = 0;
    for (int i = 0; i < total; i++) {
        if (in.read((uint8_t *)&rec, kHistRec) != kHistRec)
            break;
        if (histMatch(rec.m, isChan, ch, node))
            continue; // deleting the conversation drops its archive too
        out.write((const uint8_t *)&rec, kHistRec);
        kept++;
    }
    in.close();
    out.close();
    FSCom.remove(kHistPath);
    renameFile(kHistTmp, kHistPath);
    g_histTotal = kept;
}

// Distinct-node ledger on flash: one {num, lastHeard} record per node ever
// heard, reconciled against the hot store when the node list opens. The header
// counts entries heard in the last 24 h — the size of the LIVING mesh — with
// zero RAM per node, so it never saturates at the hot+warm identity caps
// (those still bound stored DATA and PKI keys, not this number).
const char *kSeenPath = "/advui_seen.bin";
constexpr uint32_t kSeenMagic = 0x314E5641; // "AVN1"
struct SeenRec {
    uint32_t num;
    uint32_t last;
};
constexpr int kSeenCap = 2048; // at most ~16 KB of LittleFS
int g_seen24 = -1;             // nodes heard in the last 24 h (-1 = not computed yet)

// Hearings observed by US: the engine quality-gates last_heard to 0 after every
// reboot until a time source arrives, which froze the 24 h counter — but the raw
// system clock survives resets, so we stamp packet senders ourselves and fold
// them into the ledger on the next reconcile.
struct SeenPend {
    uint32_t num, t;
};
SeenPend g_seenPend[16];
int g_seenPendN = 0;

void seenNote(uint32_t num)
{
    uint32_t now = getTime(false);
    if (!num || num == NODENUM_BROADCAST || now < kValidEpoch)
        return;
    for (int i = 0; i < g_seenPendN; i++)
        if (g_seenPend[i].num == num) {
            g_seenPend[i].t = now;
            return;
        }
    if (g_seenPendN < (int)(sizeof(g_seenPend) / sizeof(g_seenPend[0])))
        g_seenPend[g_seenPendN++] = {num, now};
    else
        g_seenPend[0] = {num, now}; // full: recycle; a reconcile drains us soon anyway
}

void seenReconcile()
{
    uint32_t now = getTime(false);
    if (!nodeDB || now < kValidEpoch)
        return; // clockless: a 24 h window is meaningless right now
    int hotN = (int)nodeDB->getNumMeshNodes();
    if (hotN > 250)
        hotN = 250;
    uint32_t hotId[266]; // 250 hot slots + up to 16 pending self-observations
    uint32_t hotLast[266];
    bool inFile[266];
    for (int i = 0; i < hotN; i++) {
        meshtastic_NodeInfoLite *n = nodeDB->getMeshNodeByIndex(i);
        hotId[i] = n ? n->num : 0;
        hotLast[i] = n ? n->last_heard : 0;
        inFile[i] = false;
    }
    for (int i = 0; i < g_seenPendN; i++) { // our own stamps beat quality-gated zeros
        int h = 0;
        while (h < hotN && hotId[h] != g_seenPend[i].num)
            h++;
        if (h < hotN) {
            if (g_seenPend[i].t > hotLast[h])
                hotLast[h] = g_seenPend[i].t;
        } else {
            hotId[hotN] = g_seenPend[i].num;
            hotLast[hotN] = g_seenPend[i].t;
            inFile[hotN] = false;
            hotN++;
        }
    }
    g_seenPendN = 0;
    bool fresh = false;
    auto f = FSCom.open(kSeenPath, "r+");
    if (!f) {
        f = FSCom.open(kSeenPath, FILE_O_WRITE);
        if (!f)
            return;
        f.write((const uint8_t *)&kSeenMagic, 4);
        fresh = true;
    } else {
        uint32_t magic = 0;
        if (f.read((uint8_t *)&magic, 4) != 4 || magic != kSeenMagic) {
            f.close();
            FSCom.remove(kSeenPath); // unknown leftovers: start clean next pass
            return;
        }
    }
    int active = 0, total = 0;
    uint32_t dayAgo = now - 86400;
    if (!fresh) {
        SeenRec chunk[32];
        uint32_t pos = 4;
        for (;;) {
            f.seek(pos);
            int got = (int)f.read((uint8_t *)chunk, sizeof(chunk)) / (int)sizeof(SeenRec);
            if (got <= 0)
                break;
            bool dirty = false;
            for (int i = 0; i < got; i++) {
                for (int h = 0; h < hotN; h++)
                    if (hotId[h] && hotId[h] == chunk[i].num) {
                        inFile[h] = true;
                        if (hotLast[h] > chunk[i].last) {
                            chunk[i].last = hotLast[h];
                            dirty = true;
                        }
                        break;
                    }
                if (chunk[i].last >= dayAgo)
                    active++;
            }
            if (dirty) {
                f.seek(pos);
                f.write((const uint8_t *)chunk, got * sizeof(SeenRec));
            }
            total += got;
            pos += got * sizeof(SeenRec);
        }
    }
    // nodes the ledger has never met: append them (the file only ever grows by
    // genuinely new identities, so entries stay distinct by construction)
    f.seek(f.size());
    for (int h = 0; h < hotN && total < kSeenCap; h++) {
        if (!hotId[h] || inFile[h])
            continue;
        SeenRec r = {hotId[h], hotLast[h]};
        f.write((const uint8_t *)&r, sizeof(r));
        total++;
        if (r.last >= dayAgo)
            active++;
    }
    f.close();
    g_seen24 = active;
}

// Default node ordering: favourites first, then nodes we have a conversation with,
// then everyone else by hop distance (nearest first; unknown hops last). Ties are
// broken by most-recently-heard.
bool nodeLess(uint16_t a, uint16_t b)
{
    const meshtastic_NodeInfoLite *na = nodeDB->getMeshNodeByIndex(a);
    const meshtastic_NodeInfoLite *nb = nodeDB->getMeshNodeByIndex(b);
    bool ua = hasUnreadFrom(na->num), ub = hasUnreadFrom(nb->num);
    if (ua != ub) // unread pinned on top in every mode — it's what the list is for
        return ua;
    int ha = na->has_hops_away ? na->hops_away : 255;
    int hb = nb->has_hops_away ? nb->hops_away : 255;
    switch (g_nodeSort) {
    case 1: // freshest first: who's alive on the mesh right now
        if (na->last_heard != nb->last_heard)
            return na->last_heard > nb->last_heard;
        break;
    case 2: { // alphabetical, by the same name the row shows
        int c = strcasecmp(nodeListName(na), nodeListName(nb));
        if (c != 0)
            return c < 0;
        break;
    }
    case 3: // nearest first, unknown distance last
        if (ha != hb)
            return ha < hb;
        if (na->last_heard != nb->last_heard)
            return na->last_heard > nb->last_heard;
        break;
    default: { // smart: favourites, then nearest, then freshest
        bool fa = isFav(na), fb = isFav(nb);
        if (fa != fb)
            return fa;
        if (ha != hb)
            return ha < hb;
        if (na->last_heard != nb->last_heard)
            return na->last_heard > nb->last_heard;
        break;
    }
    }
    return na->num < nb->num; // stable total order either way
}

// Trim s in place until it fits within budget px in the current font.
void fitWidth(lgfx::LGFXBase *g, char *s, int budget)
{
    while (s[0] && g->textWidth(s) > budget)
        s[strlen(s) - 1] = 0;
}

int lineWidthEmotes(lgfx::LGFXBase *g, const char *s); // defined with printLineEmotes

// UTF-8-safe trim for names drawn via printLineEmotes (CJK / emoji / Cyrillic).
void fitWidthEmotes(lgfx::LGFXBase *g, char *s, int budget)
{
    g->setFont(&cyrFont);
    g->setTextSize(1);
    while (s[0] && lineWidthEmotes(g, s) > budget) {
        int n = (int)strlen(s);
        int i = n - 1;
        while (i > 0 && ((unsigned char)s[i] & 0xC0) == 0x80)
            i--;
        s[i] = 0;
    }
}

// SNR -> 0..4 signal bars. 0 means no direct SNR (node heard only via relays).
int sigLevel(const meshtastic_NodeInfoLite *n)
{
    float snr = n->snr; // live SNR is in the float field; snr_q4 is the on-disk form, zeroed in RAM
    if (snr == 0)
        return 0; // no direct SNR (heard only via relays / never directly)
    if (snr >= 5)
        return 4;
    if (snr >= 0)
        return 3;
    if (snr >= -7)
        return 2;
    return 1;
}

// Two-letter role code: one per distinct role (the old 3-letter tags collapsed
// every client and every router variant together, hiding mute/hidden/base and
// router/late). Two chars leaves a column free for the unmessageable marker.
const char *roleTag(const meshtastic_NodeInfoLite *n)
{
    switch (n->role) {
    case meshtastic_Config_DeviceConfig_Role_CLIENT_MUTE:
        return "CM";
    case meshtastic_Config_DeviceConfig_Role_CLIENT_HIDDEN:
        return "CH";
    case meshtastic_Config_DeviceConfig_Role_CLIENT_BASE:
        return "CB";
    case meshtastic_Config_DeviceConfig_Role_ROUTER:
        return "RE";
    case meshtastic_Config_DeviceConfig_Role_ROUTER_CLIENT:
        return "RC";
    case meshtastic_Config_DeviceConfig_Role_ROUTER_LATE:
        return "RL";
    case meshtastic_Config_DeviceConfig_Role_REPEATER:
        return "RO";
    case meshtastic_Config_DeviceConfig_Role_TRACKER:
        return "TR";
    case meshtastic_Config_DeviceConfig_Role_TAK_TRACKER:
        return "TT";
    case meshtastic_Config_DeviceConfig_Role_SENSOR:
        return "SE";
    case meshtastic_Config_DeviceConfig_Role_TAK:
        return "TK";
    case meshtastic_Config_DeviceConfig_Role_LOST_AND_FOUND:
        return "LF";
    default:
        return "CL";
    }
}

const char *regionName(meshtastic_Config_LoRaConfig_RegionCode r)
{
    switch (r) {
    case meshtastic_Config_LoRaConfig_RegionCode_UNSET:
        return "UNSET";
    case meshtastic_Config_LoRaConfig_RegionCode_US:
        return "US";
    case meshtastic_Config_LoRaConfig_RegionCode_EU_868:
        return "EU_868";
    case meshtastic_Config_LoRaConfig_RegionCode_RU:
        return "RU";
    default: {
        static char buf[8];
        snprintf(buf, sizeof(buf), "R%d", (int)r);
        return buf;
    }
    }
}

const char *presetName(meshtastic_Config_LoRaConfig_ModemPreset p)
{
    switch (p) {
    case meshtastic_Config_LoRaConfig_ModemPreset_LONG_FAST:
        return "LongFast";
    case meshtastic_Config_LoRaConfig_ModemPreset_LONG_SLOW:
        return "LongSlow";
    case meshtastic_Config_LoRaConfig_ModemPreset_LONG_MODERATE:
        return "LongMod";
    case meshtastic_Config_LoRaConfig_ModemPreset_MEDIUM_SLOW:
        return "MedSlow";
    case meshtastic_Config_LoRaConfig_ModemPreset_MEDIUM_FAST:
        return "MediumFast";
    case meshtastic_Config_LoRaConfig_ModemPreset_SHORT_SLOW:
        return "ShortSlow";
    case meshtastic_Config_LoRaConfig_ModemPreset_SHORT_FAST:
        return "ShortFast";
    case meshtastic_Config_LoRaConfig_ModemPreset_SHORT_TURBO:
        return "ShortTurbo";
    default:
        return "custom";
    }
}

// Pickable enum values for the settings list-pickers (name + raw enum value).
struct EnumOpt {
    const char *name;
    int value;
};
const EnumOpt kRegionOpts[] = {
    {"UNSET", 0},    {"US", 1},       {"EU_433", 2},    {"EU_868", 3},    {"CN", 4},         {"JP", 5},
    {"ANZ", 6},      {"KR", 7},       {"TW", 8},        {"RU", 9},        {"IN", 10},        {"NZ_865", 11},
    {"TH", 12},      {"LORA_24", 13}, {"UA_433", 14},   {"UA_868", 15},  {"MY_433", 16},    {"MY_919", 17},
    {"SG_923", 18},  {"PH_433", 19},  {"PH_868", 20},   {"PH_915", 21},  {"ANZ_433", 22},   {"KZ_433", 23},
    {"KZ_863", 24},  {"NP_865", 25},  {"BR_902", 26},   {"ITU1_2M", 27}, {"ITU2_2M", 28},   {"EU_866", 29},
    {"EU_874", 30},  {"EU_917", 31},  {"EU_N_868", 32}, {"ITU3_2M", 33}, {"ITU1_70CM", 34}, {"ITU2_70CM", 35},
    {"ITU3_70CM", 36}, {"ITU2_125CM", 37}};
const EnumOpt kPresetOpts[] = {
    {"LongFast", 0},   {"LongSlow", 1},   {"VeryLongSlow", 2}, {"MedSlow", 3},
    {"MediumFast", 4}, {"ShortSlow", 5},  {"ShortFast", 6},    {"LongMod", 7},
    {"ShortTurbo", 8}, {"LongTurbo", 9},  {"LiteFast", 10},    {"LiteSlow", 11},
    {"NarrowFast", 12},{"NarrowSlow", 13},{"TinyFast", 14},    {"TinySlow", 15}};
// UTC offset choices (value = minutes) with a representative city, scrolled in the picker.
const EnumOpt kUtcOpts[] = {
    {"UTC-12", -720},           {"UTC-11 Midway", -660},      {"UTC-10 Honolulu", -600},
    {"UTC-9 Anchorage", -540},  {"UTC-8 Los Angeles", -480},  {"UTC-7 Denver", -420},
    {"UTC-6 Chicago", -360},    {"UTC-5 New York", -300},     {"UTC-4 Halifax", -240},
    {"UTC-3 Sao Paulo", -180},  {"UTC-2", -120},              {"UTC-1 Azores", -60},
    {"UTC+0 London", 0},        {"UTC+1 Berlin", 60},         {"UTC+2 Kaliningrad", 120},
    {"UTC+3 Moscow", 180},      {"UTC+3:30 Tehran", 210},     {"UTC+4 Samara", 240},
    {"UTC+4:30 Kabul", 270},    {"UTC+5 Yekaterinburg", 300}, {"UTC+5:30 Delhi", 330},
    {"UTC+5:45 Kathmandu", 345},{"UTC+6 Omsk", 360},          {"UTC+6:30 Yangon", 390},
    {"UTC+7 Krasnoyarsk", 420}, {"UTC+8 Irkutsk", 480},       {"UTC+9 Yakutsk", 540},
    {"UTC+9:30 Adelaide", 570}, {"UTC+10 Vladivostok", 600},  {"UTC+11 Magadan", 660},
    {"UTC+12 Kamchatka", 720},  {"UTC+13 Samoa", 780},        {"UTC+14 Kiritimati", 840}};
// Radio backend: local Cap LoRa, or another node's radio over BLE (companion).
const EnumOpt kRadioOpts[] = {{"Onboard (Cap LoRa)", 0}, {"Companion via BLE", 1}};
const EnumOpt kScreenOpts[] = {{"15 s", 15}, {"30 s", 30}, {"1 min", 60}, {"5 min", 300}, {"never", 0}};
// Node-list order (community ask): smart mixes favourites/hops/freshness, the
// rest are single-criterion. Unread stays pinned on top in every mode.
const EnumOpt kSortOpts[] = {{"Smart", 0}, {"Last heard", 1}, {"Name", 2}, {"Hops", 3}};
constexpr int kSortCount = (int)(sizeof(kSortOpts) / sizeof(kSortOpts[0]));
const EnumOpt kNameStyleOpts[] = {{"Short", 0}, {"Long", 1}, {"ID", 2}};
constexpr int kNameStyleCount = (int)(sizeof(kNameStyleOpts) / sizeof(kNameStyleOpts[0]));
// Node-list filter (AND'd with the type-to-search query). Online = heard in the
// last 2 h, matching the engine's getNumOnlineMeshNodes() window.
const EnumOpt kFilterOpts[] = {{"All", 0}, {"Online", 1}, {"LoRa", 2},
                               {"MQTT", 3}, {"Favourites", 4}, {"Unread", 5}};
constexpr int kFilterCount = (int)(sizeof(kFilterOpts) / sizeof(kFilterOpts[0]));
constexpr uint32_t kOnlineSecs = 2 * 60 * 60;

bool nodeOnline(const meshtastic_NodeInfoLite *n)
{
    return n && n->last_heard && sinceLastSeen(n) < kOnlineSecs;
}

bool nodePassesFilter(const meshtastic_NodeInfoLite *n)
{
    if (!n)
        return false;
    switch (g_nodeFilter) {
    case 1:
        return nodeOnline(n);
    case 2:
        return !nodeInfoLiteViaMqtt(n);
    case 3:
        return nodeInfoLiteViaMqtt(n);
    case 4:
        return isFav(n);
    case 5:
        return hasUnreadFrom(n->num);
    default:
        return true;
    }
}

bool companionPassesFilter(const CompNode &c)
{
    switch (g_nodeFilter) {
    case 1: { // Online — CompNode has no via_mqtt; use lastHeard + host clock
        uint32_t now = getTime(false);
        if (now < kValidEpoch || !c.lastHeard)
            return false;
        return (now - c.lastHeard) < kOnlineSecs;
    }
    case 2:
        return true; // companion mirror has no MQTT bit — treat all as RF
    case 3:
        return false;
    case 4:
        return false; // favourites aren't synced over the companion link
    case 5:
        return hasUnreadFrom(c.num);
    default:
        return true;
    }
}

bool channelPassesFilter(int chIdx)
{
    switch (g_nodeFilter) {
    case 1:
    case 2:
    case 3:
        return true; // transport filters don't apply to channels
    case 4:
        return chanFav(chIdx);
    case 5:
        return hasUnreadChannel(chIdx);
    default:
        return true;
    }
}

const char *filterName()
{
    return kFilterOpts[g_nodeFilter < kFilterCount ? g_nodeFilter : 0].name;
}

void cycleNodeFilter()
{
    g_nodeFilter = (uint8_t)((g_nodeFilter + 1) % kFilterCount);
    saveUiCfg();
}

// Last percentage read while NOT charging. Shown in place of the live reading
// whenever USB is in — this board has no fuel gauge, so under charge the
// terminal voltage sits near full and the OCV table reads ~100% no matter the
// real charge (the "100% on USB, 58% on battery" surprise). Persisted so a
// boot on USB shows the last honest figure instead of a fresh lie. -1 = unknown.
int g_battRest = -1;

// Debounced LittleFS write for rapid prefs (volume). Cleared by saveUiCfg().
uint32_t g_uiCfgSaveDue = 0;

void saveUiCfg()
{
    g_uiCfgSaveDue = 0; // cancel any pending debounce
    auto f = FSCom.open(kUiCfgPath, FILE_O_WRITE);
    if (!f)
        return;
    f.write(&g_nodeSort, 1);
    int8_t b = (int8_t)g_battRest; // -1 when never sampled off-charge
    f.write((uint8_t *)&b, 1);
    f.write((uint8_t *)&g_sfxMask, 2); // per-SFX enable bits (Settings → Sound)
    f.write(&g_nodeFilter, 1);         // node-list filter (All / Online / …)
    f.write(&g_sfxVol, 1);            // master volume 0..10
    f.write(&g_nameStyle, 1);         // Device → Names (Short / Long / ID)
    f.close();
}

// Volume nudges fire many times per second — defer the FS write so the list
// redraw + beep aren't blocked by LittleFS on every tick.
void scheduleUiCfgSave()
{
    g_uiCfgSaveDue = millis() + 500;
}
void flushUiCfgSave()
{
    if (!g_uiCfgSaveDue)
        return;
    if ((int32_t)(millis() - g_uiCfgSaveDue) < 0)
        return;
    saveUiCfg();
}

void loadUiCfg()
{
    auto f = FSCom.open(kUiCfgPath, FILE_O_READ);
    if (!f)
        return;
    uint8_t v = 0;
    if (f.read(&v, 1) == 1 && v < kSortCount)
        g_nodeSort = v;
    int8_t b = -1;
    if (f.read((uint8_t *)&b, 1) == 1 && b >= 0 && b <= 100)
        g_battRest = b;
    uint16_t mask = 0;
    // Older files lack the mask bytes — keep the all-on default.
    if (f.read((uint8_t *)&mask, 2) == 2) {
        g_sfxMask = (uint16_t)(mask & kSfxMaskAll);
        // Was "all on" under the previous SFX set (before Ack) → keep all on.
        constexpr uint16_t kPrevAll = (uint16_t)((1u << SFX_ACK) - 1);
        if (g_sfxMask == kPrevAll)
            g_sfxMask = kSfxMaskAll;
    }
    // Older files lack the filter byte — keep All.
    if (f.read(&v, 1) == 1 && v < kFilterCount)
        g_nodeFilter = v;
    // Older files lack the volume byte — keep stock-equivalent default (4 → 0.2).
    if (f.read(&v, 1) == 1 && v <= 10)
        g_sfxVol = v;
    // Older files lack the name-style byte — keep Short.
    if (f.read(&v, 1) == 1 && v < kNameStyleCount)
        g_nameStyle = v;
    f.close();
}
const EnumOpt kRoleOpts2[] = {{"Client", 0},      {"Client Mute", 1}, {"Client Hidden", 8},
                              {"Router", 2},      {"Router Late", 11}, {"Repeater", 4},
                              {"Tracker", 5},     {"Sensor", 6},       {"TAK", 7}};
const EnumOpt kHopOpts[] = {{"1", 1}, {"2", 2}, {"3", 3}, {"4", 4}, {"5", 5}, {"6", 6}, {"7", 7}};
const EnumOpt kPowerOpts[] = {{"max (region)", 0}, {"2 dBm", 2},   {"5 dBm", 5},   {"8 dBm", 8},  {"11 dBm", 11},
                              {"14 dBm", 14},      {"17 dBm", 17}, {"20 dBm", 20}, {"22 dBm", 22}};
const EnumOpt kRebroadOpts[] = {{"All", 0},        {"All skip decode", 1}, {"Local only", 2},
                                {"Known only", 3}, {"Core ports only", 5}, {"None", 4}};
const EnumOpt kGpsOpts[] = {{"On", 1}, {"Off", 0}}; // config.position.gps_mode ENABLED / DISABLED
const EnumOpt kSlotOpts[] = {
    {"Auto", 0}, {"1", 1}, {"2", 2}, {"3", 3}, {"4", 4}, {"5", 5}, {"6", 6}, {"7", 7}, {"8", 8}, {"9", 9},
    {"10", 10}, {"11", 11}, {"12", 12}, {"13", 13}, {"14", 14}, {"15", 15}, {"16", 16}, {"17", 17},
    {"18", 18}, {"19", 19}, {"20", 20}, {"21", 21}, {"22", 22}, {"23", 23}, {"24", 24}, {"25", 25},
    {"26", 26}, {"27", 27}, {"28", 28}, {"29", 29}, {"30", 30}, {"31", 31}, {"32", 32}, {"33", 33},
    {"34", 34}, {"35", 35}, {"36", 36}, {"37", 37}, {"38", 38}, {"39", 39}, {"40", 40}, {"41", 41},
    {"42", 42}, {"43", 43}, {"44", 44}, {"45", 45}, {"46", 46}, {"47", 47}, {"48", 48}, {"49", 49},
    {"50", 50}, {"51", 51}, {"52", 52}, {"53", 53}, {"54", 54}, {"55", 55}, {"56", 56}, {"57", 57},
    {"58", 58}, {"59", 59}, {"60", 60}, {"61", 61}, {"62", 62}, {"63", 63}, {"64", 64}, {"65", 65},
    {"66", 66}, {"67", 67}, {"68", 68}, {"69", 69}, {"70", 70}, {"71", 71}, {"72", 72}, {"73", 73},
    {"74", 74}, {"75", 75}, {"76", 76}, {"77", 77}, {"78", 78}, {"79", 79}, {"80", 80}};
const EnumOpt kOnOffOpts[] = {{"On", 1}, {"Off", 0}};
const EnumOpt kPosBcastOpts[] = {{"Default (15m)", 0}, {"30 s", 30}, {"1 min", 60}, {"5 min", 300},
                                 {"15 min", 900}, {"1 hour", 3600}, {"Disabled", (int)UINT32_MAX}};
const EnumOpt kGpsUpdateOpts[] = {{"Default (30s)", 0}, {"30 s", 30}, {"1 min", 60}, {"5 min", 300},
                                  {"15 min", 900}, {"1 hour", 3600}};
const EnumOpt kWaitBtOpts[] = {{"Never", 0}, {"30 s", 30}, {"1 min", 60}, {"2 min", 120},
                               {"5 min", 300}, {"10 min", 600}};
const EnumOpt kBuzzerOpts[] = {{"All", 0}, {"Disabled", 1}, {"Notifications", 2}, {"System", 3}, {"DirectMsg", 4}};
const EnumOpt kNodeInfoOpts[] = {{"Default", 0}, {"1 min", 60}, {"5 min", 300}, {"15 min", 900},
                                 {"1 hour", 3600}, {"3 hours", 10800}};
constexpr int kRegionCount = sizeof(kRegionOpts) / sizeof(kRegionOpts[0]);
constexpr int kPresetCount = sizeof(kPresetOpts) / sizeof(kPresetOpts[0]);
constexpr int kUtcCount = sizeof(kUtcOpts) / sizeof(kUtcOpts[0]);
constexpr int kRadioCount = sizeof(kRadioOpts) / sizeof(kRadioOpts[0]);
constexpr int kScreenCount = sizeof(kScreenOpts) / sizeof(kScreenOpts[0]);
constexpr int kRoleCount = sizeof(kRoleOpts2) / sizeof(kRoleOpts2[0]);
constexpr int kHopCount = sizeof(kHopOpts) / sizeof(kHopOpts[0]);
constexpr int kPowerCount = sizeof(kPowerOpts) / sizeof(kPowerOpts[0]);
constexpr int kRebroadCount = sizeof(kRebroadOpts) / sizeof(kRebroadOpts[0]);
constexpr int kGpsCount = sizeof(kGpsOpts) / sizeof(kGpsOpts[0]);
constexpr int kSlotCount = sizeof(kSlotOpts) / sizeof(kSlotOpts[0]);
constexpr int kOnOffCount = sizeof(kOnOffOpts) / sizeof(kOnOffOpts[0]);
constexpr int kPosBcastCount = sizeof(kPosBcastOpts) / sizeof(kPosBcastOpts[0]);
constexpr int kGpsUpdateCount = sizeof(kGpsUpdateOpts) / sizeof(kGpsUpdateOpts[0]);
constexpr int kWaitBtCount = sizeof(kWaitBtOpts) / sizeof(kWaitBtOpts[0]);
constexpr int kBuzzerCount = sizeof(kBuzzerOpts) / sizeof(kBuzzerOpts[0]);
constexpr int kNodeInfoCount = sizeof(kNodeInfoOpts) / sizeof(kNodeInfoOpts[0]);

// The settings list-pickers, keyed by pickTarget.
struct PickList {
    const EnumOpt *opts;
    int cnt;
    const char *title;
};
PickList pickListFor(int target); // defined after the option tables it references

const char *optName(const EnumOpt *opts, int cnt, int value)
{
    for (int i = 0; i < cnt; i++)
        if (opts[i].value == value)
            return opts[i].name;
    return "?";
}

PickList pickListFor(int target)
{
    switch (target) {
    case 0: return {kRegionOpts, kRegionCount, "Region"};
    case 1: return {kPresetOpts, kPresetCount, "Preset"};
    case 2: return {kUtcOpts, kUtcCount, "UTC offset"};
    case 10: return {kSortOpts, kSortCount, "Node sort"};
    case 18: return {kNameStyleOpts, kNameStyleCount, "Names"};
    case 4: return {kScreenOpts, kScreenCount, "Screen off"};
    case 5: return {kRoleOpts2, kRoleCount, "Role"};
    case 6: return {kHopOpts, kHopCount, "Hop limit"};
    case 7: return {kPowerOpts, kPowerCount, "TX power"};
    case 8: return {kRebroadOpts, kRebroadCount, "Rebroadcast"};
    case 9: return {kGpsOpts, kGpsCount, "GPS"};
    case 11: return {kSlotOpts, kSlotCount, "Channel slot"};
    case 12: return {kPosBcastOpts, kPosBcastCount, "Position broadcast"};
    case 13: return {kGpsUpdateOpts, kGpsUpdateCount, "GPS update"};
    case 14: return {kWaitBtOpts, kWaitBtCount, "Wait Bluetooth"};
    case 15: return {kBuzzerOpts, kBuzzerCount, "Buzzer"};
    case 16: return {kNodeInfoOpts, kNodeInfoCount, "NodeInfo interval"};
    case 17: return {kOnOffOpts, kOnOffCount, "On / Off"};
    default: return {kRadioOpts, kRadioCount, "Radio"};
    }
}

int optIndex(const EnumOpt *opts, int cnt, int value)
{
    for (int i = 0; i < cnt; i++)
        if (opts[i].value == value)
            return i;
    return 0;
}

// Text-editor (MODE_SETNAME) targets: 0 long name, 1 short name, 2 frequency, 3 channel, 4 clock.
// --- WiFi / MQTT sub-settings (MODE_NETPAGE) -----------------------------------
// Two pages of fields backed by the stock config/moduleConfig; no engine changes.
struct NetField {
    const char *label;
    bool isBool;
};
const NetField kWifiFields[] = {{"WiFi on (turns BT off)", true}, {"Network name", false}, {"Password", false}};
const NetField kMqttFields[] = {{"MQTT on", true},        {"Server", false},      {"Username", false},
                                {"Password", false},      {"Root topic", false},  {"Encryption", true},
                                {"TLS", true}};
int netFieldCount(int page) { return page == 0 ? 3 : 7; }
const NetField *netFields(int page) { return page == 0 ? kWifiFields : kMqttFields; }

bool netGetBool(int page, int i)
{
    if (page == 0)
        return config.network.wifi_enabled;
    if (i == 0)
        return moduleConfig.mqtt.enabled;
    if (i == 5)
        return moduleConfig.mqtt.encryption_enabled;
    if (i == 6)
        return moduleConfig.mqtt.tls_enabled;
    return false;
}
void netSetBool(int page, int i, bool v)
{
    if (page == 0)
        config.network.wifi_enabled = v;
    else if (i == 0)
        moduleConfig.mqtt.enabled = v;
    else if (i == 5)
        moduleConfig.mqtt.encryption_enabled = v;
    else if (i == 6)
        moduleConfig.mqtt.tls_enabled = v;
}
const char *netGetText(int page, int i)
{
    if (page == 0)
        return i == 1 ? config.network.wifi_ssid : config.network.wifi_psk;
    switch (i) {
    case 1: return moduleConfig.mqtt.address;
    case 2: return moduleConfig.mqtt.username;
    case 3: return moduleConfig.mqtt.password;
    default: return moduleConfig.mqtt.root;
    }
}
// A net text field is edited via MODE_SETNAME with editTarget = 20 + page*10 + index.
void netTextDecode(int t, int &page, int &i) { page = (t - 20) / 10; i = (t - 20) % 10; }
unsigned netTextMax(int page, int i)
{
    if (page == 0)
        return i == 1 ? 32 : 64; // wifi_ssid[33], wifi_psk[65]
    switch (i) {
    case 3: return 31;  // password[32]
    case 4: return 31;  // root[32]
    default: return 63; // address[64], username[64]
    }
}
void netSetText(int t, const char *s)
{
    int page, i;
    netTextDecode(t, page, i);
    unsigned n = netTextMax(page, i);
    char *dst = page == 0 ? (i == 1 ? config.network.wifi_ssid : config.network.wifi_psk)
                          : (i == 1   ? moduleConfig.mqtt.address
                             : i == 2 ? moduleConfig.mqtt.username
                             : i == 3 ? moduleConfig.mqtt.password
                                      : moduleConfig.mqtt.root);
    strncpy(dst, s, n);
    dst[n] = 0;
}

unsigned editMax(int t)
{
    if (t >= 20) {
        int p, i;
        netTextDecode(t, p, i);
        return netTextMax(p, i);
    }
    return t == 1 ? 4 : t == 2 ? 9 : t == 3 ? 11 : t == 4 ? 5 : t == 5 ? 44 : 24;
}
const char *editTitle(int t)
{
    if (t >= 20) {
        int p, i;
        netTextDecode(t, p, i);
        return netFields(p)[i].label;
    }
    return t == 1   ? "Set short name"
           : t == 2 ? "Set frequency (MHz)"
           : t == 3 ? "Set channel name"
           : t == 4 ? "Set clock (HH:MM local)"
           : t == 5 ? "Set channel PSK"
                    : "Set long name";
}

// The node row (list and picker): proportional name on the left, then a compact
// Font0 meta cluster in FIXED columns so rows line up — signal bars, hops (arrow,
// not "h", so it can't be mistaken for the age), last-heard age, and role.
void drawNodeRow(lgfx::LGFXBase *g, const meshtastic_NodeInfoLite *n, int y, bool self)
{
    const int rowH = 18, metaY = y + 5, cw = 6;
    const int xBars = 150;  // signal bars, left edge
    const int xHopsR = 186; // hops, right edge
    const int xAgeR = 212;  // age, right edge
    const int xRole = 216;  // role, left edge

    const int nbars = 4, barW = 3, barGap = 1;
    int level = self ? -1 : sigLevel(n);
    int barBase = y + rowH - 3;
    const int bh[4] = {4, 7, 10, 13};
    const uint16_t barCol[4] = {0xF800, 0xFD20, 0xFFE0, 0x07E0}; // red -> orange -> yellow -> green
    for (int i = 0; i < nbars; i++) {
        uint16_t c = (level > 0 && i < level) ? barCol[i] : 0x4208; // dim gray for empty/relayed
        g->fillRect(xBars + i * (barW + barGap), barBase - bh[i], barW, bh[i], c);
    }

    g->setFont(&lgfx::fonts::Font0);
    g->setTextSize(1);

    char hbuf[6];
    if (n->has_hops_away)
        snprintf(hbuf, sizeof(hbuf), "\x1a%u", (unsigned)n->hops_away); // 0x1A = right arrow
    else
        strcpy(hbuf, "\x1a?");
    g->setTextColor(0x9CD3); // light blue
    g->setCursor(xHopsR - (int)strlen(hbuf) * cw, metaY);
    g->print(hbuf);

    char abuf[6];
    uint16_t acol;
    if (!n->last_heard) {
        strcpy(abuf, "?");
        acol = 0x630C;
    } else if (getTime(false) < kValidEpoch || (uint32_t)getTime(false) < n->last_heard) {
        // No valid clock (or it's behind the stored stamp): sinceLastSeen() clamps
        // the negative delta to 0 and every flash-loaded node would lie "now".
        // Field report: GPS on with no fix showed the whole list as "now" while
        // Clock honestly said "not set". A dim "?" is the honest answer.
        strcpy(abuf, "?");
        acol = 0x630C;
    } else {
        uint32_t s = sinceLastSeen(n);
        if (s > 100u * 86400u) {
            strcpy(abuf, "?");
            acol = 0x630C;
        } else if (s < 60) {
            strcpy(abuf, "now");
            acol = 0x07E0; // green: fresh
        } else if (s < 3600) {
            snprintf(abuf, sizeof(abuf), "%um", (unsigned)(s / 60));
            acol = s < 300 ? 0x07E0 : 0xC618;
        } else if (s < 86400) {
            snprintf(abuf, sizeof(abuf), "%uh", (unsigned)(s / 3600));
            acol = 0x8410;
        } else {
            snprintf(abuf, sizeof(abuf), "%ud", (unsigned)(s / 86400));
            acol = 0x630C; // dim: stale
        }
    }
    g->setTextColor(acol);
    g->setCursor(xAgeR - (int)strlen(abuf) * cw, metaY);
    g->print(abuf);

    // Role code, with a red "x" in the column the two-letter tag freed when the
    // node can't be messaged (unmessagable) — you can't DM it, so the list says so.
    int roleX = xRole;
    if (nodeInfoLiteIsUnmessagable(n)) {
        g->setTextColor(0xF800); // red
        g->setCursor(roleX, metaY);
        g->print("x");
        roleX += cw;
    }
    g->setTextColor(0x8410); // gray
    g->setCursor(roleX, metaY);
    g->print(roleTag(n));

    // envelope marker for a node with unread messages, before the name
    int nameX = 4;
    if (!self && hasUnreadFrom(n->num)) {
        int ex = 4, ey = y + 5;
        g->drawRect(ex, ey, 11, 8, 0xF800); // red envelope
        g->drawLine(ex, ey, ex + 5, ey + 4, 0xF800);
        g->drawLine(ex + 10, ey, ex + 5, ey + 4, 0xF800);
        nameX = 18;
    }

    bool fav = isFav(n);
    char nm[40];
    const char *name = nodeListName(n);
    if (name[0])
        snprintf(nm, sizeof(nm), "%s", name);
    else
        snprintf(nm, sizeof(nm), "!%08x", (unsigned)n->num);

    // Same Unicode path as chat text — FreeSans has no CJK glyphs.
    fitWidthEmotes(g, nm, xBars - 6 - nameX);
    printLineEmotes(g, nameX, y + 1, nm, fav ? 0xFFE0 : 0xFFFF, 1);
}

void drawFooter(lgfx::LGFXBase *g, const char *hint, uint16_t color = 0x630c)
{
    g->setFont(&lgfx::fonts::Font0);
    g->setTextSize(1);
    g->setTextColor(color); // dim gray by default
    g->setCursor(4, 126);
    g->print(hint);
}

// Own battery as short text + colour ("87%", "USB" when there is no battery).
// Charging is the bolt drawn beside it, not a "+" glued to the number: at this
// size a lone plus reads as part of the percentage.
bool batteryCharging();

void batteryText(char *out, size_t cap, uint16_t &col)
{
    if (powerStatus && powerStatus->getHasBattery()) {
        int pct = powerStatus->getBatteryChargePercent();
        if (pct > 100)
            pct = 100;
        // Under charge the voltage-derived % is meaningless (see g_battRest); show
        // the last honest off-charge figure instead so it doesn't jump to a fake full.
        if (batteryCharging() && g_battRest >= 0)
            pct = g_battRest;
        snprintf(out, cap, "%d%%", pct);
        col = pct > 50 ? 0x07E0 : (pct > 20 ? 0xFFE0 : 0xF800);
    } else {
        snprintf(out, cap, "USB");
        col = 0x9CD3;
    }
}

// This board has no charge-detect hardware — only a voltage divider on
// BATTERY_PIN. Three imperfect signals, OR'ed:
//  - the stock flag is `getBattVoltage() > chargingVolt` where chargingVolt =
//    (OCV[0]+10) = exactly 4200; a dumb charger that parks the rail AT 4.200 V
//    (field-observed) misses the strict '>' forever;
//  - HWCDC::isPlugged() sees only a USB HOST — true for a computer, false for
//    wall chargers and data-less cables;
//  - so also accept a reading a hair under that threshold (>= 4195): only a
//    charger holds the terminal that high; a full cell resting tops out at
//    OCV[0] = 4190 and sags from there under any load.
bool batteryCharging()
{
    if (!powerStatus || !powerStatus->getHasBattery())
        return false;
    return powerStatus->getIsCharging() || HWCDC::isPlugged() || powerStatus->getBatteryVoltageMv() >= 4195;
}

// Battery block right-aligned on `right`; returns the width it took so the
// caller can park the unread badge clear of it.
//
// While charging: the bolt alone, never a number. The only sensor is terminal
// voltage, and under charge it tracks the charger rail, not the cell — a
// half-full pack read 4253 while a genuinely full one floats anywhere in
// 4233-4281 (both field-measured), so no threshold separates "charging" from
// "done"; a "100% at float" badge shipped briefly and lied at ~50% real.
// On battery the reading is honest (0.05 V sag at ~200 mA, multimeter-verified),
// so the percentage returns.
int drawBattery(lgfx::LGFXBase *g, int right, int y)
{
    if (batteryCharging()) {
        drawBoltGlyph(g, right - 5, y - 1, 0xFFE0);
        return 5;
    }
    char buf[10];
    uint16_t col;
    batteryText(buf, sizeof(buf), col);
    int tw = g->textWidth(buf);
    g->setTextColor(col);
    g->setCursor(right - tw, y);
    g->print(buf);
    return tw;
}

// Delivery-status glyph for an outgoing message, drawn at the right of its line.
// Kept compact (~7px) so wrap doesn't need a wide ACK reserve — CJK lines already
// spend most of the row on Unifont glyphs.
void drawMsgStatus(lgfx::LGFXBase *g, int x, int y, uint8_t status)
{
    if (status == MSG_SENDING) {
        g->fillCircle(x + 3, y + 6, 2, 0xFFE0); // yellow dot: in flight
    } else if (status == MSG_DELIVERED) {
        g->drawLine(x + 1, y + 6, x + 3, y + 8, 0x07E0); // compact green check: acked
        g->drawLine(x + 3, y + 8, x + 7, y + 3, 0x07E0);
    } else if (status == MSG_SENT) {
        g->drawLine(x + 1, y + 6, x + 3, y + 8, 0x07FF); // compact cyan check: sent (no ack)
        g->drawLine(x + 3, y + 8, x + 7, y + 3, 0x07FF);
    } else if (status == MSG_FAILED) {
        g->drawLine(x + 1, y + 3, x + 7, y + 9, 0xF800); // compact red x
        g->drawLine(x + 7, y + 3, x + 1, y + 9, 0xF800);
    }
}

// The manual clock's date problem: HH:MM entry needs a date, and the build date
// (below) can be days behind the wall calendar. Setting RTC into the past then
// stamps every node/message with old dates, and the moment a real time source
// syncs, the whole node list ages by the build's age at once (field report:
// "все ноды разом стали 4 дня назад" — exactly the firmware's age). So remember
// the last honestly-known DAY in flash (written at most once a day, spares the
// flash) and base manual entry on it: right after the first real sync in the
// device's life, the manual date is correct to within a day.
const char *kEpochPath = "/advui_epoch.bin";

void epochNote()
{
    uint32_t now = getTime(false);
    if (now < kValidEpoch)
        return;
    static uint32_t savedDay = 0;
    if (!savedDay) { // first call this boot: don't rewrite a same-day record
        auto f = FSCom.open(kEpochPath, FILE_O_READ);
        if (f) {
            uint32_t v = 0;
            f.read((uint8_t *)&v, sizeof(v));
            f.close();
            savedDay = v / 86400;
        }
    }
    if (now / 86400 == savedDay)
        return;
    auto f = FSCom.open(kEpochPath, FILE_O_WRITE);
    if (f) {
        f.write((uint8_t *)&now, sizeof(now));
        f.close();
        savedDay = now / 86400;
    }
}

uint32_t savedDateEpoch()
{
    auto f = FSCom.open(kEpochPath, FILE_O_READ);
    if (!f)
        return 0;
    uint32_t v = 0;
    f.read((uint8_t *)&v, sizeof(v));
    f.close();
    return v >= kValidEpoch ? (v / 86400) * 86400 : 0; // midnight of the last known day
}

// Compact "HH:MM " prefix for a message's epoch time (local), or "" when the clock
// wasn't set when the message was stamped (avoids showing bogus 00:xx times).
// Midnight UTC of the firmware build date. The manual clock (Settings > Device >
// Clock) asks only for HH:MM, so the date part comes from here: the displayed
// time is exact, the date is at worst a little stale, and any real time source
// still outranks it and corrects the full date.
uint32_t buildDateEpoch()
{
    static const char mn[] = "JanFebMarAprMayJunJulAugSepOctNovDec";
    char m[4] = {__DATE__[0], __DATE__[1], __DATE__[2], 0};
    const char *hit = strstr(mn, m);
    int mo = hit ? (int)(hit - mn) / 3 : 0;            // 0-based month
    int d = atoi(__DATE__ + 4), y = atoi(__DATE__ + 7);
    y -= mo <= 1; // days-from-civil (Hinnant): shift Jan/Feb to the previous March-year
    int era = y / 400, yoe = y - era * 400;
    int doy = (153 * (mo <= 1 ? mo + 10 : mo - 2) + 2) / 5 + d - 1;
    int doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return (uint32_t)(((int64_t)era * 146097 + doe - 719468) * 86400);
}

void msgTimePrefix(uint32_t rxTime, int32_t tzOff, char *out, int cap)
{
    if (rxTime < kValidEpoch) { // no valid RTC at stamp time (see kValidEpoch)
        out[0] = 0;
        return;
    }
    uint32_t local = rxTime + tzOff;
    snprintf(out, cap, "%02u:%02u ", (unsigned)((local / 3600u) % 24u), (unsigned)((local / 60u) % 60u));
}

// --- Transliterated Cyrillic input (Fn+L) --------------------------------------
// Phonetic Latin->Cyrillic with the usual digraphs (sh ш, zh ж, ch ч, sch щ,
// ya/yu/yo/ye) and singles j->й, x->ъ, '->ь. A letter is emitted immediately and morphed
// in place when it turns out to be the head of a digraph.
uint16_t translitSingle(char l)
{
    switch (l) {
    case 'a': return 0x430; case 'b': return 0x431; case 'v': return 0x432; case 'g': return 0x433;
    case 'd': return 0x434; case 'e': return 0x435; case 'z': return 0x437; case 'i': return 0x438;
    case 'j': return 0x439; case 'k': return 0x43A; case 'l': return 0x43B; case 'm': return 0x43C;
    case 'n': return 0x43D; case 'o': return 0x43E; case 'p': return 0x43F; case 'r': return 0x440;
    case 's': return 0x441; case 't': return 0x442; case 'u': return 0x443; case 'f': return 0x444;
    case 'h': return 0x445; case 'c': return 0x446; case 'y': return 0x44B;
    case 'x': return 0x44A; case 'q': return 0x44F;
    default: return 0;
    }
}
uint16_t translitDigraph(char a, char b)
{
    if (b == 'h') {
        if (a == 's') return 0x448; // ш
        if (a == 'z') return 0x436; // ж
        if (a == 'c') return 0x447; // ч
    }
    if (a == 'y') {
        if (b == 'a') return 0x44F; // я
        if (b == 'u') return 0x44E; // ю
        if (b == 'o') return 0x451; // ё
        if (b == 'e') return 0x44D; // э
    }
    return 0;
}
inline char lowerc(char c) { return (c >= 'A' && c <= 'Z') ? c + 32 : c; }
inline bool isUp(char c) { return c >= 'A' && c <= 'Z'; }
uint16_t translitCase(uint16_t cp, bool upper)
{
    if (!upper) return cp;
    if (cp == 0x451) return 0x401; // ё -> Ё
    if (cp >= 0x430 && cp <= 0x44F) return cp - 0x20;
    return cp;
}
void appendCp(char *buf, uint8_t &len, size_t cap, uint32_t cp)
{
    uint8_t out[4];
    int n = 0;
    if (cp < 0x80) {
        out[n++] = (uint8_t)cp;
    } else if (cp < 0x800) {
        out[n++] = 0xC0 | (cp >> 6);
        out[n++] = 0x80 | (cp & 0x3F);
    } else if (cp < 0x10000) {
        out[n++] = 0xE0 | (cp >> 12);
        out[n++] = 0x80 | ((cp >> 6) & 0x3F);
        out[n++] = 0x80 | (cp & 0x3F);
    } else {
        out[n++] = 0xF0 | (cp >> 18);
        out[n++] = 0x80 | ((cp >> 12) & 0x3F);
        out[n++] = 0x80 | ((cp >> 6) & 0x3F);
        out[n++] = 0x80 | (cp & 0x3F);
    }
    if ((size_t)len + (size_t)n >= cap) return;
    for (int i = 0; i < n; i++)
        buf[len++] = (char)out[i];
    buf[len] = 0;
}
// Feeds one typed key through the translit layer; may morph the previous letter.
void translitFeed(char *buf, uint8_t &len, size_t cap, char raw, char &pending)
{
    if (pending) {
        uint16_t cp = translitDigraph(lowerc(pending), lowerc(raw));
        if (cp) {
            if (len >= 2) { // drop the single already emitted, replace with the digraph
                len -= 2;
                buf[len] = 0;
            }
            uint16_t out = translitCase(cp, isUp(pending));
            // sch -> щ: fold a preceding с/С and this ч (from c+h) into щ/Щ
            if (cp == 0x447 && len >= 2) {
                uint8_t b0 = (uint8_t)buf[len - 2], b1 = (uint8_t)buf[len - 1];
                if (b0 == 0xD1 && b1 == 0x81) { // с
                    len -= 2;
                    buf[len] = 0;
                    out = 0x449; // щ
                } else if (b0 == 0xD0 && b1 == 0xA1) { // С
                    len -= 2;
                    buf[len] = 0;
                    out = 0x429; // Щ
                }
            }
            appendCp(buf, len, cap, out);
            pending = 0;
            return;
        }
        pending = 0;
    }
    if (raw == '\'') {
        appendCp(buf, len, cap, 0x44C); // ь
        return;
    }
    uint16_t cp = translitSingle(lowerc(raw));
    if (cp) {
        appendCp(buf, len, cap, translitCase(cp, isUp(raw)));
        char l = lowerc(raw);
        pending = (l == 's' || l == 'z' || l == 'c' || l == 'y') ? raw : 0;
    } else if ((size_t)len + 1 < cap) {
        buf[len++] = raw; // digits / punctuation pass through literally
        buf[len] = 0;
        pending = 0;
    }
}

constexpr int kImeRawCap = 24;
constexpr int kImePageSize = 3;  // digits 1-3 pick; [ ] turn pages (arrows need Fn on ADV)
constexpr int kImeMaxCand = 96;  // UI cap on candidates loaded from Entry::chars
char g_imeRaw[kImeRawCap] = {0};       // typed latin sequence (pinyin or shuangpin code)
char g_imeResolved[kImeRawCap] = {0};  // shuangpin -> pinyin decode (empty for full pinyin)
const char *g_imeChars = nullptr;      // Entry::chars (concatenated UTF-8 Hanzi)
uint8_t g_imeCandCount = 0;
uint8_t g_imeSel = 0;
size_t g_imeMatchLen = 0; // length of lexicon key matched (for leftover syllables)

const char *spInitial(char c)
{
    switch (c) {
    case 'o': return ""; // zero initial
    case 'v': return "zh";
    case 'i': return "ch";
    case 'u': return "sh";
    case 'b': return "b";
    case 'p': return "p";
    case 'm': return "m";
    case 'f': return "f";
    case 'd': return "d";
    case 't': return "t";
    case 'n': return "n";
    case 'l': return "l";
    case 'g': return "g";
    case 'k': return "k";
    case 'h': return "h";
    case 'j': return "j";
    case 'q': return "q";
    case 'x': return "x";
    case 'r': return "r";
    case 'z': return "z";
    case 'c': return "c";
    case 's': return "s";
    case 'y': return "y";
    case 'w': return "w";
    default: return nullptr;
    }
}

bool spIniEq(const char *ini, const char *s) { return ini && s && !strcmp(ini, s); }

bool spIniIn(const char *ini, const char *const *list)
{
    for (int i = 0; list[i]; i++)
        if (spIniEq(ini, list[i]))
            return true;
    return false;
}

// Xiaohe dual-final groups: pick by Mandarin phonotactics (which initial takes which).
const char *spPickFinal(const char *ini, char key)
{
    // Single-final keys
    switch (key) {
    case 'a': return "a";
    case 'b': return "in";
    case 'c': return "ao";
    case 'd': return "ai";
    case 'e': return "e";
    case 'f': return "en";
    case 'g': return "eng";
    case 'h': return "ang";
    case 'i': return "i";
    case 'j': return "an";
    case 'm': return "ian";
    case 'n': return "iao";
    case 'p': return "ie";
    case 'q': return "iu";
    case 'r': return "uan"; // üan after j/q/x/y is still spelled uan
    case 'u': return "u";
    case 'w': return "ei";
    case 'y': return "un"; // ün after j/q/x/y is still spelled un
    case 'z': return "ou";
    default: break;
    }

    static const char *const bpmf[] = {"b", "p", "m", "f", nullptr};
    static const char *const gkh[] = {"g", "k", "h", nullptr};
    static const char *const jqx[] = {"j", "q", "x", nullptr};
    static const char *const zcs[] = {"z", "c", "s", "zh", "ch", "sh", "r", nullptr};
    static const char *const nl[] = {"n", "l", nullptr};
    static const char *const dl[] = {"d", "l", nullptr};

    // Dual-final Xiaohe keys
    switch (key) {
    case 'k': // ing / uai
        if (spIniIn(ini, gkh) || spIniIn(ini, zcs))
            return "uai";
        return "ing";
    case 'l': // iang / uang
        if (spIniIn(ini, gkh) || spIniEq(ini, "zh") || spIniEq(ini, "ch") || spIniEq(ini, "sh"))
            return "uang";
        return "iang";
    case 'o': // o / uo
        if (!ini[0] || spIniIn(ini, bpmf))
            return "o";
        return "uo";
    case 'v': // ui / ü(v) — ü only after n/l in ASCII pinyin (nv/lv)
        if (spIniIn(ini, nl))
            return "v";
        return "ui";
    case 's': // ong / iong
        if (spIniIn(ini, jqx) || spIniEq(ini, "y"))
            return "iong";
        return "ong";
    case 'x': // ia / ua
        if (spIniIn(ini, jqx) || spIniIn(ini, dl) || spIniEq(ini, "n"))
            return "ia";
        return "ua";
    case 't': // ue / üe(ve) — ve after n/l; ue after j/q/x/y
        if (spIniIn(ini, nl))
            return "ve";
        return "ue";
    default:
        return nullptr;
    }
}

void spCombine(const char *ini, const char *fin, char *out, size_t cap)
{
    // y + iong → yong (not yiong)
    if (spIniEq(ini, "y") && !strcmp(fin, "iong")) {
        snprintf(out, cap, "yong");
        return;
    }
    snprintf(out, cap, "%s%s", ini, fin);
}

bool decodeShuangpinPair(char a, char b, char *out, size_t cap)
{
    const char *ini = spInitial(a);
    if (!ini)
        return false;
    const char *fin = spPickFinal(ini, b);
    if (!fin)
        return false;
    spCombine(ini, fin, out, cap);
    return true;
}

bool decodeShuangpin(const char *raw, char *out, size_t cap)
{
    size_t len = strlen(raw);
    if (len < 2 || (len & 1))
        return false;
    out[0] = 0;
    for (size_t i = 0; i < len; i += 2) {
        char syl[16];
        if (!decodeShuangpinPair(raw[i], raw[i + 1], syl, sizeof(syl)))
            return false;
        size_t used = strlen(out), add = strlen(syl);
        if (used + add + 1 > cap)
            return false;
        memcpy(out + used, syl, add + 1);
    }
    return true;
}

void imeReset()
{
    g_imeRaw[0] = 0;
    g_imeResolved[0] = 0;
    g_imeChars = nullptr;
    g_imeCandCount = 0;
    g_imeSel = 0;
    g_imeMatchLen = 0;
}

bool imeHasRaw()
{
    return g_imeRaw[0] != 0;
}

bool imeCopyCand(uint8_t idx, char *out, size_t cap)
{
    if (!g_imeChars || idx >= g_imeCandCount || !out || cap < 2)
        return false;
    const char *p = ime::utf8At(g_imeChars, idx);
    if (!p)
        return false;
    size_t nb = ime::utf8CharBytes(p);
    if (!nb || nb + 1 > cap)
        return false;
    memcpy(out, p, nb);
    out[nb] = 0;
    return true;
}

void imeLoadHit(const ime::Entry *hit, size_t matchLen)
{
    g_imeChars = nullptr;
    g_imeCandCount = 0;
    g_imeSel = 0;
    g_imeMatchLen = matchLen;
    if (!hit || !hit->chars || !hit->chars[0])
        return;
    g_imeChars = hit->chars;
    size_t n = ime::utf8Count(hit->chars);
    if (n > (size_t)kImeMaxCand)
        n = (size_t)kImeMaxCand;
    g_imeCandCount = (uint8_t)n;
}

void imeRefresh()
{
    g_imeChars = nullptr;
    g_imeCandCount = 0;
    g_imeSel = 0;
    g_imeResolved[0] = 0;
    g_imeMatchLen = 0;
    if (!imeHasRaw())
        return;

    // Strip apostrophe syllable breaks used in full pinyin ("wan'hui").
    char key[kImeRawCap];
    size_t o = 0;
    for (size_t i = 0; g_imeRaw[i] && o + 1 < sizeof(key); i++) {
        if (g_imeRaw[i] == '\'')
            continue;
        key[o++] = g_imeRaw[i];
    }
    key[o] = 0;

    if (g_inputMode == INPUT_SP && decodeShuangpin(g_imeRaw, g_imeResolved, sizeof(g_imeResolved)))
        snprintf(key, sizeof(key), "%s", g_imeResolved);

    size_t matchLen = 0;
    const ime::Entry *hit = ime::findExact(key);
    if (hit)
        matchLen = strlen(key);
    else
        hit = ime::findLongestPrefix(key, &matchLen);
    if (!hit && g_inputMode == INPUT_SP) {
        hit = ime::findExact(g_imeRaw);
        if (hit)
            matchLen = strlen(g_imeRaw);
        else
            hit = ime::findLongestPrefix(g_imeRaw, &matchLen);
    }
    imeLoadHit(hit, matchLen);
}

bool inputAsciiLetter(char c)
{
    c = lowerc(c);
    return c >= 'a' && c <= 'z';
}

bool imeCanFeed(char c)
{
    return inputAsciiLetter(c) || (g_inputMode == INPUT_PY && c == '\'');
}

bool appendTextWithLimit(char *buf, uint8_t &len, size_t cap, const char *text, size_t limit = 0)
{
    size_t maxBytes = (limit > 0 && limit < cap) ? limit : (cap - 1);
    size_t n = strlen(text);
    if ((size_t)len + n > maxBytes)
        return false;
    memcpy(buf + len, text, n + 1);
    len += n;
    return true;
}

void imeFeed(char c)
{
    if (!imeCanFeed(c))
        return;
    if ((int)strlen(g_imeRaw) + 1 >= kImeRawCap)
        return;
    size_t at = strlen(g_imeRaw);
    g_imeRaw[at] = lowerc(c);
    g_imeRaw[at + 1] = 0;
    imeRefresh();
}

bool imeBackspace()
{
    size_t n = strlen(g_imeRaw);
    if (!n)
        return false;
    g_imeRaw[n - 1] = 0;
    imeRefresh();
    return true;
}

bool imeCommit(char *buf, uint8_t &len, size_t cap, size_t limit = 0)
{
    if (!imeHasRaw())
        return false;
    char candBuf[8];
    const char *out = nullptr;
    if (g_imeCandCount && imeCopyCand(g_imeSel < g_imeCandCount ? g_imeSel : 0, candBuf, sizeof(candBuf)))
        out = candBuf;
    else if (g_inputMode == INPUT_SP && g_imeResolved[0])
        out = g_imeResolved; // no hit: commit decoded full-pinyin text
    else
        out = g_imeRaw; // fallback: keep what was typed

    // Keep leftover syllables after a prefix match ("wanhui" -> 完 + leave "hui").
    char rem[kImeRawCap];
    rem[0] = 0;
    if (g_imeCandCount && g_imeMatchLen > 0) {
        if (g_inputMode == INPUT_PY && strchr(g_imeRaw, '\'')) {
            size_t kept = 0, seen = 0;
            for (size_t i = 0; g_imeRaw[i]; i++) {
                if (g_imeRaw[i] == '\'')
                    continue;
                seen++;
                if (seen == g_imeMatchLen) {
                    kept = i + 1;
                    break;
                }
            }
            while (g_imeRaw[kept] == '\'')
                kept++;
            snprintf(rem, sizeof(rem), "%s", g_imeRaw + kept);
        } else {
            const char *src = (g_inputMode == INPUT_SP && g_imeResolved[0]) ? g_imeResolved : g_imeRaw;
            if (g_imeMatchLen < strlen(src))
                snprintf(rem, sizeof(rem), "%s", src + g_imeMatchLen);
        }
    }

    bool ok = appendTextWithLimit(buf, len, cap, out, limit);
    if (ok) {
        imeReset();
        if (rem[0]) {
            snprintf(g_imeRaw, sizeof(g_imeRaw), "%s", rem);
            imeRefresh();
        }
    }
    return ok;
}

bool imePickDigit(uint8_t d, char *buf, uint8_t &len, size_t cap, size_t limit = 0)
{
    // d is 0..2 from keys 1-3; pick relative to the current page.
    if (!g_imeCandCount || d >= kImePageSize)
        return false;
    uint8_t pageBase = (uint8_t)((g_imeSel / kImePageSize) * kImePageSize);
    uint8_t idx = (uint8_t)(pageBase + d);
    if (idx >= g_imeCandCount)
        return false;
    g_imeSel = idx;
    return imeCommit(buf, len, cap, limit);
}

void imePage(int delta)
{
    if (!g_imeCandCount || g_imeCandCount <= kImePageSize)
        return;
    int pages = (g_imeCandCount + kImePageSize - 1) / kImePageSize;
    int page = (int)(g_imeSel / kImePageSize) + delta;
    while (page < 0)
        page += pages;
    page %= pages;
    int slot = (int)(g_imeSel % kImePageSize);
    int idx = page * kImePageSize + slot;
    if (idx >= (int)g_imeCandCount)
        idx = page * kImePageSize; // last page may be short
    g_imeSel = (uint8_t)idx;
}

void imePreview(char *out, size_t cap)
{
    out[0] = 0;
    if (!imeHasRaw())
        return;
    snprintf(out, cap, "%s", g_imeRaw);
    if (g_inputMode == INPUT_SP && g_imeResolved[0] && strcmp(g_imeRaw, g_imeResolved) != 0) {
        size_t used = strlen(out);
        if (used + 1 < cap)
            snprintf(out + used, cap - used, "=%s", g_imeResolved);
    }
    if (!g_imeCandCount) {
        size_t used = strlen(out);
        if (used + 1 < cap)
            snprintf(out + used, cap - used, ":?");
        return;
    }
    size_t used = strlen(out);
    if (used + 1 < cap)
        snprintf(out + used, cap - used, ":");
    // One page = kImePageSize candidates; mark selection with * ( [ ] are page keys ).
    int pageBase = (g_imeSel / kImePageSize) * kImePageSize;
    int remain = (int)g_imeCandCount - pageBase;
    int show = remain < kImePageSize ? remain : kImePageSize;
    for (int i = 0; i < show; i++) {
        int idx = pageBase + i;
        char cb[8];
        if (!imeCopyCand((uint8_t)idx, cb, sizeof(cb)))
            break;
        used = strlen(out);
        if (used + 1 < cap)
            snprintf(out + used, cap - used, "%s%d%s%s", i ? " " : "", i + 1, idx == g_imeSel ? "*" : "", cb);
    }
    if (pageBase + show < (int)g_imeCandCount) {
        used = strlen(out);
        if (used + 1 < cap)
            snprintf(out + used, cap - used, ">]");
    } else if (pageBase > 0) {
        used = strlen(out);
        if (used + 1 < cap)
            snprintf(out + used, cap - used, "<[");
    }
}

constexpr int kEmoteAdv = 18; // on-screen advance for a 16px emoji glyph (+2px gap)

// Curated palette shown in the emoji picker (labels match graphics::emotes[] exactly).
// Incoming messages still render ANY stock emoji; this only limits what we offer to send.
const char *kEmojiPalette[] = {
    "\U0001F44D", "\U0001F44E", "\U00002764\U0000FE0F", "\U0001F602", "\U0001F923", "\U0001F642",
    "\U0001F60A", "\U0001F60D", "\U0001F60E", "\U0001F609", "\U0001F62D", "\U0001F605",
    "\U0001F440", "\U0001F525", "\U0001F64F", "\U0001F4AA", "\U0001F44B", "\U0001F937",
    "\U00002753", "\U0000203C\U0000FE0F", "\U00002705", "\U00002600\U0000FE0F", "\U00002744\U0000FE0F", "\U0001F4A9"};
constexpr int kEmojiCount = sizeof(kEmojiPalette) / sizeof(kEmojiPalette[0]);

// Byte length of the UTF-8 sequence starting at lead byte c.
int utf8Len(unsigned char c)
{
    if (c < 0x80)
        return 1;
    if ((c >> 5) == 0x06)
        return 2;
    if ((c >> 4) == 0x0E)
        return 3;
    if ((c >> 3) == 0x1E)
        return 4;
    return 1;
}

// Longest emote label that is a prefix of s; returns its byte length (0 = none) and,
// via *em, the matching table entry. Emote labels all start with 0xE2 or 0xF0, so we
// only scan the table for those lead bytes (ASCII and Cyrillic never match).
int emoteMatch(const char *s, const graphics::Emote **em)
{
    unsigned char c0 = (unsigned char)s[0];
    if (c0 != 0xE2 && c0 != 0xF0)
        return 0;
    int bestLen = 0;
    const graphics::Emote *best = nullptr;
    for (int i = 0; i < graphics::numEmotes; i++) {
        const char *lab = graphics::emotes[i].label;
        int ll = (int)strlen(lab);
        if (ll > bestLen && strncmp(s, lab, ll) == 0) {
            bestLen = ll;
            best = &graphics::emotes[i];
        }
    }
    if (em)
        *em = best;
    return bestLen;
}

uint32_t utf8Cp(const char *s, int len);
bool cpInvisible(uint32_t cp);
bool flashFontCovers(uint32_t cp);

// Pixel advance for one token (stock emoji bitmap, Unifont CJK, or current font glyph).
// Shared by wrapLine / lineWidthEmotes / printLineEmotes so wrap never under-counts CJK.
int tokenAdvance(lgfx::LGFXBase *g, const char *s, int tlen, const graphics::Emote *em)
{
    if (em)
        return em->width + 2;
    char cb[5];
    int k = 0;
    for (; k < tlen && s[k]; k++)
        cb[k] = s[k];
    cb[k] = 0;
    uint32_t cp = utf8Cp(cb, k);
    if (cpInvisible(cp))
        return 0;
    // CJK / other BMP: Unifont widths (typically 16, sometimes 8). Never use
    // cyrFont textWidth here — that font only covers ASCII+Cyrillic and reports
    // a narrow tofu advance for Hanzi, so wrap would overflow into the ACK column.
    if (!flashFontCovers(cp)) {
        int gw = sdGlyphWidth(cp);
        if (gw)
            return gw + 1;
        return 16 + 1; // font missing: reserve fullwidth so we still don't overflow
    }
    return g->textWidth(cb);
}

// Copies the leading run of `s` that fits `maxW` px in the current font into `out`
// (breaking at a space when the line overflows), and returns how many bytes of `s`
// were consumed. Emoji sequences are atomic tokens of width kEmoteAdv, so they wrap
// as a unit and are never split across lines.
int wrapLine(lgfx::LGFXBase *g, const char *s, int maxW, char *out, int outCap)
{
    int consumed = 0, w = 0, spaceCut = -1;
    while (s[consumed]) {
        const graphics::Emote *em = nullptr;
        int elen = emoteMatch(s + consumed, &em);
        int tlen = elen > 0 ? elen : utf8Len((unsigned char)s[consumed]);
        int tw = tokenAdvance(g, s + consumed, tlen, elen > 0 ? em : nullptr);
        if (consumed > 0 && w + tw > maxW)
            break; // doesn't fit -> wrap here
        if (consumed + tlen > outCap - 1)
            break; // out buffer full
        consumed += tlen;
        w += tw;
        if (s[consumed - 1] == ' ')
            spaceCut = consumed;
    }
    int cut = !s[consumed] ? consumed : (spaceCut > 0 ? spaceCut : consumed);
    int dispLen = cut;
    while (dispLen > 0 && s[dispLen - 1] == ' ')
        dispLen--; // don't render the trailing break space
    memcpy(out, s, dispLen);
    out[dispLen] = 0;
    return cut > 0 ? cut : 1;
}

// Pixel width of a string with inline emoji (each emoji counts as its glyph advance).
// Decodes one UTF-8 sequence of known length into a codepoint.
uint32_t utf8Cp(const char *s, int len)
{
    unsigned char c = (unsigned char)s[0];
    if (len == 2)
        return ((c & 0x1F) << 6) | (s[1] & 0x3F);
    if (len == 3)
        return ((c & 0x0F) << 12) | ((s[1] & 0x3F) << 6) | (s[2] & 0x3F);
    if (len == 4)
        return ((c & 0x07) << 18) | ((s[1] & 0x3F) << 12) | ((s[2] & 0x3F) << 6) | (s[3] & 0x3F);
    return c;
}

// What the embedded 9x15 font actually has: ASCII plus Cyrillic. Everything
// else goes to the unicode font when present (and to the tofu box when not).
bool flashFontCovers(uint32_t cp)
{
    return cp < 0x7F || (cp >= 0x400 && cp <= 0x45F) || cp == 0x490 || cp == 0x491;
}

// Codepoints that shape neighbours but have no visual of their own — phone
// emoji lean on them heavily ("❤️" = U+2764 + FE0F). Unifont has literal
// glyphs for some, so without this they'd draw as stray boxes mid-text.
bool cpInvisible(uint32_t cp)
{
    return cp == 0xFE0E || cp == 0xFE0F                 // variation selectors (text/emoji style)
           || cp == 0x200D                              // zero-width joiner (family/profession combos)
           || (cp >= 0x1F3FB && cp <= 0x1F3FF);         // skin-tone modifiers
}

int lineWidthEmotes(lgfx::LGFXBase *g, const char *s)
{
    int w = 0;
    while (*s) {
        const graphics::Emote *em = nullptr;
        int elen = emoteMatch(s, &em);
        int tlen = elen > 0 ? elen : utf8Len((unsigned char)s[0]);
        w += tokenAdvance(g, s, tlen, elen > 0 ? em : nullptr);
        s += tlen;
    }
    return w;
}

// Draws a message-line string at (x,y) in `color`, blitting emoji bitmaps inline;
// returns the x after the last glyph (for multi-colour spans on one line).
// emojiDy nudges the bitmaps down to sit on the text's visual band (the 9x15 font
// keeps ~3px of ascender space, so a 16px emoji rides high without it).
int printLineEmotes(lgfx::LGFXBase *g, int x, int y, const char *s, uint16_t color, int emojiDy)
{
    g->setFont(&cyrFont);
    g->setTextSize(1);
    int cx = x;
    while (*s) {
        const graphics::Emote *em = nullptr;
        int elen = emoteMatch(s, &em);
        if (elen > 0 && em) {
            g->drawXBitmap(cx, y + (17 - em->height) / 2 + emojiDy, em->bitmap, em->width, em->height, color);
            cx += em->width + 2;
            s += elen;
        } else { // one non-emote UTF-8 char
            int tlen = utf8Len((unsigned char)s[0]);
            char cb[5];
            int k = 0;
            for (; k < tlen && s[k]; k++)
                cb[k] = s[k];
            cb[k] = 0;
            uint32_t cp = utf8Cp(cb, k);
            if (cpInvisible(cp)) {
                s += k;
                continue;
            }
            uint8_t bits[32];
            int gw = !flashFontCovers(cp) ? sdGlyph(cp, bits) : 0;
            if (gw) { // unicode glyph, aligned onto the emoji band
                g->drawBitmap(cx, y + (17 - 16) / 2 + emojiDy, bits, gw, 16, color);
                cx += gw + 1;
            } else {
                g->setTextColor(color);
                g->setCursor(cx, y);
                g->print(cb);
                cx += g->textWidth(cb);
            }
            s += k;
        }
    }
    return cx;
}

// Copies at most `maxBytes` of s into out without splitting a UTF-8 sequence.
void utf8Copy(char *out, const char *s, int maxBytes)
{
    int n = 0;
    while (s[n]) {
        int l = utf8Len((unsigned char)s[n]);
        if (n + l > maxBytes)
            break;
        n += l;
    }
    memcpy(out, s, n);
    out[n] = 0;
}

// Strips codepoints we can't actually draw (anything beyond ASCII, Cyrillic and the
// stock emoji bitmaps) — the 9x15 font renders those as boxes. In place.
void sanitizeDisplay(char *s)
{
    if (sdFontReady())
        return; // the unicode font draws anything in the BMP — keep names whole
    char out[32];
    int o = 0;
    const char *p = s;
    while (*p && o < (int)sizeof(out) - 5) {
        int el = emoteMatch(p, nullptr);
        if (el > 0) { // a stock emote: rendered as a bitmap
            memcpy(out + o, p, el);
            o += el;
            p += el;
            continue;
        }
        int len = utf8Len((unsigned char)*p);
        bool ok = false;
        if (len == 1) {
            ok = (unsigned char)*p >= 0x20 && (unsigned char)*p < 0x7F;
        } else if (len == 2) { // the font also covers Cyrillic
            uint32_t cp = (((unsigned char)p[0] & 0x1F) << 6) | ((unsigned char)p[1] & 0x3F);
            ok = cp >= 0x400 && cp <= 0x45F;
        }
        if (ok) {
            memcpy(out + o, p, len);
            o += len;
        }
        p += len;
    }
    out[o] = 0;
    strcpy(s, out);
}

// Short / preferred display name of a node for compact labels (channel senders,
// reaction lines, headers). Honours Settings → Device → Names; falls back to
// the node-number tail when unknown.
void shortNameOf(uint32_t num, char *out, size_t cap)
{
    meshtastic_NodeInfoLite *n = nodeByNum(num);
    if (n) {
        const char *nm = nodeListName(n);
        if (nm && nm[0]) {
            snprintf(out, cap, "%s", nm);
            sanitizeDisplay(out);
            if (out[0])
                return;
        }
    }
    snprintf(out, cap, "%04x", (unsigned)(num & 0xFFFF));
}

// --- Traceroute (Node info → T) -------------------------------------------------
// Self-contained UI client: we send TRACEROUTE_APP ourselves (local radio or
// companion BLE) and format the RouteDiscovery reply. Stock TraceRouteModule
// still runs on the mesh for hop bookkeeping; we don't use its OLED frames.
enum TraceUi : uint8_t { TRACE_IDLE = 0, TRACE_WAIT, TRACE_DONE, TRACE_ERR };
constexpr uint32_t kTraceTimeoutMs = 45000;
uint8_t g_traceState = TRACE_IDLE;
uint32_t g_traceTarget = 0;
uint32_t g_tracePktId = 0;
uint32_t g_traceStartMs = 0;
char g_traceWho[24] = {0};     // target label for the header
char g_traceResult[400] = {0}; // multi-line route text

void traceNameOf(uint32_t num, char *out, size_t cap)
{
    if (!num || num == NODENUM_BROADCAST) {
        snprintf(out, cap, "?");
        return;
    }
    shortNameOf(num, out, cap);
}

void appendTraceHop(char *out, size_t cap, uint32_t num, float snr, bool haveSnr)
{
    char name[16];
    traceNameOf(num, name, sizeof(name));
    size_t used = strlen(out);
    if (cap <= used)
        return;
    if (haveSnr && snr != 0.0f)
        snprintf(out + used, cap - used, " > %s(%.1fdB)", name, (double)snr);
    else
        snprintf(out + used, cap - used, " > %s", name);
}

void formatTraceResult(const meshtastic_RouteDiscovery *r, uint32_t target, char *out, size_t cap)
{
    out[0] = 0;
    uint32_t me = myNodeNum();
    char meName[16], tgtName[16];
    traceNameOf(me, meName, sizeof(meName));
    traceNameOf(target, tgtName, sizeof(tgtName));

    snprintf(out, cap, "%s", meName);
    if (r->route_count > 0) {
        for (uint8_t i = 0; i < r->route_count; i++) {
            bool hs = i < r->snr_towards_count && r->snr_towards[i] != INT8_MIN;
            float snr = hs ? (float)r->snr_towards[i] / 4.0f : 0.0f;
            appendTraceHop(out, cap, r->route[i], snr, hs);
        }
        bool hs = r->snr_towards_count > 0 && r->snr_towards[r->snr_towards_count - 1] != INT8_MIN;
        float snr = hs ? (float)r->snr_towards[r->snr_towards_count - 1] / 4.0f : 0.0f;
        appendTraceHop(out, cap, target, snr, hs);
    } else {
        bool hs = r->snr_towards_count > 0 && r->snr_towards[0] != INT8_MIN;
        float snr = hs ? (float)r->snr_towards[0] / 4.0f : 0.0f;
        appendTraceHop(out, cap, target, snr, hs);
    }

    size_t used = strlen(out);
    if (used + 1 < cap) {
        out[used++] = '\n';
        out[used] = 0;
    }

    snprintf(out + used, cap - used, "%s", tgtName);
    if (r->route_back_count > 0) {
        for (int8_t i = (int8_t)r->route_back_count - 1; i >= 0; i--) {
            bool hs = i < (int)r->snr_back_count && r->snr_back[i] != INT8_MIN;
            float snr = hs ? (float)r->snr_back[i] / 4.0f : 0.0f;
            appendTraceHop(out, cap, r->route_back[i], snr, hs);
        }
        bool hs = r->snr_back_count > 0 && r->snr_back[r->snr_back_count - 1] != INT8_MIN;
        float snr = hs ? (float)r->snr_back[r->snr_back_count - 1] / 4.0f : 0.0f;
        appendTraceHop(out, cap, me, snr, hs);
    } else {
        bool hs = r->snr_back_count > 0 && r->snr_back[0] != INT8_MIN;
        float snr = hs ? (float)r->snr_back[0] / 4.0f : 0.0f;
        appendTraceHop(out, cap, me, snr, hs);
    }
}

void finishTraceFail(const char *why)
{
    g_traceState = TRACE_ERR;
    snprintf(g_traceResult, sizeof(g_traceResult), "%s", why);
    playSfx(SFX_ERROR);
}

void finishTraceOk(const meshtastic_RouteDiscovery *r)
{
    formatTraceResult(r, g_traceTarget, g_traceResult, sizeof(g_traceResult));
    g_traceState = TRACE_DONE;
    playSfx(SFX_CONFIRM);
}

void handleTracePacket(const meshtastic_MeshPacket &p)
{
    if (g_traceState != TRACE_WAIT)
        return;
    if (p.decoded.portnum != meshtastic_PortNum_TRACEROUTE_APP)
        return;
    if (!p.decoded.request_id)
        return;
    if (g_tracePktId && p.decoded.request_id != g_tracePktId)
        return;

    meshtastic_RouteDiscovery r = meshtastic_RouteDiscovery_init_zero;
    if (!pb_decode_from_bytes(p.decoded.payload.bytes, p.decoded.payload.size, &meshtastic_RouteDiscovery_msg, &r)) {
        finishTraceFail("Bad reply");
        return;
    }
    finishTraceOk(&r);
}

void handleTraceRoutingFail(uint32_t reqId, uint8_t err)
{
    if (g_traceState != TRACE_WAIT || !g_tracePktId || reqId != g_tracePktId)
        return;
    char why[40];
    snprintf(why, sizeof(why), "Failed: %s", errName(err));
    finishTraceFail(why);
}

uint32_t sendTracePacket(uint32_t to)
{
    meshtastic_RouteDiscovery req = meshtastic_RouteDiscovery_init_zero;
    if (g_radioCompanion) {
        if (g_linkState != BLE_CONNECTED)
            return 0;
        meshtastic_ToRadio t = meshtastic_ToRadio_init_default;
        t.which_payload_variant = meshtastic_ToRadio_packet_tag;
        meshtastic_MeshPacket &p = t.packet;
        p.id = (uint32_t)esp_random();
        if (!p.id)
            p.id = 1;
        p.to = to;
        p.want_ack = true;
        p.which_payload_variant = meshtastic_MeshPacket_decoded_tag;
        p.decoded.portnum = meshtastic_PortNum_TRACEROUTE_APP;
        p.decoded.want_response = true;
        p.decoded.payload.size =
            pb_encode_to_bytes(p.decoded.payload.bytes, sizeof(p.decoded.payload.bytes), &meshtastic_RouteDiscovery_msg, &req);
        uint8_t buf[320];
        size_t len = pb_encode_to_bytes(buf, sizeof(buf), &meshtastic_ToRadio_msg, &t);
        if (!len || !bleQueueToRadio(buf, (uint16_t)len))
            return 0;
        return p.id;
    }
    if (!router || !service)
        return 0;
    meshtastic_MeshPacket *p = router->allocForSending();
    if (!p)
        return 0;
    p->to = to;
    p->want_ack = true;
    p->decoded.portnum = meshtastic_PortNum_TRACEROUTE_APP;
    p->decoded.want_response = true;
    p->decoded.payload.size =
        pb_encode_to_bytes(p->decoded.payload.bytes, sizeof(p->decoded.payload.bytes), &meshtastic_RouteDiscovery_msg, &req);
    uint32_t id = p->id;
    service->sendToMesh(p, RX_SRC_USER);
    return id;
}

// --- Node-menu mesh actions (Ctrl+Enter → list → result page) -------------------
enum NodeAct : uint8_t {
    NA_INFO = 0, // view local DB + request refresh (R retries on the page)
    NA_TRACE,
    NA_TELEM,
    NA_NBR,
    NA_XLOC,
    NA_XINFO,
    NA_COUNT
};
const char *const kNodeActLabel[NA_COUNT] = {
    "Node info", "Trace route", "Request telemetry", "Request neighbors", "Exchange location", "Exchange node info",
};

enum ActUi : uint8_t { ACT_IDLE = 0, ACT_WAIT, ACT_DONE, ACT_ERR };
constexpr uint32_t kActTimeoutMs = 30000;
uint8_t g_actState = ACT_IDLE;
uint32_t g_actPktId = 0;
uint32_t g_actStartMs = 0;
uint32_t g_actTarget = 0;
char g_actErr[40] = {0};

enum NbrUi : uint8_t { NBR_IDLE = 0, NBR_WAIT, NBR_DONE, NBR_ERR };
constexpr uint32_t kNbrTimeoutMs = 30000;
uint8_t g_nbrState = NBR_IDLE;
uint32_t g_nbrTarget = 0;
uint32_t g_nbrPktId = 0;
uint32_t g_nbrStartMs = 0;
meshtastic_NeighborInfo g_nbrInfo = meshtastic_NeighborInfo_init_zero;
char g_nbrErr[40] = {0};

void finishActFail(const char *why)
{
    g_actState = ACT_ERR;
    snprintf(g_actErr, sizeof(g_actErr), "%s", why);
    playSfx(SFX_ERROR);
}

void finishActOk()
{
    g_actState = ACT_DONE;
    playSfx(SFX_CONFIRM);
}

uint8_t channelForNode(uint32_t to)
{
    if (nodeDB)
        return nodeDB->getMeshNodeChannel(to);
    return 0;
}

uint32_t sendAppProtobuf(uint32_t to, meshtastic_PortNum port, const pb_msgdesc_t *fields, const void *msg, bool wantAck = true)
{
    if (!to || to == NODENUM_BROADCAST)
        return 0;
    uint8_t ch = channelForNode(to);
    if (g_radioCompanion) {
        if (g_linkState != BLE_CONNECTED)
            return 0;
        meshtastic_ToRadio t = meshtastic_ToRadio_init_default;
        t.which_payload_variant = meshtastic_ToRadio_packet_tag;
        meshtastic_MeshPacket &p = t.packet;
        p.id = (uint32_t)esp_random();
        if (!p.id)
            p.id = 1;
        p.to = to;
        p.channel = ch;
        p.want_ack = wantAck;
        p.which_payload_variant = meshtastic_MeshPacket_decoded_tag;
        p.decoded.portnum = port;
        p.decoded.want_response = true;
        p.decoded.payload.size =
            pb_encode_to_bytes(p.decoded.payload.bytes, sizeof(p.decoded.payload.bytes), fields, msg);
        uint8_t buf[380];
        size_t len = pb_encode_to_bytes(buf, sizeof(buf), &meshtastic_ToRadio_msg, &t);
        if (!len || !bleQueueToRadio(buf, (uint16_t)len))
            return 0;
        return p.id;
    }
    if (!router || !service)
        return 0;
    meshtastic_MeshPacket *p = router->allocForSending();
    if (!p)
        return 0;
    p->to = to;
    p->channel = ch;
    p->want_ack = wantAck;
    p->decoded.portnum = port;
    p->decoded.want_response = true;
    p->decoded.payload.size =
        pb_encode_to_bytes(p->decoded.payload.bytes, sizeof(p->decoded.payload.bytes), fields, msg);
    uint32_t id = p->id;
    service->sendToMesh(p, RX_SRC_USER);
    return id;
}

void finishNbrFail(const char *why)
{
    g_nbrState = NBR_ERR;
    snprintf(g_nbrErr, sizeof(g_nbrErr), "%s", why);
    playSfx(SFX_ERROR);
}

void handleNeighborPacket(const meshtastic_MeshPacket &p)
{
    if (g_nbrState != NBR_WAIT)
        return;
    if (p.decoded.portnum != meshtastic_PortNum_NEIGHBORINFO_APP)
        return;
    if (g_nbrPktId && p.decoded.request_id && p.decoded.request_id != g_nbrPktId)
        return;
    if (p.from != g_nbrTarget && !(g_nbrPktId && p.decoded.request_id == g_nbrPktId))
        return;

    meshtastic_NeighborInfo ni = meshtastic_NeighborInfo_init_zero;
    if (!pb_decode_from_bytes(p.decoded.payload.bytes, p.decoded.payload.size, &meshtastic_NeighborInfo_msg, &ni)) {
        finishNbrFail("Bad reply");
        return;
    }
    g_nbrInfo = ni;
    g_nbrState = NBR_DONE;
    playSfx(SFX_CONFIRM);
}

void handleNbrRoutingFail(uint32_t reqId, uint8_t err)
{
    if (g_nbrState != NBR_WAIT || !g_nbrPktId || reqId != g_nbrPktId)
        return;
    char why[40];
    snprintf(why, sizeof(why), "Failed: %s", errName(err));
    finishNbrFail(why);
}

void handleActRoutingFail(uint32_t reqId, uint8_t err)
{
    if (g_actState != ACT_WAIT || !g_actPktId || reqId != g_actPktId)
        return;
    char why[40];
    snprintf(why, sizeof(why), "Failed: %s", errName(err));
    finishActFail(why);
}

void handleActReply(const meshtastic_MeshPacket &p)
{
    if (g_actState != ACT_WAIT || p.from != g_actTarget)
        return;
    if (g_actPktId && p.decoded.request_id && p.decoded.request_id != g_actPktId)
        return;
    meshtastic_PortNum port = p.decoded.portnum;
    if (port == meshtastic_PortNum_TELEMETRY_APP || port == meshtastic_PortNum_NODEINFO_APP ||
        port == meshtastic_PortNum_POSITION_APP)
        finishActOk();
}

} // namespace

void AdvUI::requestTelemetry(uint32_t to)
{
    actKind = NA_TELEM;
    g_actTarget = to;
    g_actErr[0] = 0;
    g_actPktId = 0;
    g_actStartMs = millis();
    g_actState = ACT_WAIT;
    meshtastic_Telemetry t = meshtastic_Telemetry_init_zero;
    t.which_variant = meshtastic_Telemetry_device_metrics_tag;
    uint32_t id = sendAppProtobuf(to, meshtastic_PortNum_TELEMETRY_APP, &meshtastic_Telemetry_msg, &t);
    if (!id)
        finishActFail(g_radioCompanion && g_linkState != BLE_CONNECTED ? "BLE not linked" : "Send failed");
    else {
        g_actPktId = id;
        playSfx(SFX_SEND);
    }
    mode = MODE_ACTRESULT;
}

void AdvUI::requestNodeInfo(uint32_t to)
{
    // Same screen as "view": show the local snapshot immediately, and ask the
    // mesh for a fresh User so names/flags refresh when the reply lands.
    infoScroll = 0;
    mode = MODE_NODEINFO;
    actKind = NA_INFO;
    g_actTarget = to;
    g_actErr[0] = 0;
    g_actPktId = 0;
    g_actStartMs = millis();
    if (!to || to == myNodeNum()) {
        g_actState = ACT_IDLE; // nothing to request from self / invalid
        return;
    }
    g_actState = ACT_WAIT;
    meshtastic_User u = meshtastic_User_init_zero;
    uint32_t id = sendAppProtobuf(to, meshtastic_PortNum_NODEINFO_APP, &meshtastic_User_msg, &u);
    if (!id) {
        g_actState = ACT_ERR;
        snprintf(g_actErr, sizeof(g_actErr), "%s",
                 g_radioCompanion && g_linkState != BLE_CONNECTED ? "BLE not linked" : "Send failed");
        playSfx(SFX_ERROR);
        return;
    }
    g_actPktId = id;
    playSfx(SFX_SEND);
}

void AdvUI::exchangeNodeInfo(uint32_t to)
{
    actKind = NA_XINFO;
    g_actTarget = to;
    g_actErr[0] = 0;
    g_actPktId = 0;
    g_actStartMs = millis();
    g_actState = ACT_WAIT;
    if (!g_radioCompanion && nodeInfoModule) {
        nodeInfoModule->sendOurNodeInfo(to, true, channelForNode(to), true);
        g_actPktId = 0;
        playSfx(SFX_SEND);
        mode = MODE_ACTRESULT;
        return;
    }
    uint32_t id = sendAppProtobuf(to, meshtastic_PortNum_NODEINFO_APP, &meshtastic_User_msg, &owner);
    if (!id)
        finishActFail(g_radioCompanion && g_linkState != BLE_CONNECTED ? "BLE not linked" : "Send failed");
    else {
        g_actPktId = id;
        playSfx(SFX_SEND);
    }
    mode = MODE_ACTRESULT;
}

void AdvUI::exchangeLocation(uint32_t to)
{
    actKind = NA_XLOC;
    g_actTarget = to;
    g_actErr[0] = 0;
    g_actPktId = 0;
    g_actStartMs = millis();
    g_actState = ACT_WAIT;
    if (!g_radioCompanion && positionModule) {
        positionModule->sendOurPosition(to, true, channelForNode(to));
        g_actPktId = 0;
        playSfx(SFX_SEND);
        mode = MODE_ACTRESULT;
        return;
    }
    meshtastic_Position pos = localPosition;
    uint32_t id = sendAppProtobuf(to, meshtastic_PortNum_POSITION_APP, &meshtastic_Position_msg, &pos);
    if (!id)
        finishActFail(g_radioCompanion && g_linkState != BLE_CONNECTED ? "BLE not linked" : "Send failed");
    else {
        g_actPktId = id;
        playSfx(SFX_SEND);
    }
    mode = MODE_ACTRESULT;
}

void AdvUI::startNeighborReq(uint32_t to)
{
    if (!to || to == NODENUM_BROADCAST || to == myNodeNum()) {
        g_nbrTarget = to;
        g_nbrInfo = meshtastic_NeighborInfo_init_zero;
        finishNbrFail(to == myNodeNum() ? "Cannot ask self" : "Invalid node");
        nbrScroll = 0;
        mode = MODE_NEIGHBORS;
        return;
    }
    g_nbrTarget = to;
    g_nbrInfo = meshtastic_NeighborInfo_init_zero;
    g_nbrErr[0] = 0;
    g_nbrPktId = 0;
    g_nbrStartMs = millis();
    g_nbrState = NBR_WAIT;
    nbrScroll = 0;
    meshtastic_NeighborInfo req = meshtastic_NeighborInfo_init_zero;
    req.neighbors_count = 1;
    req.neighbors[0].node_id = 0;
    req.neighbors[0].snr = 0;
    uint32_t id = sendAppProtobuf(to, meshtastic_PortNum_NEIGHBORINFO_APP, &meshtastic_NeighborInfo_msg, &req);
    if (!id)
        finishNbrFail(g_radioCompanion && g_linkState != BLE_CONNECTED ? "BLE not linked" : "Failed to send");
    else {
        g_nbrPktId = id;
        playSfx(SFX_SEND);
    }
    mode = MODE_NEIGHBORS;
}

void AdvUI::runNodeAction(int act)
{
    uint32_t to = selectedNum;
    if (act == NA_INFO) {
        requestNodeInfo(to);
        return;
    }
    if (act == NA_TRACE) {
        startTrace(to);
        return;
    }
    if (!to || to == myNodeNum()) {
        actKind = (uint8_t)act;
        g_actTarget = to;
        finishActFail(to == myNodeNum() ? "Not for self" : "Invalid node");
        mode = MODE_ACTRESULT;
        return;
    }
    switch (act) {
    case NA_TELEM: requestTelemetry(to); break;
    case NA_NBR: startNeighborReq(to); break;
    case NA_XLOC: exchangeLocation(to); break;
    case NA_XINFO: exchangeNodeInfo(to); break;
    default: break;
    }
}

AdvUI::AdvUI() : concurrency::OSThread("advui") {}

// Screen auto-off cuts the display power rail (GPIO38 feeds panel + backlight —
// there is no separately dimmable backlight on this board), so waking needs a
// full panel re-init: the ST7789 loses its config with the rail.
void AdvUI::screenSleep()
{
    screenOn = false;
    digitalWrite(38, LOW);
    // With the panel rail down the CPU at 240 MHz is the biggest remaining
    // draw. Idle in the pocket runs fine at 80: on the S3 the APB bus stays at
    // 80 MHz regardless, so LoRa SPI, I2C and BLE timing are untouched — only
    // the core slows. On USB we're charging anyway, and full speed keeps the
    // dev/serial tooling snappy.
    if (!HWCDC::isPlugged()) {
        setCpuFrequencyMhz(80);
        bleAdvSlow(true); // a pocket device doesn't need 100 ms discoverability
        LOG_INFO("advui: screen sleep, cpu 80 MHz");
    } else
        LOG_INFO("advui: screen sleep (on USB, cpu stays 240)");
}

void AdvUI::screenWake()
{
    setCpuFrequencyMhz(240); // full speed first — the panel re-init is timing-heavy
    bleAdvSlow(false);
    digitalWrite(38, HIGH);
    delay(20); // let the rail settle before talking to the panel
    display.init();
    display.setRotation(1);
    screenOn = true;
    lastActivityMs = millis();
    LOG_INFO("advui: screen wake");
}

void AdvUI::initHardware()
{
    pinMode(38, OUTPUT); // display power/backlight rail — steady HIGH, not PWM
    digitalWrite(38, HIGH);

    bool ok = display.init();
    display.setRotation(1); // landscape 240x135
    display.fillScreen(0x0000);
    lastActivityMs = millis();

    // 8-bit (rgb332) frame buffer: 32KB instead of 64KB. The full 16-bit buffer
    // starved the internal DMA pool so PKI crypto (esp-aes) couldn't allocate and
    // DMs failed to send. Colours coarsen slightly but stay recognisable.
    //
    // The buffer is static RAM, not createSprite(): a 32KB contiguous malloc can
    // fail on a fragmented heap (WiFi+MQTT setups), and the direct-draw fallback
    // repaints the panel at 5 Hz — the "blinking screen" users reported. A static
    // buffer costs the same RAM but can never fail or fragment.
    static uint8_t fb[240 * 135];
    canvas.setColorDepth(8);
    canvas.setBuffer(fb, display.width(), display.height(), 8);
    haveCanvas = true;
    LOG_INFO("advui: UI up init=%d %dx%d canvas=%d", (int)ok, display.width(), display.height(),
             (int)haveCanvas);

    // Silence the stock ExternalNotificationModule: on this HAS_I2S board its default
    // config beeps the codec on every received message (channel broadcasts included).
    // We drive our own per-event sounds instead (see playSfx()).
    moduleConfig.external_notification.enabled = false;

#ifdef HAS_NEOPIXEL
    // Boot self-test: cycle red -> green -> blue so it's unmistakable the LED works.
    rgbLedWrite(NEOPIXEL_DATA, 90, 0, 0);
    delay(250);
    rgbLedWrite(NEOPIXEL_DATA, 0, 90, 0);
    delay(250);
    rgbLedWrite(NEOPIXEL_DATA, 0, 0, 90);
    delay(250);
    rgbLedWrite(NEOPIXEL_DATA, 0, 0, 0);
#endif

    loadRadioCfg();
    loadUiCfg();
    applySfxGain(); // honour persisted master volume before the boot chime
    kb.begin();
    kbMissing = !kb.present(); // classic Cardputer / dead controller -> notice screen
    if (!kbMissing)
        LOG_INFO("advui: keyboard ready");

    sdFontInit(); // flash font partition (or /unifont.bin on SD) unlocks full-BMP text
    loadMsgs(); // restore the saved conversation from flash
    if (g_radioCompanion) {
        // The companion is a terminal to another node: free the RAM the stock BT
        // peripheral would take (no phone connects to us) — SMP pairing on the
        // central link needs that heap. Peripheral is already parked by
        // advuiPrepareCompanionBoot(); BLEDevice::init is deferred until the
        // first scan/connect so a bad stack init can't black-screen the splash.
        config.bluetooth.enabled = false;
    }
    bootMs = millis();
    drawSplash(); // branded splash instead of black while the mesh comes up
    playSfx(SFX_BOOT);
}

// No TCA8418 answered on the keyboard bus: almost certainly this firmware was
// flashed onto a classic Cardputer (GPIO-matrix keyboard) instead of the ADV.
// Say so plainly — the engine still runs, so the phone app keeps working.
void AdvUI::drawKbMissing()
{
    lgfx::LGFXBase *g = haveCanvas ? static_cast<lgfx::LGFXBase *>(&canvas) : static_cast<lgfx::LGFXBase *>(&display);
    g->fillScreen(0x0000);
    g->setFont(&lgfx::fonts::Font0);
    g->setTextSize(1);
    g->setTextColor(0xF800);
    const char *t1 = "KEYBOARD NOT FOUND";
    g->setCursor((240 - g->textWidth(t1)) / 2, 24);
    g->print(t1);
    g->setTextColor(0xFFFF);
    const char *t2 = "This build is for the Cardputer ADV";
    g->setCursor((240 - g->textWidth(t2)) / 2, 52);
    g->print(t2);
    g->setTextColor(0x8410);
    const char *t3 = "The classic Cardputer isn't supported";
    g->setCursor((240 - g->textWidth(t3)) / 2, 68);
    g->print(t3);
    const char *t4 = "Mesh engine is up: the phone app works";
    g->setCursor((240 - g->textWidth(t4)) / 2, 96);
    g->print(t4);
    if (haveCanvas)
        canvas.pushSprite(0, 0);
}

void AdvUI::drawSplash()
{
    lgfx::LGFXBase *g = haveCanvas ? static_cast<lgfx::LGFXBase *>(&canvas) : static_cast<lgfx::LGFXBase *>(&display);

    g->fillScreen(0x0000);

    g->setFont(&lgfx::fonts::FreeSansBold9pt7b);
    g->setTextSize(2);
    g->setTextColor(0xFFFF);
    const char *t1 = "Meshtastic";
    g->setCursor((240 - g->textWidth(t1)) / 2, 34);
    g->print(t1);

    g->setTextColor(0x07FF); // cyan
    const char *t2 = "ADV";
    g->setCursor((240 - g->textWidth(t2)) / 2, 66);
    g->print(t2);

    g->drawFastHLine(70, 98, 100, 0x045F); // thin accent divider

    g->setFont(&lgfx::fonts::Font0);
    g->setTextSize(1);
    g->setTextColor(0x8410);
    const char *t3 = "Cardputer";
    g->setCursor((240 - g->textWidth(t3)) / 2, 112);
    g->print(t3);

    // Which build is this? Saves everyone the "which version are you on"
    // round-trip — ours from the release tag, plus the engine underneath.
    g->setTextColor(0x630C);
    char vline[48];
    snprintf(vline, sizeof(vline), "%s  ·  mesh %s", ADVUI_VERSION, optstr(APP_VERSION_SHORT));
    g->setCursor((240 - g->textWidth(vline)) / 2, 126);
    g->print(vline);

    if (haveCanvas)
        canvas.pushSprite(0, 0);
}

// Picks incoming text messages out of the FromRadio stream and files them in the
// ring. Everything else (config, node DB, telemetry, ...) is ignored here.
void AdvUI::onMeshPacket(const meshtastic_FromRadio &fr)
{
    handleFromRadio(fr);
    uiDirty = true; // a handled packet is one of the events a frame is worth drawing for
}

void AdvUI::handleFromRadio(const meshtastic_FromRadio &fr)
{
    if (fr.which_payload_variant != meshtastic_FromRadio_packet_tag)
        return;
    const meshtastic_MeshPacket &p = fr.packet;
    seenNote(p.from); // ledger sees every sender, whatever the engine stamps
    if (p.which_payload_variant != meshtastic_MeshPacket_decoded_tag)
        return;

    // A routing response carrying our request id is the ACK/NAK for a sent message.
    // Decode it: error_reason NONE = delivered, anything else (no route, no ack,
    // max retransmit, ...) = failed. Route request/reply variants aren't acks.
    if (p.decoded.portnum == meshtastic_PortNum_ROUTING_APP && p.decoded.request_id) {
        meshtastic_Routing routing = meshtastic_Routing_init_zero;
        bool ok = pb_decode_from_bytes(p.decoded.payload.bytes, p.decoded.payload.size, &meshtastic_Routing_msg, &routing);
        if (ok && routing.which_variant == meshtastic_Routing_error_reason_tag) {
            bool delivered = routing.error_reason == meshtastic_Routing_Error_NONE;
            ackMsg(p.decoded.request_id, delivered ? MSG_DELIVERED : MSG_FAILED, (uint8_t)routing.error_reason);
            if (!delivered) {
                handleTraceRoutingFail(p.decoded.request_id, (uint8_t)routing.error_reason);
                handleNbrRoutingFail(p.decoded.request_id, (uint8_t)routing.error_reason);
                handleActRoutingFail(p.decoded.request_id, (uint8_t)routing.error_reason);
            }
        }
        return;
    }

    if (p.decoded.portnum == meshtastic_PortNum_TRACEROUTE_APP) {
        handleTracePacket(p);
        return;
    }
    if (p.decoded.portnum == meshtastic_PortNum_NEIGHBORINFO_APP) {
        handleNeighborPacket(p);
        return;
    }
    if (p.decoded.portnum == meshtastic_PortNum_TELEMETRY_APP || p.decoded.portnum == meshtastic_PortNum_NODEINFO_APP ||
        p.decoded.portnum == meshtastic_PortNum_POSITION_APP) {
        handleActReply(p);
        return;
    }

    if (p.decoded.portnum != meshtastic_PortNum_TEXT_MESSAGE_APP)
        return;

    char text[236]; // sized like Msg.text: the full wire payload fits
    size_t n = p.decoded.payload.size;
    if (n > sizeof(text) - 1)
        n = sizeof(text) - 1;
    memcpy(text, p.decoded.payload.bytes, n);
    text[n] = 0;

    uint32_t me = myNodeNum();

    // A tapback: attach to the target message instead of adding a bubble. Quiet by
    // design (no unread/beep) — just a LED blink so it isn't missed entirely.
    if (p.decoded.emoji && p.decoded.reply_id) {
        if (p.from != me) {
            addReaction(p.decoded.reply_id, p.from, text);
#ifdef HAS_NEOPIXEL
            flashLed(60, 40, 90); // soft violet: a reaction, not a message
#endif
        }
        return;
    }

    bool unread = p.from != me && (p.to == me || p.to == NODENUM_BROADCAST); // DM to us, or a channel broadcast
    // Our own broadcasts are delivered back to us locally (loopbackOk), and that echo
    // runs SYNCHRONOUSLY inside sendTextPacket() — before sendChannel() tags the message
    // MSG_SENT. Storing the echo as MSG_IN would then win the id dedupe in addMsg() and
    // the "sent" check would never draw. So stamp our own echoed sends with their real
    // outgoing status: MSG_SENDING until the engine's routing result (implicit ack for
    // broadcasts, end-to-end ACK for DMs) flips it via ackMsg().
    uint8_t status = MSG_IN;
    if (p.from == me)
        status = MSG_SENDING;
    // keep the id (reactions/replies reference it) and the reply link (draws the quote)
    addMsg(p.from, p.to, p.channel, p.rx_time, unread, text, p.id, status, p.decoded.reply_id);

    if (unread) {
        bool fav = (p.to == NODENUM_BROADCAST) ? chanFav(p.channel) : (!g_radioCompanion && nodeDB && nodeDB->isFavorite(p.from));
#ifdef HAS_NEOPIXEL
        // LED flash on any incoming: green from a favourite, blue otherwise.
        if (fav)
            flashLed(0, 90, 20);
        else
            flashLed(0, 20, 90);
#endif
#ifdef HAS_I2S
        // Stock Mesh Kit ringtone; favourites get a bright lead-in first.
        playSfx(fav ? SFX_FAV : SFX_MSG);
#endif
    }
}

// Builds and transmits a text packet (DM with PKI, or channel broadcast) and returns
// its packet id. replyId + asEmoji turn it into a reaction (tapback) on that message.
static uint32_t sendTextPacket(uint32_t to, const char *text, int chIdx = 0, uint32_t replyId = 0, bool asEmoji = false)
{
    if (g_radioCompanion) { // ship it over BLE: the node's radio does routing/PKI itself
        if (g_linkState != BLE_CONNECTED)
            return 0;
        meshtastic_ToRadio t = meshtastic_ToRadio_init_default;
        t.which_payload_variant = meshtastic_ToRadio_packet_tag;
        meshtastic_MeshPacket &p = t.packet;
        p.id = (uint32_t)esp_random();
        if (!p.id)
            p.id = 1;
        p.to = to;
        p.want_ack = to != NODENUM_BROADCAST;
        if (to == NODENUM_BROADCAST)
            p.channel = chIdx;
        p.which_payload_variant = meshtastic_MeshPacket_decoded_tag;
        p.decoded.portnum = meshtastic_PortNum_TEXT_MESSAGE_APP;
        size_t n = strlen(text);
        if (n > sizeof(p.decoded.payload.bytes))
            n = sizeof(p.decoded.payload.bytes);
        memcpy(p.decoded.payload.bytes, text, n);
        p.decoded.payload.size = n;
        if (replyId) {
            p.decoded.reply_id = replyId;
            if (asEmoji)
                p.decoded.emoji = 1;
        }
        if (to != NODENUM_BROADCAST) { // a DM to a key-capable node must be marked PKI
            for (int i = 0; i < g_compNodeCount; i++)
                if (g_compNodes[i].num == to && g_compNodes[i].hasKey) {
                    p.pki_encrypted = true;
                    p.channel = 0;
                    break;
                }
        }
        uint8_t buf[320];
        size_t len = pb_encode_to_bytes(buf, sizeof(buf), &meshtastic_ToRadio_msg, &t);
        if (!len || !bleQueueToRadio(buf, (uint16_t)len))
            return 0;
        return p.id;
    }

    if (!router || !service)
        return 0;
    meshtastic_MeshPacket *p = router->allocForSending();
    p->to = to;
    p->decoded.portnum = meshtastic_PortNum_TEXT_MESSAGE_APP;
    p->decoded.dest = to;
    size_t n = strlen(text);
    if (n > sizeof(p->decoded.payload.bytes))
        n = sizeof(p->decoded.payload.bytes);
    memcpy(p->decoded.payload.bytes, text, n);
    p->decoded.payload.size = n;
    if (replyId) {
        p->decoded.reply_id = replyId;
        if (asEmoji)
            p->decoded.emoji = 1;
    }

    if (to == NODENUM_BROADCAST) {
        p->channel = chIdx;
        // want_ack on a broadcast is what the phone app does: the engine then
        // tracks it with implicit acks (a heard rebroadcast confirms, silence
        // retransmits up to 3x, then NAKs "max retransmission") and reports the
        // result back with our request id — ackMsg() turns that into the green
        // check / red x. Without it the engine never says anything and the
        // message sits at the terminal cyan "sent" forever (field report: the
        // app showed delivery state, the device could not).
        p->want_ack = true;
    } else {
        p->want_ack = true;
        // A DM to a key-capable node must be PKI-encrypted (stock forces this); without
        // it the recipient on a modern mesh won't accept/ack the message.
        meshtastic_NodeInfoLite *node = nodeDB ? nodeDB->getMeshNode(to) : nullptr;
        if (node && node->public_key.size == 32) {
            p->pki_encrypted = true;
            p->channel = 0;
        }
    }

    uint32_t id = p->id;
    service->sendToMesh(p, RX_SRC_LOCAL, true); // ccToPhone: a connected phone mirrors our sends
    return id;
}

// Remote admin over the companion link: an AdminMessage addressed to the linked
// node itself, exactly how the phone app configures it. Arriving via the node's
// own client API counts as local admin, so no session key or admin channel is
// needed on the node side.
static bool sendAdminToNode(const meshtastic_AdminMessage &adm)
{
    if (!g_radioCompanion || g_linkState != BLE_CONNECTED || !g_linkMyNode)
        return false;
    meshtastic_ToRadio t = meshtastic_ToRadio_init_default;
    t.which_payload_variant = meshtastic_ToRadio_packet_tag;
    meshtastic_MeshPacket &p = t.packet;
    p.id = (uint32_t)esp_random();
    if (!p.id)
        p.id = 1;
    p.to = g_linkMyNode;
    p.which_payload_variant = meshtastic_MeshPacket_decoded_tag;
    p.decoded.portnum = meshtastic_PortNum_ADMIN_APP;
    p.decoded.payload.size =
        pb_encode_to_bytes(p.decoded.payload.bytes, sizeof(p.decoded.payload.bytes), &meshtastic_AdminMessage_msg, &adm);
    if (!p.decoded.payload.size)
        return false;
    uint8_t buf[320];
    size_t len = pb_encode_to_bytes(buf, sizeof(buf), &meshtastic_ToRadio_msg, &t);
    return len && bleQueueToRadio(buf, (uint16_t)len);
}

// Sends a text DM to a node and adds it to our own thread immediately (status
// "sending"); the delivery ACK later flips it to "delivered" via ackMsg().
void AdvUI::sendMessage(uint32_t to, const char *text, uint32_t replyId)
{
    uint32_t id = sendTextPacket(to, text, 0, replyId);
    if (!id)
        return;
    uint32_t me = myNodeNum();
    addMsg(me, to, 0, getTime(false), false, text, id, MSG_SENDING, replyId);
}

// Sends a text broadcast to a channel and adds it to that channel's thread.
void AdvUI::sendChannel(int chIdx, const char *text, uint32_t replyId)
{
    uint32_t id = sendTextPacket(NODENUM_BROADCAST, text, chIdx, replyId);
    if (!id)
        return;
    uint32_t me = myNodeNum();
    addMsg(me, NODENUM_BROADCAST, chIdx, getTime(false), false, text, id, MSG_SENT, replyId); // no ack for broadcast
}

// Sends a tapback on the message at ring index msgIdx and records it locally.
void AdvUI::sendReaction(int msgIdx, const char *label)
{
    if (msgIdx < 0 || msgIdx >= kMaxMsgs)
        return;
    Msg &m = g_msgs[msgIdx];
    if (!m.id) {
        LOG_INFO("advui: can't react - message has no packet id (pre-update history)");
        return;
    }
    uint32_t id = (selectedChannel >= 0) ? sendTextPacket(NODENUM_BROADCAST, label, selectedChannel, m.id, true)
                                         : sendTextPacket(selectedNum, label, 0, m.id, true);
    if (!id)
        return;
    uint32_t me = myNodeNum();
    addReaction(m.id, me, label);
    playSfx(SFX_SEND);
}

// Fills out[] with node-DB indices matching query (all if query is null/empty),
// in the default sorted order. Returns the count (capped at max).
int AdvUI::buildNodeList(uint16_t *out, int max, const char *query)
{
    int count = 0;
    uint32_t me = myNodeNum();

    if (g_radioCompanion) { // companion: nodes come from the BLE config stream
        for (int i = 0; i < g_compNodeCount && count < max; i++) {
            const CompNode &c = g_compNodes[i];
            if (c.num == me)
                continue;
            if (!companionPassesFilter(c))
                continue;
            if (query && query[0]) {
                // Match either name form so search still works when display is Short/ID.
                if (!ciContains(c.longName[0] ? c.longName : "", query) &&
                    !ciContains(c.shortName[0] ? c.shortName : "", query)) {
                    char id[12];
                    snprintf(id, sizeof(id), "!%08x", (unsigned)c.num);
                    if (!ciContains(id, query))
                        continue;
                }
            }
            out[count++] = (uint16_t)i;
        }
        std::sort(out, out + count, [](uint16_t a, uint16_t b) { // unread first, then freshest
            bool ua = hasUnreadFrom(g_compNodes[a].num), ub = hasUnreadFrom(g_compNodes[b].num);
            if (ua != ub)
                return ua;
            return g_compNodes[a].lastHeard > g_compNodes[b].lastHeard;
        });
        return count;
    }

    if (!nodeDB)
        return 0;
    size_t total = nodeDB->getNumMeshNodes();
    for (size_t i = 0; i < total && count < max; i++) {
        meshtastic_NodeInfoLite *node = nodeDB->getMeshNodeByIndex(i);
        if (!node)
            continue;
        if (node->num == me)
            continue; // don't list ourselves — you don't message yourself
        if (!nodePassesFilter(node))
            continue;
        if (query && query[0]) {
            const char *name = nodeListName(node);
            char id[12];
            snprintf(id, sizeof(id), "!%08x", (unsigned)node->num);
            if (!ciContains(name[0] ? name : "", query) && !ciContains(node->long_name, query) &&
                !ciContains(node->short_name, query) && !ciContains(id, query))
                continue;
        }
        out[count++] = (uint16_t)i;
    }
    std::sort(out, out + count, nodeLess);
    return count;
}

// Fills chanList[] with enabled channels (query-matched), favourites first.
int AdvUI::buildChannels(const char *query)
{
    int count = 0;
    for (int i = 0; i < 8 && count < 8; i++) {
        if (!chanEnabled(i))
            continue;
        if (!channelPassesFilter(i))
            continue;
        if (query && query[0]) {
            const char *name = chanName(i);
            if (!ciContains(name && name[0] ? name : "", query))
                continue;
        }
        chanList[count++] = (uint8_t)i;
    }
    std::stable_sort(chanList, chanList + count, [](uint8_t a, uint8_t b) { return chanFav(a) && !chanFav(b); });
    return count;
}

void AdvUI::drawChannelRow(int chIdx, int y)
{
    lgfx::LGFXBase *g = haveCanvas ? static_cast<lgfx::LGFXBase *>(&canvas) : static_cast<lgfx::LGFXBase *>(&display);

    int nameX = 4;
    if (hasUnreadChannel(chIdx)) {
        int ex = 4, ey = y + 5;
        g->drawRect(ex, ey, 11, 8, 0xF800);
        g->drawLine(ex, ey, ex + 5, ey + 4, 0xF800);
        g->drawLine(ex + 10, ey, ex + 5, ey + 4, 0xF800);
        nameX = 18;
    }
    char nm[24];
    snprintf(nm, sizeof(nm), "#%s", chanName(chIdx));
    fitWidthEmotes(g, nm, 232 - nameX);
    printLineEmotes(g, nameX, y + 1, nm, chanFav(chIdx) ? 0xFFE0 : 0x07FF, 1);
}

// Opens the combined-list entry (channels first, then filtered nodes).
// Ring index of the first (chronological) unread message in the currently open thread,
// or -1 if there are none. Read the read flag BEFORE markRead*, i.e. call on open.
int AdvUI::firstUnreadIdx()
{
    bool isChan = selectedChannel >= 0;
    for (int i = 0; i < g_msgCount; i++) {
        int idx = i;
        Msg &m = g_msgs[idx];
        if (m.read)
            continue;
        bool match = isChan ? (m.to == NODENUM_BROADCAST && m.ch == selectedChannel)
                            : (m.from == selectedNum && m.to != NODENUM_BROADCAST);
        if (match)
            return idx;
    }
    return -1;
}

// Ring index of the back-th newest message in the open thread (0 = newest), or -1.
int AdvUI::matchedFromNewest(int back)
{
    bool isChan = selectedChannel >= 0;
    int seen = 0;
    for (int i = g_msgCount - 1; i >= 0; i--) {
        int idx = i;
        Msg &m = g_msgs[idx];
        bool match = isChan ? (m.to == NODENUM_BROADCAST && m.ch == selectedChannel)
                            : ((m.from == selectedNum || m.to == selectedNum) && m.to != NODENUM_BROADCAST);
        if (match && seen++ == back)
            return idx;
    }
    return -1;
}

// Stage the archive slice for `depth` archived messages above the seam. The
// staged window is the oldest-most 16 of those; the gap up to the seam (if
// any) stays unrendered, and the live ring renders only when the slice
// touches the seam — one continuous timeline either way. The view anchor
// keeps the screen position stable across restagings, so sliding the window
// feels like plain scrolling, never like a page swap.
void AdvUI::histStage(int depth)
{
    if (depth <= 0) {
        histExit();
        return;
    }
    if (histAvail >= 0 && depth > histAvail)
        depth = histAvail;
    bool isChan = selectedChannel >= 0;
    int sliceLen = depth < kHistWin ? depth : kHistWin;
    int skipNewest = depth - sliceLen; // matches between the slice and the seam
    int got = histLoadSlice(isChan, (uint8_t)(isChan ? selectedChannel : 0), selectedNum, skipNewest, sliceLen);
    if (got <= 0)
        return; // racing purge/compaction: keep the current window
    histDepth = depth;
    histCount = got;
    histSeam = (skipNewest == 0); // touching the seam: render the live ring after the slice
}

void AdvUI::histExit()
{
    histDepth = 0;
    histCount = 0;
    histSeam = true;
    chatScroll = 0; // pinned back to the live newest
    viewAnchorId = 0;
    lastDrawScroll = 0;
}

void AdvUI::openEntry(int s)
{
    nodeReturn = (mode == MODE_PICKER) ? MODE_PICKER : MODE_NODES;
    chatScroll = 0;          // default: pinned to the newest message
    chatAnchorMsgIdx = -1;
    reactSel = -1;
    reactStrip = false;
    pendingReplyId = 0;
    histDepth = 0;           // live view; archive re-counted lazily per thread
    histCount = 0;
    histSeam = true;
    histAvail = -1;
    chatAtTop = false;
    viewAnchorId = 0;
    lastDrawScroll = 0;
    if (s < chanCount) {
        selectedChannel = chanList[s];
        chatAnchorMsgIdx = firstUnreadIdx(); // jump target; read flags clear as lines get seen
        mode = MODE_NODE;
    } else if (nodeDB) {
        meshtastic_NodeInfoLite *node = nodeAt(filtered[s - chanCount]);
        if (node) {
            selectedChannel = -1;
            selectedNum = node->num;
            chatAnchorMsgIdx = firstUnreadIdx();
            mode = MODE_NODE;
        }
    }
}

// Removes every message of a conversation from the ring (compacting it), plus any
// now-orphaned reactions, and persists. Channel = its broadcasts; DM = both directions.
void AdvUI::openNodeMenu(int s)
{
    if (s < chanCount)
        return; // channels have no per-node action menu
    meshtastic_NodeInfoLite *node = nodeAt(filtered[s - chanCount]);
    if (!node)
        return;
    menuReturn = (mode == MODE_PICKER) ? MODE_PICKER : MODE_NODES;
    nodeReturn = menuReturn;
    selectedChannel = -1;
    selectedNum = node->num;
    actSel = 0;
    actScroll = 0;
    infoScroll = 0;
    mode = MODE_NODEMENU;
}

void AdvUI::deleteConversation(const Conv &c)
{
    int w = 0;
    for (int r = 0; r < g_msgCount; r++) {
        Msg &m = g_msgs[r];
        bool mine = c.isChan ? (m.to == NODENUM_BROADCAST && m.ch == c.ch)
                             : (m.to != NODENUM_BROADCAST && (m.from == c.node || m.to == c.node));
        if (mine)
            continue; // drop it
        if (w != r) {
            g_msgs[w] = m;
            g_msgReply[w] = g_msgReply[r];
        }
        w++;
    }
    g_msgCount = w;
    // drop reactions whose target message no longer exists
    int rw = 0;
    for (int r = 0; r < g_reactCount; r++) {
        bool live = false;
        for (int i = 0; i < g_msgCount; i++)
            if (g_msgs[i].id && g_msgs[i].id == g_reacts[r].msgId) {
                live = true;
                break;
            }
        if (live) {
            if (rw != r)
                g_reacts[rw] = g_reacts[r];
            rw++;
        }
    }
    g_reactCount = rw;
    g_reactNext = rw % kMaxReacts;
    g_msgsDirty = true;
    saveMsgs();
    histPurge(c.isChan, c.ch, c.node); // erase means erase: the flash archive too
}

void AdvUI::favEntry(int s, bool on)
{
    if (s < chanCount) {
        int ci = chanList[s];
        if (on)
            g_favChannels |= (1u << ci);
        else
            g_favChannels &= ~(1u << ci);
        g_msgsDirty = true; // persisted alongside the messages
    } else if (nodeDB && !g_radioCompanion) { // node favourites live in the local DB only
        meshtastic_NodeInfoLite *node = nodeAt(filtered[s - chanCount]);
        if (node)
            nodeDB->set_favorite(on, node->num);
    }
}

// Collects one entry per conversation (channel or node DM) from the message ring,
// keeping the most recent message of each, newest conversation first.
void AdvUI::buildConversations()
{
    convCount = 0;
    uint32_t me = myNodeNum();
    for (int i = 0; i < g_msgCount; i++) {
        int idx = i;
        Msg &m = g_msgs[idx];
        bool isChan = (m.to == NODENUM_BROADCAST);
        uint32_t node = isChan ? 0 : (m.from == me ? m.to : m.from);
        int found = -1;
        for (int j = 0; j < convCount; j++)
            if (conv[j].isChan == isChan && (isChan ? conv[j].ch == m.ch : conv[j].node == node)) {
                found = j;
                break;
            }
        if (found < 0) {
            if (convCount >= kMaxConv)
                continue;
            found = convCount++;
            conv[found].isChan = isChan;
            conv[found].ch = m.ch;
            conv[found].node = node;
        }
        conv[found].lastIdx = idx;
        conv[found].order = i; // arrival order; higher = more recent
    }
    std::sort(conv, conv + convCount, [](const Conv &a, const Conv &b) { return a.order > b.order; });
    if (sel >= convCount)
        sel = convCount ? convCount - 1 : 0;
    if (sel < 0)
        sel = 0;
}

void AdvUI::openConv(int i)
{
    if (i < 0 || i >= convCount)
        return;
    nodeReturn = MODE_CHATS;
    chatScroll = 0;
    chatAnchorMsgIdx = -1;
    reactSel = -1;
    reactStrip = false;
    pendingReplyId = 0;
    histDepth = 0; // live view; archive re-counted lazily per thread
    histCount = 0;
    histSeam = true;
    histAvail = -1;
    chatAtTop = false;
    viewAnchorId = 0;
    lastDrawScroll = 0;
    if (conv[i].isChan) {
        selectedChannel = conv[i].ch;
        chatAnchorMsgIdx = firstUnreadIdx();
    } else {
        selectedChannel = -1;
        selectedNum = conv[i].node;
        chatAnchorMsgIdx = firstUnreadIdx();
    }
    mode = MODE_NODE;
}

// Home screen: recent conversations, newest first, with a last-message preview.
void AdvUI::drawChats()
{
    lgfx::LGFXBase *g = haveCanvas ? static_cast<lgfx::LGFXBase *>(&canvas) : static_cast<lgfx::LGFXBase *>(&display);

    g->fillScreen(0x0000);

    g->setFont(&lgfx::fonts::Font0);
    g->setTextSize(1);
    g->setTextColor(0x07FF);
    g->setCursor(4, 3);
    g->print("Chats");
    if (g_radioCompanion)
        drawBtGlyph(g, 40, 2, linkColor()); // companion link state at a glance
    // Right edge = USB/power end: battery, then GPS just left of it.
    int bw = drawBattery(g, 238, 3);
    int gw = drawGpsStatus(g, 238 - bw - 4, 3);
    int right = 238 - bw - (gw ? gw + 4 : 0) - 6;
    int uc = unreadCount();
    if (uc > 0) {
        char ub[12];
        snprintf(ub, sizeof(ub), "%d new", uc);
        int tw = g->textWidth(ub);
        int px = right - (tw + 6);
        g->fillRoundRect(px, 2, tw + 6, 10, 2, 0xF800);
        g->setTextColor(0xFFFF);
        g->setCursor(px + 3, 3);
        g->print(ub);
    }
    g->drawFastHLine(0, 13, 240, 0x39C7);

    buildConversations();
    uint32_t me = myNodeNum();
    int32_t tzOff = g_utcOffsetMin * 60;

    if (convCount == 0) {
        g->setFont(&lgfx::fonts::FreeSansBold9pt7b);
        g->setTextSize(1);
        g->setTextColor(0x630C);
        g->setCursor(6, 50);
        g->print("No chats yet");
        g->setFont(&lgfx::fonts::Font0);
        g->setTextColor(0x8410);
        g->setCursor(6, 70);
        g->print("type a name to find a node");
        drawFooter(g, "type find   Tab nodes   ESC off");
        if (g_volToastMs && millis() - g_volToastMs < 1500) {
            char vb[16];
            if (g_sfxVol)
                snprintf(vb, sizeof(vb), "Vol %u/10", (unsigned)g_sfxVol);
            else
                strcpy(vb, "Muted");
            int tw = g->textWidth(vb) + 10;
            int x = (240 - tw) / 2;
            g->fillRect(x, 54, tw, 16, 0x2945);
            g->drawRect(x, 54, tw, 16, 0x07FF);
            g->setFont(&lgfx::fonts::Font0);
            g->setTextSize(1);
            g->setTextColor(0xFFFF);
            g->setCursor(x + 5, 58);
            g->print(vb);
        }
        if (haveCanvas)
            canvas.pushSprite(0, 0);
        return;
    }

    const int top = 15, rowH = 26, maxRows = (124 - top) / rowH;
    if (sel < scrollTop)
        scrollTop = sel;
    if (sel >= scrollTop + maxRows)
        scrollTop = sel - maxRows + 1;
    if (scrollTop < 0)
        scrollTop = 0;

    int y = top;
    for (int r = 0; r < maxRows; r++) {
        int i = scrollTop + r;
        if (i >= convCount)
            break;
        Conv &c = conv[i];
        Msg &m = g_msgs[c.lastIdx];
        if (i == sel)
            g->fillRect(0, y - 1, 240, rowH, 0x2945);
        bool unread = c.isChan ? hasUnreadChannel(c.ch) : hasUnreadFrom(c.node);
        bool fav = c.isChan ? chanFav(c.ch) : (!g_radioCompanion && nodeDB && nodeDB->isFavorite(c.node));

        int nameX = 6;
        if (unread) { // red envelope before the name
            int ex = 5, ey = y + 3;
            g->drawRect(ex, ey, 11, 8, 0xF800);
            g->drawLine(ex, ey, ex + 5, ey + 4, 0xF800);
            g->drawLine(ex + 10, ey, ex + 5, ey + 4, 0xF800);
            nameX = 20;
        }
        // time (right, dim)
        char tb[8];
        msgTimePrefix(m.rxTime, tzOff, tb, sizeof(tb));
        int tl = (int)strlen(tb);
        if (tl && tb[tl - 1] == ' ')
            tb[tl - 1] = 0;
        g->setFont(&lgfx::fonts::Font0);
        g->setTextSize(1);
        int tw = tb[0] ? g->textWidth(tb) : 0;
        if (tb[0]) {
            g->setTextColor(0x8410);
            g->setCursor(238 - tw, y + 2);
            g->print(tb);
        }
        // name
        char nm[40];
        if (c.isChan) {
            snprintf(nm, sizeof(nm), "#%s", chanName(c.ch));
        } else {
            meshtastic_NodeInfoLite *n = nodeByNum(c.node);
            const char *nn = n ? nodeListName(n) : "";
            if (nn[0])
                snprintf(nm, sizeof(nm), "%s", nn);
            else
                snprintf(nm, sizeof(nm), "!%08x", (unsigned)c.node);
        }
        fitWidthEmotes(g, nm, 236 - nameX - (tw ? tw + 6 : 0));
        printLineEmotes(g, nameX, y, nm, fav ? 0xFFE0 : (c.isChan ? 0x07FF : 0xFFFF), 1);
        // preview (second line): "> " for our own last message, sender name for channel
        // messages (many senders), inline emoji, truncated
        char pv[80];
        int pfx = 0;
        if (m.from == me) {
            pv[0] = '>';
            pv[1] = ' ';
            pfx = 2;
        } else if (c.isChan) {
            char sn[8];
            shortNameOf(m.from, sn, sizeof(sn));
            pfx = snprintf(pv, sizeof(pv), "%s: ", sn);
        }
        utf8Copy(pv + pfx, m.text, (int)sizeof(pv) - pfx - 1);
        g->setFont(&cyrFont);
        g->setTextSize(1);
        while (pv[0] && lineWidthEmotes(g, pv) > 230) { // trim to fit, whole codepoints
            int k = (int)strlen(pv) - 1;
            while (k > 0 && ((unsigned char)pv[k] & 0xC0) == 0x80)
                k--;
            pv[k] = 0;
        }
        printLineEmotes(g, 6, y + 14, pv, 0x9CD3);
        y += rowH;
    }
    if (confirmDel && sel < convCount)
        drawFooter(g, "Delete this chat? Enter = yes   ESC = no", 0xF800); // red
    else
        drawFooter(g, "ENTER open  Del erase  Tab  ESC off");

    if (g_volToastMs && millis() - g_volToastMs < 1500) {
        char vb[16];
        if (g_sfxVol)
            snprintf(vb, sizeof(vb), "Vol %u/10", (unsigned)g_sfxVol);
        else
            strcpy(vb, "Muted");
        int tw = g->textWidth(vb) + 10;
        int x = (240 - tw) / 2;
        g->fillRect(x, 54, tw, 16, 0x2945);
        g->drawRect(x, 54, tw, 16, 0x07FF);
        g->setFont(&lgfx::fonts::Font0);
        g->setTextSize(1);
        g->setTextColor(0xFFFF);
        g->setCursor(x + 5, 58);
        g->print(vb);
    }

    if (haveCanvas)
        canvas.pushSprite(0, 0);
}

void AdvUI::drawNodeList()
{
    lgfx::LGFXBase *g = haveCanvas ? static_cast<lgfx::LGFXBase *>(&canvas) : static_cast<lgfx::LGFXBase *>(&display);

    g->fillScreen(0x0000);

    // The honest node count. Local: the flash ledger's 24 h window — the size of
    // the LIVING mesh, unbounded by the hot/warm identity caps (reconciled at
    // most once a minute; hot+warm is the fallback until the clock lets the
    // window mean something). Companion: the config stream sends each of the
    // node's DB entries exactly once per sync, so counting the stream beats our
    // 64-slot mirror. The list below still shows only full-data nodes either way.
    size_t total, cap = SIZE_MAX;
    bool day = false;
    if (g_radioCompanion) {
        total = (size_t)(g_compNodesSeen > g_compNodeCount ? g_compNodesSeen : (int)g_compNodeCount);
    } else {
        static uint32_t lastRecon = 0;
        if (g_seen24 < 0 || millis() - lastRecon > 60000) {
            seenReconcile();
            lastRecon = millis();
        }
        if (g_seen24 > 0) {
            total = (size_t)g_seen24;
            day = true;
        } else {
            total = nodeDB ? nodeDB->getNumMeshNodes() : 0;
            cap = (size_t)::advui_max_num_nodes();
#if WARM_NODE_COUNT > 0
            if (nodeDB) {
                total += nodeDB->warmStore.count();
                cap += WARM_NODE_COUNT;
            }
#endif
        }
    }
    uint32_t me = myNodeNum();

    g->setFont(&lgfx::fonts::Font0); // header stays on the compact bitmap font
    g->setTextSize(1);

    g->setTextColor(0x07FF); // cyan
    g->setCursor(4, 3);
    // "+" only in the fallback mode, when even the warm tier is pinned at its
    // capacity — the ledger's 24 h number is exact and needs no marker.
    char cntBuf[24];
    if (day)
        snprintf(cntBuf, sizeof(cntBuf), "%u nodes/24h", (unsigned)total);
    else
        snprintf(cntBuf, sizeof(cntBuf), "%u%s nodes", (unsigned)total, total >= cap ? "+" : "");
    g->print(cntBuf);

    // Active filter name sits next to the count (left side).
    if (g_nodeFilter) {
        g->setTextColor(0xFFE0); // yellow — filter is an active constraint
        g->setCursor(4 + g->textWidth(cntBuf) + 6, 3);
        g->print(filterName());
    }

    // Right edge = USB/power end: battery, then GPS just left of it, then unread.
    int bw = drawBattery(g, 238, 3);
    int gw = drawGpsStatus(g, 238 - bw - 4, 3);
    int right = 238 - bw - (gw ? gw + 4 : 0) - 6;

    int uc = unreadCount();
    if (uc > 0) {
        char ub[12];
        snprintf(ub, sizeof(ub), "%d new", uc);
        int tw = g->textWidth(ub);
        int px = right - (tw + 6);
        g->fillRoundRect(px, 2, tw + 6, 10, 2, 0xF800); // red unread badge
        g->setTextColor(0xFFFF);
        g->setCursor(px + 3, 3);
        g->print(ub);
    }

    g->drawFastHLine(0, 13, 240, 0x39C7);

    rebuildFiltered(); // channels + filtered nodes, clamps sel
    const int top = 15, rowH = 18, maxRows = (124 - top) / rowH;
    int listTotal = chanCount + filteredCount;
    if (sel < scrollTop)
        scrollTop = sel;
    if (sel >= scrollTop + maxRows)
        scrollTop = sel - maxRows + 1;
    if (scrollTop < 0)
        scrollTop = 0;

    int y = top;
    for (int r = 0; r < maxRows; r++) {
        int idx = scrollTop + r;
        if (idx >= listTotal)
            break;
        if (idx == sel)
            g->fillRect(0, y - 1, 240, rowH, 0x2945); // cursor highlight
        if (idx < chanCount) {
            drawChannelRow(chanList[idx], y);
        } else {
            meshtastic_NodeInfoLite *node = nodeAt(filtered[idx - chanCount]);
            if (node)
                drawNodeRow(g, node, y, node->num == me);
        }
        y += rowH;
    }

    drawFooter(g, "Del filt  ENTER chat  ^ENT menu");

    if (haveCanvas)
        canvas.pushSprite(0, 0);
}

void AdvUI::rebuildFiltered()
{
    const char *q = queryLen ? query : nullptr;
    chanCount = buildChannels(q);
    filteredCount = buildNodeList(filtered, kMaxFiltered, q);
    int total = chanCount + filteredCount;
    if (sel >= total)
        sel = total ? total - 1 : 0;
    if (sel < 0)
        sel = 0;
}

void AdvUI::drawPicker()
{
    lgfx::LGFXBase *g = haveCanvas ? static_cast<lgfx::LGFXBase *>(&canvas) : static_cast<lgfx::LGFXBase *>(&display);

    rebuildFiltered();

    g->fillScreen(0x0000);
    g->setFont(&lgfx::fonts::Font0);

    g->setTextSize(1);
    g->setTextColor(0xFFE0); // yellow
    g->setCursor(4, 3);
    g->printf("> %s_", query);
    if (g_nodeFilter) {
        const char *fn = filterName();
        g->setTextColor(0x07FF);
        g->setCursor(238 - (int)strlen(fn) * 6, 3);
        g->print(fn);
    }
    g->drawFastHLine(0, 13, 240, 0x39C7);

    uint32_t me = myNodeNum();
    const int rowH = 18, top = 16, maxRows = (124 - top) / rowH;
    int total = chanCount + filteredCount;

    // Keep the selection on screen.
    if (sel < scrollTop)
        scrollTop = sel;
    if (sel >= scrollTop + maxRows)
        scrollTop = sel - maxRows + 1;
    if (scrollTop < 0)
        scrollTop = 0;

    int y = top;
    for (int r = 0; r < maxRows; r++) {
        int idx = scrollTop + r;
        if (idx >= total)
            break;
        if (idx == sel)
            g->fillRect(0, y - 1, 240, rowH, 0x2945); // selection highlight
        if (idx < chanCount) {
            drawChannelRow(chanList[idx], y);
        } else {
            meshtastic_NodeInfoLite *node = nodeAt(filtered[idx - chanCount]);
            if (node)
                drawNodeRow(g, node, y, node->num == me);
        }
        y += rowH;
    }

    drawFooter(g, "ENTER chat  ^ENT menu  ESC");

    if (haveCanvas)
        canvas.pushSprite(0, 0);
}

void AdvUI::drawNodeInfo()
{
    lgfx::LGFXBase *g = haveCanvas ? static_cast<lgfx::LGFXBase *>(&canvas) : static_cast<lgfx::LGFXBase *>(&display);
    g->fillScreen(0x0000);
    g->setFont(&lgfx::fonts::Font0);
    g->setTextSize(1);

    meshtastic_NodeInfoLite *n = nodeByNum(selectedNum);
    g->setTextColor(0x07FF);
    g->setCursor(4, 3);
    g->print("Node info");
    if (g_actState == ACT_WAIT && g_actTarget == selectedNum && actKind == NA_INFO) {
        g->setTextColor(0xFFE0);
        g->setCursor(238 - g->textWidth("…"), 3);
        g->print("…"); // refresh in flight
    } else if (g_actState == ACT_ERR && g_actTarget == selectedNum && actKind == NA_INFO && g_actErr[0]) {
        g->setTextColor(0xF800);
        char err[20];
        snprintf(err, sizeof(err), "%s", g_actErr);
        fitWidth(g, err, 100);
        g->setCursor(238 - g->textWidth(err), 3);
        g->print(err);
    }
    g->drawFastHLine(0, 13, 240, 0x39C7);

    if (!n) {
        g->setTextColor(0x8410);
        g->setCursor(4, 20);
        g->printf("!%08x  (left DB)", (unsigned)selectedNum);
        drawFooter(g, "ESC back");
        if (haveCanvas)
            canvas.pushSprite(0, 0);
        return;
    }

    // Same row geometry as Settings: FreeSansBold9pt7b, rowH=15, label left / value right.
    struct Row {
        const char *k;
        char v[40];
        uint16_t vc;
        bool emotes; // Short/Long may be CJK — draw via Unifont
    };
    Row rows[12];
    int nRows = 0;
    auto add = [&](const char *k, const char *v, uint16_t vc = 0x9CD3, bool emotes = false) {
        if (nRows >= (int)(sizeof(rows) / sizeof(rows[0])))
            return;
        rows[nRows].k = k;
        snprintf(rows[nRows].v, sizeof(rows[nRows].v), "%s", v);
        rows[nRows].vc = vc;
        rows[nRows].emotes = emotes;
        nRows++;
    };

    add("Short", n->short_name[0] ? n->short_name : "-", 0xFFE0, true);
    add("Long", n->long_name[0] ? n->long_name : "-", 0xFFFF, true);
    {
        char id[12];
        snprintf(id, sizeof(id), "!%08x", (unsigned)n->num);
        add("ID", id, 0x07E0);
    }
    add("Role", roleTag(n));
    {
        char buf[16];
        if (n->has_hops_away)
            snprintf(buf, sizeof(buf), "%u", (unsigned)n->hops_away);
        else
            strcpy(buf, "?");
        add("Hops", buf);
    }
    {
        char buf[16];
        if (n->snr != 0)
            snprintf(buf, sizeof(buf), "%.1f dB", (double)n->snr);
        else
            strcpy(buf, "-");
        add("SNR", buf);
    }
    {
        char buf[16];
        if (!n->last_heard)
            strcpy(buf, "-");
        else if (getTime(false) < kValidEpoch || (uint32_t)getTime(false) < n->last_heard)
            strcpy(buf, "?");
        else {
            uint32_t s = sinceLastSeen(n);
            if (s < 60)
                strcpy(buf, "now");
            else if (s < 3600)
                snprintf(buf, sizeof(buf), "%um ago", (unsigned)(s / 60));
            else if (s < 86400)
                snprintf(buf, sizeof(buf), "%uh ago", (unsigned)(s / 3600));
            else
                snprintf(buf, sizeof(buf), "%ud ago", (unsigned)(s / 86400));
        }
        add("Heard", buf);
    }
    add("Via", nodeInfoLiteViaMqtt(n) ? "MQTT" : "LoRa");
    {
        char buf[8];
        snprintf(buf, sizeof(buf), "%u", (unsigned)n->channel);
        add("Chan", buf);
    }
    {
        char buf[8];
        snprintf(buf, sizeof(buf), "0x%02x", (unsigned)n->next_hop);
        add("Nexthop", buf);
    }
    {
        char buf[8];
        snprintf(buf, sizeof(buf), "%u", (unsigned)n->hw_model);
        add("HW", buf);
    }
    {
        char buf[24];
        snprintf(buf, sizeof(buf), "%s%s%s", isFav(n) ? "fav " : "", nodeInfoLiteIsIgnored(n) ? "ign " : "",
                 n->public_key.size ? "PKI" : "no-key");
        add("Flags", buf);
    }

    const int rowH = 15, top = 15, maxRows = (124 - top) / rowH;
    infoNumRows = nRows;
    if (infoScroll > nRows - maxRows)
        infoScroll = nRows > maxRows ? nRows - maxRows : 0;
    if (infoScroll < 0)
        infoScroll = 0;

    for (int r = 0; r < maxRows; r++) {
        int i = infoScroll + r;
        if (i >= nRows)
            break;
        int y = top + r * rowH;

        g->setFont(&lgfx::fonts::FreeSansBold9pt7b);
        g->setTextSize(1);
        g->setTextColor(0xFFFF);
        g->setCursor(6, y + 1);
        g->print(rows[i].k);
        int lw = g->textWidth(rows[i].k);
        int budget = 230 - (6 + lw);
        if (budget < 24)
            budget = 24;

        if (rows[i].emotes) {
            fitWidthEmotes(g, rows[i].v, budget);
            int vw = lineWidthEmotes(g, rows[i].v);
            printLineEmotes(g, 236 - vw, y + 1, rows[i].v, rows[i].vc, 1);
        } else {
            g->setFont(&lgfx::fonts::FreeSansBold9pt7b);
            fitWidth(g, rows[i].v, budget);
            g->setTextColor(rows[i].vc);
            g->setCursor(236 - g->textWidth(rows[i].v), y + 1);
            g->print(rows[i].v);
        }
    }

    drawFooter(g, "ESC back  ENTER chat  R retry");
    if (haveCanvas)
        canvas.pushSprite(0, 0);
}

void AdvUI::drawNodeMenu()
{
    lgfx::LGFXBase *g = haveCanvas ? static_cast<lgfx::LGFXBase *>(&canvas) : static_cast<lgfx::LGFXBase *>(&display);
    g->fillScreen(0x0000);
    g->setFont(&lgfx::fonts::Font0);
    g->setTextSize(1);
    g->setTextColor(0x07FF);
    g->setCursor(4, 3);
    g->print("Node actions");
    {
        char who[28];
        meshtastic_NodeInfoLite *n = nodeByNum(selectedNum);
        if (n && nodeListName(n)[0])
            snprintf(who, sizeof(who), "%s", nodeListName(n));
        else
            snprintf(who, sizeof(who), "!%08x", (unsigned)selectedNum);
        fitWidthEmotes(g, who, 120);
        printLineEmotes(g, 236 - lineWidthEmotes(g, who), 2, who, 0xFFE0, 1);
    }
    g->drawFastHLine(0, 13, 240, 0x39C7);

    const int rowH = 15, top = 15, maxRows = (124 - top) / rowH;
    if (actSel < 0)
        actSel = 0;
    if (actSel >= NA_COUNT)
        actSel = NA_COUNT - 1;
    if (actSel < actScroll)
        actScroll = actSel;
    if (actSel >= actScroll + maxRows)
        actScroll = actSel - maxRows + 1;

    for (int r = 0; r < maxRows; r++) {
        int i = actScroll + r;
        if (i >= NA_COUNT)
            break;
        int y = top + r * rowH;
        if (i == actSel)
            g->fillRect(0, y - 1, 240, rowH, 0x2945);
        g->setFont(&lgfx::fonts::FreeSansBold9pt7b);
        g->setTextSize(1);
        g->setTextColor(0xFFFF);
        g->setCursor(6, y + 1);
        g->print(kNodeActLabel[i]);
    }
    drawFooter(g, "up/dn  ENTER run  ESC");
    if (haveCanvas)
        canvas.pushSprite(0, 0);
}

void AdvUI::drawActResult()
{
    lgfx::LGFXBase *g = haveCanvas ? static_cast<lgfx::LGFXBase *>(&canvas) : static_cast<lgfx::LGFXBase *>(&display);
    g->fillScreen(0x0000);
    g->setFont(&lgfx::fonts::Font0);
    g->setTextSize(1);
    g->setTextColor(0x07FF);
    g->setCursor(4, 3);
    const char *title = (actKind < NA_COUNT) ? kNodeActLabel[actKind] : "Action";
    g->print(title);
    g->drawFastHLine(0, 13, 240, 0x39C7);

    g->setFont(&lgfx::fonts::FreeSansBold9pt7b);
    g->setTextSize(1);
    int y = 20;
    if (g_actState == ACT_WAIT) {
        g->setTextColor(0xFFE0);
        g->setCursor(6, y);
        g->print("Waiting for reply...");
        g->setFont(&lgfx::fonts::Font0);
        g->setTextColor(0x8410);
        g->setCursor(6, y + 20);
        g->printf("%u s", (unsigned)((millis() - g_actStartMs) / 1000));
    } else if (g_actState == ACT_ERR) {
        g->setTextColor(0xF800);
        g->setCursor(6, y);
        g->print(g_actErr[0] ? g_actErr : "Failed");
    } else {
        g->setTextColor(0x07E0);
        g->setCursor(6, y);
        g->print("Done");
        y += 18;
        // Show whatever the DB now holds for this node.
        meshtastic_NodeInfoLite *n = nodeByNum(g_actTarget);
        if (actKind == NA_TELEM && nodeDB) {
            meshtastic_DeviceMetrics dm;
            if (nodeDB->copyNodeTelemetry(g_actTarget, dm)) {
                char line[40];
                g->setFont(&lgfx::fonts::Font0);
                g->setTextColor(0xFFFF);
                if (dm.has_battery_level) {
                    snprintf(line, sizeof(line), "Battery  %u%%", (unsigned)dm.battery_level);
                    g->setCursor(6, y);
                    g->print(line);
                    y += 14;
                }
                if (dm.has_voltage) {
                    snprintf(line, sizeof(line), "Voltage  %.2f V", (double)dm.voltage);
                    g->setCursor(6, y);
                    g->print(line);
                    y += 14;
                }
                if (dm.has_channel_utilization) {
                    snprintf(line, sizeof(line), "ChUtil   %.1f%%", (double)dm.channel_utilization);
                    g->setCursor(6, y);
                    g->print(line);
                    y += 14;
                }
                if (dm.has_air_util_tx) {
                    snprintf(line, sizeof(line), "AirTx    %.1f%%", (double)dm.air_util_tx);
                    g->setCursor(6, y);
                    g->print(line);
                    y += 14;
                }
                if (dm.has_uptime_seconds) {
                    snprintf(line, sizeof(line), "Uptime   %uh", (unsigned)(dm.uptime_seconds / 3600));
                    g->setCursor(6, y);
                    g->print(line);
                }
            } else {
                g->setFont(&lgfx::fonts::Font0);
                g->setTextColor(0x8410);
                g->setCursor(6, y);
                g->print("(no metrics in DB yet)");
            }
        } else if ((actKind == NA_INFO || actKind == NA_XINFO) && n) {
            g->setFont(&lgfx::fonts::Font0);
            g->setTextColor(0xFFFF);
            g->setCursor(6, y);
            g->printf("Short  %s", n->short_name[0] ? n->short_name : "-");
            y += 14;
            g->setCursor(6, y);
            g->printf("Long   %s", n->long_name[0] ? n->long_name : "-");
        } else if (actKind == NA_XLOC && nodeDB) {
            meshtastic_PositionLite pos;
            g->setFont(&lgfx::fonts::Font0);
            if (nodeDB->copyNodePosition(g_actTarget, pos) && (pos.latitude_i || pos.longitude_i)) {
                g->setTextColor(0xFFFF);
                g->setCursor(6, y);
                g->printf("Lat  %.5f", pos.latitude_i * 1e-7);
                y += 14;
                g->setCursor(6, y);
                g->printf("Lon  %.5f", pos.longitude_i * 1e-7);
                if (pos.altitude) {
                    y += 14;
                    g->setCursor(6, y);
                    g->printf("Alt  %dm", (int)pos.altitude);
                }
            } else {
                g->setTextColor(0x8410);
                g->setCursor(6, y);
                g->print("Sent — no position reply yet");
            }
        }
    }
    drawFooter(g, g_actState == ACT_WAIT ? "ESC cancel" : "ESC back  R retry");
    if (haveCanvas)
        canvas.pushSprite(0, 0);
}

void AdvUI::drawNeighbors()
{
    lgfx::LGFXBase *g = haveCanvas ? static_cast<lgfx::LGFXBase *>(&canvas) : static_cast<lgfx::LGFXBase *>(&display);
    g->fillScreen(0x0000);
    g->setFont(&lgfx::fonts::Font0);
    g->setTextSize(1);
    g->setTextColor(0x07FF);
    g->setCursor(4, 3);
    g->print("Neighbors");
    {
        char who[28];
        meshtastic_NodeInfoLite *n = nodeByNum(g_nbrTarget ? g_nbrTarget : selectedNum);
        if (n && nodeListName(n)[0])
            snprintf(who, sizeof(who), "%s", nodeListName(n));
        else
            snprintf(who, sizeof(who), "!%08x", (unsigned)(g_nbrTarget ? g_nbrTarget : selectedNum));
        fitWidthEmotes(g, who, 120);
        printLineEmotes(g, 236 - lineWidthEmotes(g, who), 2, who, 0xFFE0, 1);
    }
    g->drawFastHLine(0, 13, 240, 0x39C7);

    if (g_nbrState == NBR_WAIT) {
        g->setFont(&lgfx::fonts::FreeSansBold9pt7b);
        g->setTextColor(0xFFE0);
        g->setCursor(6, 40);
        g->print("Waiting...");
        g->setFont(&lgfx::fonts::Font0);
        g->setTextColor(0x8410);
        g->setCursor(6, 60);
        g->printf("%u s", (unsigned)((millis() - g_nbrStartMs) / 1000));
        drawFooter(g, "ESC cancel");
    } else if (g_nbrState == NBR_ERR) {
        g->setFont(&lgfx::fonts::FreeSansBold9pt7b);
        g->setTextColor(0xF800);
        g->setCursor(6, 40);
        g->print(g_nbrErr[0] ? g_nbrErr : "Failed");
        drawFooter(g, "ESC back  R retry");
    } else {
        int nCount = (int)g_nbrInfo.neighbors_count;
        const int rowH = 15, top = 15, maxRows = (124 - top) / rowH;
        if (nbrScroll > nCount - maxRows)
            nbrScroll = nCount > maxRows ? nCount - maxRows : 0;
        if (nbrScroll < 0)
            nbrScroll = 0;
        if (nCount == 0) {
            g->setFont(&lgfx::fonts::FreeSansBold9pt7b);
            g->setTextColor(0x8410);
            g->setCursor(6, 40);
            g->print("No neighbors");
        }
        for (int r = 0; r < maxRows; r++) {
            int i = nbrScroll + r;
            if (i >= nCount)
                break;
            int y = top + r * rowH;
            char nm[16], line[40];
            shortNameOf(g_nbrInfo.neighbors[i].node_id, nm, sizeof(nm));
            snprintf(line, sizeof(line), "%s  %.1fdB", nm, (double)g_nbrInfo.neighbors[i].snr);
            g->setFont(&lgfx::fonts::FreeSansBold9pt7b);
            g->setTextColor(0xFFFF);
            g->setCursor(6, y + 1);
            g->print(line);
        }
        drawFooter(g, nCount > maxRows ? "up/dn  ESC  R retry" : "ESC back  R retry");
    }
    if (haveCanvas)
        canvas.pushSprite(0, 0);
}

void AdvUI::startTrace(uint32_t to)
{
    if (!to || to == NODENUM_BROADCAST || to == myNodeNum()) {
        g_traceTarget = to;
        snprintf(g_traceWho, sizeof(g_traceWho), "%s", to == myNodeNum() ? "self" : "?");
        g_traceResult[0] = 0;
        finishTraceFail(to == myNodeNum() ? "Cannot trace self" : "Invalid node");
        traceScroll = 0;
        mode = MODE_TRACE;
        return;
    }
    meshtastic_NodeInfoLite *n = nodeByNum(to);
    if (n)
        snprintf(g_traceWho, sizeof(g_traceWho), "%s", nodeListName(n)[0] ? nodeListName(n) : "");
    if (!g_traceWho[0])
        snprintf(g_traceWho, sizeof(g_traceWho), "!%08x", (unsigned)to);
    g_traceTarget = to;
    g_traceResult[0] = 0;
    g_tracePktId = 0;
    g_traceStartMs = millis();
    g_traceState = TRACE_WAIT;
    traceScroll = 0;
    uint32_t id = sendTracePacket(to);
    if (!id) {
        finishTraceFail(g_radioCompanion && g_linkState != BLE_CONNECTED ? "BLE not linked" : "Failed to send");
    } else {
        g_tracePktId = id;
        playSfx(SFX_SEND);
    }
    mode = MODE_TRACE;
}

void AdvUI::drawTrace()
{
    lgfx::LGFXBase *g = haveCanvas ? static_cast<lgfx::LGFXBase *>(&canvas) : static_cast<lgfx::LGFXBase *>(&display);
    g->fillScreen(0x0000);
    g->setFont(&lgfx::fonts::Font0);
    g->setTextSize(1);
    g->setTextColor(0x07FF);
    g->setCursor(4, 3);
    g->print("Trace route");
    {
        char who[28];
        snprintf(who, sizeof(who), "%s", g_traceWho);
        fitWidthEmotes(g, who, 120);
        printLineEmotes(g, 236 - lineWidthEmotes(g, who), 2, who, 0xFFE0, 1);
    }
    g->drawFastHLine(0, 13, 240, 0x39C7);

    if (g_traceState == TRACE_WAIT) {
        uint32_t sec = (millis() - g_traceStartMs) / 1000;
        g->setFont(&lgfx::fonts::FreeSansBold9pt7b);
        g->setTextColor(0xFFFF);
        g->setCursor(6, 40);
        g->print("Tracing...");
        g->setFont(&lgfx::fonts::Font0);
        g->setTextColor(0x8410);
        g->setCursor(6, 62);
        g->printf("%lus  (timeout %lus)", (unsigned long)sec, (unsigned long)(kTraceTimeoutMs / 1000));
        g->setCursor(6, 76);
        g->print("Waiting for route reply");
        drawFooter(g, "ESC cancel");
    } else {
        const char *body = g_traceResult[0] ? g_traceResult : "(empty)";
        // Split on newlines into display rows (soft-wrap long hops at ~38 cols of Font0).
        static char lines[16][48];
        int nLines = 0;
        const char *p = body;
        while (*p && nLines < 16) {
            char row[96];
            int o = 0;
            while (*p && *p != '\n' && o < (int)sizeof(row) - 1)
                row[o++] = *p++;
            row[o] = 0;
            if (*p == '\n')
                p++;
            // soft-wrap by glyph width budget ~228px
            const char *q = row;
            while (*q && nLines < 16) {
                char piece[48];
                int po = 0;
                while (*q) {
                    int ul = utf8Len((unsigned char)*q);
                    char tmp[48];
                    int tn = po;
                    for (int k = 0; k < ul && q[k]; k++)
                        tmp[tn++] = q[k];
                    tmp[tn] = 0;
                    g->setFont(&cyrFont);
                    if (po > 0 && lineWidthEmotes(g, tmp) > 228)
                        break;
                    for (int k = 0; k < ul && q[k] && po < (int)sizeof(piece) - 1; k++)
                        piece[po++] = *q++;
                    piece[po] = 0;
                    if (!ul)
                        break;
                }
                piece[po] = 0;
                snprintf(lines[nLines++], sizeof(lines[0]), "%s", piece[0] ? piece : " ");
            }
        }
        const int top = 16, rowH = 14, maxRows = (124 - top) / rowH;
        if (traceScroll > nLines - maxRows)
            traceScroll = nLines > maxRows ? nLines - maxRows : 0;
        if (traceScroll < 0)
            traceScroll = 0;
        uint16_t col = g_traceState == TRACE_ERR ? 0xF800 : 0xFFFF;
        for (int r = 0; r < maxRows; r++) {
            int i = traceScroll + r;
            if (i >= nLines)
                break;
            printLineEmotes(g, 4, top + r * rowH, lines[i], col, 1);
        }
        drawFooter(g, g_traceState == TRACE_ERR ? "ESC back  R retry" : (nLines > maxRows ? "up/dn  ESC back  R retry" : "ESC back  R retry"));
    }
    if (haveCanvas)
        canvas.pushSprite(0, 0);
}

void AdvUI::drawNode()
{
    lgfx::LGFXBase *g = haveCanvas ? static_cast<lgfx::LGFXBase *>(&canvas) : static_cast<lgfx::LGFXBase *>(&display);

    g->fillScreen(0x0000);

    bool isChan = selectedChannel >= 0;
    meshtastic_NodeInfoLite *node = !isChan ? nodeByNum(selectedNum) : nullptr;
    uint32_t me = myNodeNum();

    // Read flags clear per message as its lines actually reach the screen (see
    // the render loop below) — leaving mid-thread keeps the rest unread.

    // header: the channel, or the node's row (name + signal + hops + role), like the list
    if (isChan) {
        drawChannelRow(selectedChannel, 2);
    } else if (node) {
        drawNodeRow(g, node, 2, false);
    } else {
        g->setFont(&lgfx::fonts::Font0);
        g->setTextSize(1);
        g->setTextColor(0x8410);
        g->setCursor(4, 6);
        g->printf("!%08x  (left DB)", (unsigned)selectedNum);
    }
    g->drawFastHLine(0, 21, 240, 0x39C7);

    // message thread (chronological, most recent at the bottom)
    const int fy0 = 24, lh = 17;
    int bottom = (mode == MODE_COMPOSE) ? (pendingReplyId ? 96 : 112) : 122; // room for compose (+ quote line)
    int maxLines = (bottom - fy0) / lh;
    // One continuous timeline: the staged archive slice first, then the live
    // ring whenever the window touches the seam — scrolling slides the window,
    // it never swaps a "page" in front of the reader.
    struct SrcRef {
        const Msg *m;
        uint32_t rid;
        int16_t ringIdx; // g_msgs index for live messages, -1 for archived ones
    };
    SrcRef srcs[kMaxMsgs + kHistWin];
    int mc = 0;
    int liveMc = 0; // live matches in the ring (whether rendered or not): scrollbar math
    for (int i = 0; i < g_msgCount; i++)
        if (isChan ? (g_msgs[i].to == NODENUM_BROADCAST && g_msgs[i].ch == selectedChannel)
                   : ((g_msgs[i].from == selectedNum || g_msgs[i].to == selectedNum) &&
                      g_msgs[i].to != NODENUM_BROADCAST))
            liveMc++;
    bool hasFailed = false; // any failed outgoing DM here -> offer ENTER resend
    for (int i = 0; i < histCount; i++)
        srcs[mc++] = {&g_arch[i], g_archReply[i], (int16_t)-1};
    if (histSeam) {
        for (int i = 0; i < g_msgCount; i++) {
            bool match = isChan ? (g_msgs[i].to == NODENUM_BROADCAST && g_msgs[i].ch == selectedChannel)
                                : ((g_msgs[i].from == selectedNum || g_msgs[i].to == selectedNum) &&
                                   g_msgs[i].to != NODENUM_BROADCAST);
            if (match) {
                srcs[mc++] = {&g_msgs[i], g_msgReply[i], (int16_t)i};
                if (!isChan && g_msgs[i].from == me && g_msgs[i].status == MSG_FAILED)
                    hasFailed = true;
            }
        }
    }
    if (mc == 0) {
        g->setTextColor(0x630C);
        g->setCursor(4, fy0);
        g->print("(no messages yet)");
        chatAtTop = true; // even an empty live view can page into the archive
    } else {
        g->setFont(&cyrFont); // Cyrillic-capable, so Russian message text renders
        g->setTextSize(1);
        // Word-wrap each message into display lines; the status indicator sits on the
        // message's LAST line, so long messages keep it visible. We build the wrapped
        // lines into a ring and render only the last `maxLines` of them.
        struct DLine {
            char text[64];    // UTF-8: CJK/emoji need more bytes than Latin for the same pixel width
            uint16_t color;
            bool last;        // final line of its message (draws the status marker)
            int16_t msgIdx;   // g_msgs ring index (-1: quote/reaction decoration)
            bool out;
            uint8_t status;
            uint8_t err;
            uint8_t timeLen;  // leading chars that are the dim "HH:MM " prefix (0 on continuation lines)
            uint8_t nameLen;  // chars after the time that are the sender-name span (channels)
            bool quote;       // the replied-to snippet: drawn inside a frame, not as plain text
            uint32_t msgId;   // packet id of the owning message (0: decoration/no id) — view anchor
        };
        int32_t tzOff = g_utcOffsetMin * 60; // user-set UTC offset (Settings > UTC)
        static DLine dl[96];  // single-threaded UI: static keeps it off the stack; sized so
                              // a typical backlog window rarely overflows (the unread anchor
                              // lives or dies with its lines staying in this ring)
        int dlCount = 0;
        int anchorLine = -1;       // dl index of the first unread message's first line (on open)
        bool anchorDropped = false; // its lines got evicted: land at the top of what's left
        int anchorNewLine = -1;     // dl index where the view-anchor message starts this frame
        int selMsgIdx = reactSel >= 0 ? matchedFromNewest(reactSel) : -1;
        int selFirst = -1, selLast = -1; // dl range of the react-selected message
        auto pushLine = [&]() -> DLine & {
            if (dlCount >= (int)(sizeof(dl) / sizeof(dl[0]))) { // drop the oldest line
                memmove(dl, dl + 1, sizeof(dl) - sizeof(dl[0]));
                dlCount--;
                if (anchorLine == 0)
                    anchorDropped = true; // the anchor's first line is the one being dropped
                if (anchorLine >= 0)
                    anchorLine--; // trackers shift up with the dropped line
                if (anchorNewLine >= 0)
                    anchorNewLine--; // may reach -1: the anchor message fell off entirely
                if (selFirst >= 0)
                    selFirst--;
                if (selLast >= 0)
                    selLast--;
            }
            return dl[dlCount++];
        };
        for (int i = 0; i < mc; i++) {
            const Msg &m = *srcs[i].m;
            uint32_t replyId = srcs[i].rid;
            bool out = (m.from == me);
            bool failed = out && m.status == MSG_FAILED;
            bool isSel = (selMsgIdx >= 0 && srcs[i].ringIdx >= 0 && srcs[i].ringIdx == selMsgIdx);
            int wrapW = !out ? 232 : (failed ? 162 : 214); // reserve room for the marker
            char tpre[8];
            msgTimePrefix(m.rxTime, tzOff, tpre, sizeof(tpre)); // "HH:MM " before the arrow
            uint8_t tlen = (uint8_t)strlen(tpre);
            uint8_t nlen = 0;
            char full[260]; // time prefix + sender + a full-size message text
            if (isChan && !out) { // channels have many senders — show who wrote it
                char sn[8];
                shortNameOf(m.from, sn, sizeof(sn));
                nlen = (uint8_t)(strlen(sn) + 2);
                snprintf(full, sizeof(full), "%s%s: %s", tpre, sn, m.text);
            } else {
                snprintf(full, sizeof(full), "%s%s%s", tpre, out ? "> " : "< ", m.text);
            }
            if (replyId) { // a reply: quote the original above it, if we still hold it
                const Msg *om = nullptr; // the staged page first, then the live ring
                for (int q = 0; q < histCount && !om; q++)
                    if (g_arch[q].id == replyId && g_arch[q].id != 0)
                        om = &g_arch[q];
                for (int q = 0; q < g_msgCount && !om; q++)
                    if (g_msgs[q].id == replyId && g_msgs[q].id != 0)
                        om = &g_msgs[q];
                if (om) {
                    DLine &d = pushLine();
                    char qt[8]; // the original's own arrival time — the frame is often
                    msgTimePrefix(om->rxTime, tzOff, qt, sizeof(qt)); // its only surviving trace
                    char qs[10];
                    if (om->from != me && isChan) {
                        char sn[8];
                        shortNameOf(om->from, sn, sizeof(sn));
                        snprintf(qs, sizeof(qs), "%s: ", sn);
                    } else
                        snprintf(qs, sizeof(qs), om->from == me ? "> " : "< ");
                    char snip[24];
                    utf8Copy(snip, om->text, (int)sizeof(snip) - 1);
                    snprintf(d.text, sizeof(d.text), "%s%s%s", qt, qs, snip);
                    while (lineWidthEmotes(g, d.text) > 204) { // keep the text inside the frame
                        int L = (int)strlen(d.text);
                        do {
                            L--;
                        } while (L > 0 && (d.text[L] & 0xC0) == 0x80); // drop whole UTF-8 char
                        d.text[L] = 0;
                    }
                    d.color = 0x8410; // readable, but subordinate to its frame
                    d.msgIdx = -1;
                    d.out = false;
                    d.status = 0;
                    d.err = 0;
                    d.timeLen = 0;
                    d.nameLen = 0;
                    d.last = false;
                    d.quote = true;
                    d.msgId = 0;
                    if (isSel) {
                        if (selFirst < 0)
                            selFirst = dlCount - 1;
                        selLast = dlCount - 1;
                    }
                }
            }
            if (chatAnchorMsgIdx >= 0 && srcs[i].ringIdx == chatAnchorMsgIdx)
                anchorLine = dlCount; // this message's first line
            if (viewAnchorId && m.id == viewAnchorId && anchorNewLine < 0)
                anchorNewLine = dlCount; // where the view-anchor message begins this frame
            const char *p = full;
            bool first = true;
            do {
                DLine &d = pushLine();
                p += wrapLine(g, p, wrapW, d.text, sizeof(d.text));
                d.color = out ? 0x07FF : 0xFFFF; // outgoing cyan, incoming white
                d.msgIdx = srcs[i].ringIdx; // -1 for archived lines: no read-marking or picking
                d.out = out;
                d.status = m.status;
                d.err = m.err;
                d.timeLen = first ? tlen : 0; // time + name sit only on the first line
                d.nameLen = first ? nlen : 0;
                d.last = (*p == 0);
                d.quote = false;
                d.msgId = m.id;
                if (isSel) {
                    if (selFirst < 0)
                        selFirst = dlCount - 1;
                    selLast = dlCount - 1;
                }
                first = false;
            } while (*p);
            if (m.id && g_reactCount) { // tapbacks attached to this message, one dim line
                char rl[38];
                int rp = 0;
                for (int r = 0; r < g_reactCount && rp < (int)sizeof(rl) - 14; r++) {
                    if (g_reacts[r].msgId != m.id)
                        continue;
                    char sn[8];
                    shortNameOf(g_reacts[r].from, sn, sizeof(sn));
                    rp += snprintf(rl + rp, sizeof(rl) - rp, "%s%s %s", rp ? "  " : "", g_reacts[r].label, sn);
                }
                if (rp > 0) {
                    DLine &d = pushLine();
                    snprintf(d.text, sizeof(d.text), "    %s", rl);
                    d.color = 0x8410; // dim: metadata, not a message
                    d.msgIdx = -1;
                    d.out = false;
                    d.status = 0;
                    d.err = 0;
                    d.timeLen = 0;
                    d.nameLen = 0;
                    d.last = false;
                    d.quote = false;
                    d.msgId = 0;
                    if (isSel)
                        selLast = dlCount - 1;
                }
            }
        }
        // chatScroll counts lines scrolled up from the bottom (0 = pinned to newest).
        int maxScroll = dlCount > maxLines ? dlCount - maxLines : 0;
        bool jumpedNow = false;
        if (chatAnchorMsgIdx >= 0) { // first render after opening
            // A short thread with only a handful of unread is effectively all on
            // screen on open (even a wrapped 2-3-message channel is a few lines over
            // the fold). Jumping to the first unread at the top would then strand the
            // newest line just below the visible window, so it never gets "seen" and
            // the channel stays unread until you scroll. Instead: pin to the newest
            // and mark the whole thread read now. A genuine backlog (more unread than
            // a screenful) still jumps to the first unread and clears as you read down.
            int unread = 0;
            for (int j = 0; j < g_msgCount; j++) {
                const Msg &m = g_msgs[j];
                bool match = isChan ? (m.to == NODENUM_BROADCAST && m.ch == selectedChannel)
                                    : (m.from == selectedNum && m.to != NODENUM_BROADCAST);
                if (match && !m.read)
                    unread++;
            }
            if (unread > 0 && unread <= maxLines) { // not a backlog: mark the whole thread read
                // on open — including any wrapped tail below the fold — so the badge clears
                // without a keypress. The scroll is left to the normal jump-to-first-unread
                // below, so opening doesn't yank the view down to the last message.
                if (isChan)
                    markReadChannel(selectedChannel);
                else
                    markReadFrom(selectedNum);
                uiDirty = true; // the header/badge already drew as "unread" this frame — force
                                // one more frame so it clears now, not on the next stray packet
            }
            if (anchorLine >= 0 && anchorLine <= maxScroll)
                chatScroll = maxScroll - anchorLine;
            else if (anchorDropped)
                chatScroll = maxScroll; // unread starts beyond the ring: as far back as we can show
            else
                chatScroll = 0;
            chatAnchorMsgIdx = -1;
            jumpedNow = true;
        }
        if (!jumpedNow && viewAnchorId && anchorNewLine >= 0) {
            // Re-anchor the view to the message it was showing: arrivals grow the
            // bottom, evictions eat the top and window slides restage the archive
            // part — the reader shouldn't move for any of them. userDelta is the
            // scrolling done since the last draw; the math is an identity when idle.
            int userDelta = chatScroll - lastDrawScroll;
            chatScroll = maxScroll - (anchorNewLine + viewAnchorOff - userDelta);
        }
        if (chatScroll > maxScroll)
            chatScroll = maxScroll;
        if (chatScroll < 0)
            chatScroll = 0;
        chatAtTop = (chatScroll >= maxScroll); // "up" past this point pages into the archive

        // Scrolled to the newest end: the whole thread has been seen, so mark it
        // read wholesale. Per-line marking below only clears what actually landed
        // on screen, and a message whose wrapped tail sits just past the last
        // drawn line stays unread forever — the reported "read all 32, 2 remain".
        if (chatScroll == 0) {
            if (isChan)
                markReadChannel(selectedChannel);
            else
                markReadFrom(selectedNum);
        }
        if (reactSel >= 0 && selFirst >= 0) { // keep the react-selected message in view
            int vis0 = maxScroll - chatScroll;
            if (selFirst < vis0)
                chatScroll = maxScroll - selFirst;
            else if (selLast >= vis0 + maxLines)
                chatScroll = maxScroll - (selLast - maxLines + 1);
            if (chatScroll > maxScroll)
                chatScroll = maxScroll;
            if (chatScroll < 0)
                chatScroll = 0;
        }
        int startL = maxScroll - chatScroll;
        lastDrawScroll = chatScroll;
        viewAnchorId = 0;
        // Remember what the reader sees whenever the view isn't pinned to the
        // newest message (deep windows are "unpinned" even at scroll 0: their
        // bottom is an archive message, not the newest).
        if (chatScroll > 0 || (histDepth > 0 && !histSeam)) {
            for (int i = startL; i < dlCount; i++)
                if (dl[i].msgId) {
                    int a = i;
                    while (a > 0 && dl[a - 1].msgId == dl[i].msgId)
                        a--; // back up to the message's first line
                    viewAnchorId = dl[i].msgId;
                    viewAnchorOff = startL - a;
                    break;
                }
        }
        int y = fy0;
        for (int i = startL; i < startL + maxLines && i < dlCount; i++) {
            DLine &d = dl[i];
            if (d.msgIdx >= 0 && !g_msgs[d.msgIdx].read) { // it's on screen now: that's "read"
                g_msgs[d.msgIdx].read = true;
                g_msgsDirty = true;
            }
            if (selFirst >= 0 && i >= selFirst && i <= selLast)
                g->fillRect(0, y - 1, 236, lh, 0x2945); // react-mode selection band
            if (d.quote) { // the replied-to message: frame it so the reply reads as a reply
                g->setFont(&cyrFont);
                g->setTextSize(1);
                int qx = 10;
                int bw = lineWidthEmotes(g, d.text) + 10;
                if (bw > 224)
                    bw = 224;
                g->drawRect(qx, y - 1, bw, lh - 2, 0x4a49);   // frame
                g->drawFastVLine(qx, y - 1, lh - 2, 0x07FF);  // cyan reply accent on the left edge
                printLineEmotes(g, qx + 6, y, d.text, d.color, 2);
                y += lh;
                continue;
            }
            int cx = 4;
            if (d.timeLen) { // dim the "HH:MM " prefix (ASCII, no emoji)
                g->setFont(&cyrFont);
                g->setTextSize(1);
                char save = d.text[d.timeLen];
                d.text[d.timeLen] = 0;
                g->setTextColor(0x8410); // gray
                g->setCursor(cx, y);
                g->print(d.text);
                cx += g->textWidth(d.text);
                d.text[d.timeLen] = save;
            }
            if (d.nameLen) { // sender-name span (channel threads), light blue
                char save = d.text[d.timeLen + d.nameLen];
                d.text[d.timeLen + d.nameLen] = 0;
                cx = printLineEmotes(g, cx, y, d.text + d.timeLen, 0x9CD3, 2); // emote-aware: short names can be emoji
                d.text[d.timeLen + d.nameLen] = save;
            }
            printLineEmotes(g, cx, y, d.text + d.timeLen + d.nameLen, d.color, 2); // inline emoji, nudged onto the text band
            if (d.last && d.out) {
                if (d.status == MSG_FAILED) {
                    g->setFont(&lgfx::fonts::Font0); // red error name at the right
                    g->setTextSize(1);
                    g->setTextColor(0xF800);
                    const char *en = errName(d.err);
                    g->setCursor(238 - g->textWidth(en), y + 4);
                    g->print(en);
                } else {
                    drawMsgStatus(g, 220, y, d.status);
                }
            }
            y += lh;
        }
        // scrollbar on the right edge when the thread overflows the view. With the
        // window in the archive it spans the WHOLE timeline (archive + live) at
        // message granularity — window slides no longer pulse the thumb size.
        if (maxScroll > 0 || histDepth > 0) {
            int trackY = fy0, trackH = maxLines * lh;
            g->drawFastVLine(238, trackY, trackH, 0x2104); // dark track
            int thumbY, thumbH;
            int totalMsgs = (histAvail > 0 ? histAvail : 0) + liveMc;
            if (histDepth > 0 && totalMsgs > 0 && mc > 0) {
                int before = histAvail - histDepth; // messages above the rendered window
                float visFrac = dlCount > maxLines ? (float)maxLines / dlCount : 1.0f;
                float posFrac = maxScroll > 0 ? (float)startL / maxScroll : 0.0f;
                float winTop = before + posFrac * mc * (1.0f - visFrac);
                thumbH = (int)(trackH * (mc * visFrac) / totalMsgs);
                if (thumbH < 6)
                    thumbH = 6;
                thumbY = trackY + (int)(trackH * winTop / totalMsgs);
                if (thumbY + thumbH > trackY + trackH)
                    thumbY = trackY + trackH - thumbH;
            } else {
                thumbH = trackH * maxLines / dlCount;
                if (thumbH < 6)
                    thumbH = 6;
                thumbY = trackY + (trackH - thumbH) * startL / (maxScroll > 0 ? maxScroll : 1);
            }
            g->drawFastVLine(238, thumbY, thumbH, 0x07FF); // cyan thumb
            g->drawFastVLine(239, thumbY, thumbH, 0x07FF);
        }
    }

    if (mode == MODE_COMPOSE) {
        if (pendingReplyId) { // replying: show what we're quoting above the input
            g->fillRect(0, 97, 240, 16, 0x0000);
            g->setFont(&cyrFont);
            g->setTextSize(1);
            char qb[44];
            snprintf(qb, sizeof(qb), "| %s", replyPrev);
            printLineEmotes(g, 4, 99, qb, 0x630C);
        }
        g->drawFastHLine(0, 114, 240, 0x39C7);
        g->setFont(&cyrFont);
        g->setTextSize(1);
        char cbuf[260];
        if (inputIsZh() && imeHasRaw()) {
            char preview[96];
            imePreview(preview, sizeof(preview));
            snprintf(cbuf, sizeof(cbuf), "%s{%s}_", msgBuf, preview);
        } else {
            snprintf(cbuf, sizeof(cbuf), "%s_", msgBuf);
        }
        const char *shown = cbuf; // drop leading tokens so the cursor stays visible
        while (lineWidthEmotes(g, shown) > 212) { // leave room for the input-mode badge
            const graphics::Emote *em = nullptr;
            int el = emoteMatch(shown, &em);
            shown += el > 0 ? el : utf8Len((unsigned char)*shown);
        }
        printLineEmotes(g, 4, 118, shown, 0xFFE0); // yellow, emoji inline
        g->fillRect(216, 116, 24, 13, 0x0000); // input-mode badge (Fn+L cycles EN/RU/PY/SP)
        g->setFont(&lgfx::fonts::Font0);
        g->setTextSize(1);
        g->setTextColor((g_inputMode == INPUT_EN) ? 0x630C : 0x07FF);
        g->setCursor(220, 119);
        g->print(inputModeTag());
    } else {
        if (reactStrip) { // quick-reaction strip over the bottom of the feed
            const int sy = 88;
            g->fillRect(8, sy, 224, 26, 0x0000);
            g->drawRect(8, sy, 224, 26, 0x07FF);
            for (int i = 0; i < 6; i++) {
                int x = 20 + i * 35;
                if (i == reactPick)
                    g->fillRect(x - 5, sy + 3, 26, 20, 0x2945);
                const graphics::Emote *em = nullptr;
                if (emoteMatch(kQuickReacts[i], &em) > 0 && em)
                    g->drawXBitmap(x, sy + 5, em->bitmap, em->width, em->height, 0xFFFF);
            }
        }
        const char *hint;
        char histHint[36];
        if (histDepth > 0) { // the window reaches into the flash archive
            snprintf(histHint, sizeof(histHint), "history %d/%d  dn newer  ESC", histDepth, histAvail);
            hint = histHint;
        } else if (reactStrip) {
            hint = "</> pick  ENTER send  ESC";
        } else if (reactSel >= 0) {
            int smi = matchedFromNewest(reactSel); // old history has no packet id to reference
            hint = (smi >= 0 && g_msgs[smi].id == 0) ? "old msg: no id  up/dn  ESC"
                   : pickReply                       ? "up/dn msg  ENTER reply  ESC"
                                                     : "up/dn msg  ENTER react  ESC";
        } else {
            hint = hasFailed ? "ENTER resend  <reply  >react" : "type  Tab emoji  <reply  >react";
        }
        drawFooter(g, hint);
        char bb[10];
        uint16_t bc;
        batteryText(bb, sizeof(bb), bc); // own battery at the right of the footer
        g->setTextColor(bc);
        g->setCursor(238 - g->textWidth(bb), 126);
        g->print(bb);
    }

    if (haveCanvas)
        canvas.pushSprite(0, 0);
}

void AdvUI::drawSetName()
{
    lgfx::LGFXBase *g = haveCanvas ? static_cast<lgfx::LGFXBase *>(&canvas) : static_cast<lgfx::LGFXBase *>(&display);

    g->fillScreen(0x0000);

    g->setFont(&lgfx::fonts::Font0);
    g->setTextSize(1);
    g->setTextColor(0x07FF); // cyan
    g->setCursor(4, 3);
    g->print(editTitle(editTarget));
    g->drawFastHLine(0, 13, 240, 0x39C7);

    g->setFont(&lgfx::fonts::FreeSansBold9pt7b);
    g->setTextSize(1);
    g->setTextColor(0xFFFF);
    char field[27];
    snprintf(field, sizeof(field), "%s_", nameBuf);
    g->setCursor(6, 44);
    g->print(field);

    g->setFont(&lgfx::fonts::Font0);
    g->setTextSize(1);
    g->setTextColor(0x8410); // gray
    g->setCursor(6, 74);
    g->printf("%u / %u", (unsigned)nameLen, editMax(editTarget));

    drawFooter(g, "type   ENTER save   ESC cancel");

    if (haveCanvas)
        canvas.pushSprite(0, 0);
}

// Writes the edited name into the engine's owner and broadcasts it — the same
// path AdminModule::handleSetOwner takes, but driven from our UI.
bool decodePsk(const char *in, meshtastic_ChannelSettings &settings)
{
    if (!in[0] || !strcasecmp(in, "default")) {
        settings.psk.size = 1;
        settings.psk.bytes[0] = 1;
        return true;
    }
    if (!strcasecmp(in, "none") || !strcasecmp(in, "aq==")) {
        settings.psk.size = 0;
        return true;
    }
    auto digit = [](char c) -> int {
        if (c >= 'A' && c <= 'Z')
            return c - 'A';
        if (c >= 'a' && c <= 'z')
            return c - 'a' + 26;
        if (c >= '0' && c <= '9')
            return c - '0' + 52;
        return c == '+' ? 62 : c == '/' ? 63 : -1;
    };
    size_t n = strlen(in);
    if (!n || n % 4)
        return false;
    size_t out = 0;
    for (size_t i = 0; i < n; i += 4) {
        int a = digit(in[i]), b = digit(in[i + 1]);
        int c = in[i + 2] == '=' ? 0 : digit(in[i + 2]);
        int d = in[i + 3] == '=' ? 0 : digit(in[i + 3]);
        if (a < 0 || b < 0 || c < 0 || d < 0 || out >= sizeof(settings.psk.bytes))
            return false;
        uint32_t v = ((uint32_t)a << 18) | ((uint32_t)b << 12) | ((uint32_t)c << 6) | (uint32_t)d;
        settings.psk.bytes[out++] = (uint8_t)(v >> 16);
        if (in[i + 2] != '=') {
            if (out >= sizeof(settings.psk.bytes))
                return false;
            settings.psk.bytes[out++] = (uint8_t)(v >> 8);
        }
        if (in[i + 3] != '=') {
            if (out >= sizeof(settings.psk.bytes))
                return false;
            settings.psk.bytes[out++] = (uint8_t)v;
        }
    }
    settings.psk.size = out;
    return out == 1 || out == 16 || out == 32;
}

bool AdvUI::applyName()
{
    if (editTarget >= 20) { // WiFi / MQTT text field -> config/moduleConfig; saved on net-page exit
        netSetText(editTarget, nameBuf);
        netDirty = true;
        return false;
    }
    if (editTarget == 5) {
        meshtastic_Channel ch = g_radioCompanion ? g_compChans[0] : channels.getByIndex(0);
        if (!ch.has_settings || !decodePsk(nameBuf, ch.settings))
            return false;
        if (g_radioCompanion) {
            meshtastic_AdminMessage adm = meshtastic_AdminMessage_init_default;
            adm.which_payload_variant = meshtastic_AdminMessage_set_channel_tag;
            adm.set_channel = ch;
            if (sendAdminToNode(adm))
                g_compChans[0] = ch;
            return false;
        }
        channels.setChannel(ch);
        channels.onConfigChanged();
        if (nodeDB)
            nodeDB->saveToDisk(SEGMENT_CHANNELS);
        return false;
    }
    if (editTarget == 2) { // frequency (MHz) -> override_frequency; radio restart to apply
        if (g_radioCompanion) { // remote admin: the node saves and reboots itself
            if (!g_compLoraValid)
                return false;
            meshtastic_AdminMessage adm = meshtastic_AdminMessage_init_default;
            adm.which_payload_variant = meshtastic_AdminMessage_set_config_tag;
            adm.set_config.which_payload_variant = meshtastic_Config_lora_tag;
            adm.set_config.payload_variant.lora = g_compLora;
            adm.set_config.payload_variant.lora.override_frequency = strtof(nameBuf, nullptr);
            if (!sendAdminToNode(adm))
                return false; // link down: just fall back to Settings
            mode = MODE_BLELINK; // watch the node reboot + the link come back
            return true;
        }
        config.lora.override_frequency = strtof(nameBuf, nullptr);
        if (nodeDB)
            nodeDB->saveToDisk(SEGMENT_CONFIG);
        rebootAtMsec = millis() + 1500;
        mode = MODE_REBOOT;
        return true;
    }
    if (editTarget == 3) { // primary channel name; radio restart to apply
        if (g_radioCompanion) { // remote rename: round-trip the synced channel object,
                                // PSK included, so set_channel can't wipe the key
            meshtastic_AdminMessage adm = meshtastic_AdminMessage_init_default;
            adm.which_payload_variant = meshtastic_AdminMessage_set_channel_tag;
            adm.set_channel = g_compChans[0];
            strncpy(adm.set_channel.settings.name, nameBuf, sizeof(adm.set_channel.settings.name));
            adm.set_channel.settings.name[sizeof(adm.set_channel.settings.name) - 1] = 0;
            if (sendAdminToNode(adm)) // applied live on the node (no reboot); mirror it
                g_compChans[0] = adm.set_channel;
            return false;
        }
        meshtastic_Channel ch = channels.getByIndex(0);
        strncpy(ch.settings.name, nameBuf, sizeof(ch.settings.name));
        ch.settings.name[sizeof(ch.settings.name) - 1] = 0;
        channels.setChannel(ch);
        channels.onConfigChanged();
        if (nodeDB)
            nodeDB->saveToDisk(SEGMENT_CHANNELS);
        rebootAtMsec = millis() + 1500;
        mode = MODE_REBOOT;
        return true;
    }

    if (editTarget == 4) { // manual clock: HH:MM local -> RTC, for meshes with no time source
        int hh = -1, mm = -1;
        if (sscanf(nameBuf, "%d:%d", &hh, &mm) != 2 && strlen(nameBuf) == 4 &&
            strspn(nameBuf, "0123456789") == 4) { // bare HHMM, no colon
            hh = (nameBuf[0] - '0') * 10 + nameBuf[1] - '0';
            mm = (nameBuf[2] - '0') * 10 + nameBuf[3] - '0';
        }
        if (hh < 0 || hh > 23 || mm < 0 || mm > 59)
            return false; // unparsable: back to Settings, row still shows "not set"
        // Date base: the last honestly-known day if we ever had one (survives
        // reboots via flash), else the build date — see epochNote().
        uint32_t base = savedDateEpoch();
        if (base < buildDateEpoch())
            base = buildDateEpoch();
        int64_t utc = (int64_t)base + hh * 3600 + mm * 60 - (int64_t)g_utcOffsetMin * 60;
#ifdef BUILD_EPOCH
        // perhapsSetRTC() silently refuses any time before the firmware build moment
        // (BUILD_EPOCH) — even with forceUpdate, the check runs first. buildDateEpoch()
        // is midnight of the build DATE, so a local HH:MM in the small hours maps to a
        // UTC instant before that moment and is rejected: the reported "00:10 won't
        // stick, 12:10 does". Roll the date forward whole days until the instant is at
        // or after the build epoch — same HH:MM, nearest date the RTC will accept.
        while (utc < (int64_t)BUILD_EPOCH)
            utc += 86400;
#endif
        struct timeval tv = {(time_t)utc, 0};
        perhapsSetRTC(RTCQualityDevice, &tv, true); // Device quality: phone/mesh still outrank it
        return false;
    }

    // name (long / short): applied live, no reboot
    if (g_radioCompanion) { // rename the linked node via set_owner, like the phone
        meshtastic_AdminMessage adm = meshtastic_AdminMessage_init_default;
        adm.which_payload_variant = meshtastic_AdminMessage_set_owner_tag;
        meshtastic_User &u = adm.set_owner;
        for (int i = 0; i < g_compNodeCount; i++) // start from the node's current names
            if (g_compNodes[i].num == g_linkMyNode) {
                snprintf(u.long_name, sizeof(u.long_name), "%s", g_compNodes[i].longName);
                snprintf(u.short_name, sizeof(u.short_name), "%s", g_compNodes[i].shortName);
                if (editTarget == 1)
                    snprintf(u.short_name, sizeof(u.short_name), "%s", nameBuf);
                else
                    snprintf(u.long_name, sizeof(u.long_name), "%s", nameBuf);
                if (sendAdminToNode(adm)) { // mirror locally so Settings shows it at once
                    snprintf(g_compNodes[i].longName, sizeof(g_compNodes[i].longName), "%s", u.long_name);
                    snprintf(g_compNodes[i].shortName, sizeof(g_compNodes[i].shortName), "%s", u.short_name);
                }
                break;
            }
        return false;
    }
    if (editTarget == 1) {
        strncpy(owner.short_name, nameBuf, sizeof(owner.short_name));
        owner.short_name[sizeof(owner.short_name) - 1] = 0;
    } else {
        strncpy(owner.long_name, nameBuf, sizeof(owner.long_name));
        owner.long_name[sizeof(owner.long_name) - 1] = 0;
    }
    snprintf(owner.id, sizeof(owner.id), "!%08x", (unsigned)(nodeDB ? nodeDB->getNodeNum() : 0));
    if (service)
        service->reloadOwner(true); // update local node DB + broadcast NodeInfo
    if (nodeDB)
        nodeDB->saveToDisk(SEGMENT_DEVICESTATE | SEGMENT_NODEDATABASE); // persist across reboots
    return false;
}

void AdvUI::drawSettings()
{
    lgfx::LGFXBase *g = haveCanvas ? static_cast<lgfx::LGFXBase *>(&canvas) : static_cast<lgfx::LGFXBase *>(&display);

    g->fillScreen(0x0000);

    g->setFont(&lgfx::fonts::Font0);
    g->setTextSize(1);
    g->setTextColor(0x07FF); // cyan
    g->setCursor(4, 3);
    static const char *secNames[] = {"Node", "LoRa", "Position", "Channels", "Bluetooth", "Power", "Device"};
    if (setSection >= 0 && setSection < 7)
        g->printf("Settings / %s", secNames[setSection]);
    else
        g->print("Settings");
    if (setSection < 0) { // app version, right-aligned on the header of the top menu
        const char *ver = ADVUI_VERSION;
        g->setTextColor(0x8410); // gray
        g->setCursor(236 - (int)strlen(ver) * 6, 3);
        g->print(ver);
    }
    g->drawFastHLine(0, 13, 240, 0x39C7);

    const char *labels[kNumSettings] = {
        "Name", "Short", "Region", "Preset", "Slot", "Frequency", "Role", "Hops", "Power", "Rebroadcast",
        "UTC", "Network", "MQTT", "Screen", "Radio", "Font", "Clock", "GPS", "Sort", "Sound",
        "ChanName", "ChanPSK", "Uplink", "Downlink", "PosBcast", "PosSmart", "GpsUpdate",
        "Bluetooth", "Power save", "Wait Bluetooth", "Buzzer", "NodeInfo", "Reboot", "Modules",
        "Names"};
    char vals[kNumSettings][24] = {};
    if (g_radioCompanion) { // rows 0-5 show (and remote-admin edit) the linked node
        meshtastic_NodeInfoLite *me = g_linkMyNode ? nodeByNum(g_linkMyNode) : nullptr;
        snprintf(vals[0], sizeof(vals[0]), "%s", me && me->long_name[0] ? me->long_name : "?");
        snprintf(vals[1], sizeof(vals[1]), "%s", me && me->short_name[0] ? me->short_name : "?");
        snprintf(vals[2], sizeof(vals[2]), "%s",
                 g_compLoraValid ? optName(kRegionOpts, kRegionCount, g_compLora.region) : "?");
        if (g_compLoraValid)
            snprintf(vals[3], sizeof(vals[3]), "%s",
                     g_compLora.use_preset ? optName(kPresetOpts, kPresetCount, g_compLora.modem_preset) : "custom");
        else
            strcpy(vals[3], "?");
        snprintf(vals[4], sizeof(vals[4]), "%s",
                 g_compLoraValid ? optName(kSlotOpts, kSlotCount, g_compLora.channel_num) : "?");
        if (g_compLoraValid && g_compLora.override_frequency > 0)
            snprintf(vals[5], sizeof(vals[5]), "%.3f", (double)g_compLora.override_frequency);
        else
            strcpy(vals[5], g_compLoraValid ? "auto" : "?");
        snprintf(vals[20], sizeof(vals[20]), "%s", chanName(0));
    } else {
        snprintf(vals[0], sizeof(vals[0]), "%s", owner.long_name[0] ? owner.long_name : "(unset)");
        snprintf(vals[1], sizeof(vals[1]), "%s", owner.short_name[0] ? owner.short_name : "(unset)");
        snprintf(vals[2], sizeof(vals[2]), "%s", optName(kRegionOpts, kRegionCount, config.lora.region));
        snprintf(vals[3], sizeof(vals[3]), "%s",
                 config.lora.use_preset ? optName(kPresetOpts, kPresetCount, config.lora.modem_preset) : "custom");
        snprintf(vals[4], sizeof(vals[4]), "%s", optName(kSlotOpts, kSlotCount, config.lora.channel_num));
        if (config.lora.override_frequency > 0)
            snprintf(vals[5], sizeof(vals[5]), "%.3f", (double)config.lora.override_frequency);
        else if (RadioLibInterface::instance && RadioLibInterface::instance->getFreq() > 0)
            // No override: show the OPERATING frequency (region + preset + slot).
            // "auto" here made a slot-20 user doubt their setting was applied and
            // reach for a manual override they didn't need.
            snprintf(vals[5], sizeof(vals[5]), "%.3f", (double)RadioLibInterface::instance->getFreq());
        else
            strcpy(vals[5], "auto");
        snprintf(vals[20], sizeof(vals[20]), "%s", channels.getName(0));
    }
    if (g_radioCompanion) { // LoRa/device rows mirror the linked node too
        snprintf(vals[6], sizeof(vals[6]), "%s",
                 g_compDeviceValid ? optName(kRoleOpts2, kRoleCount, (int)g_compDevice.role) : "?");
        if (g_compLoraValid)
            snprintf(vals[7], sizeof(vals[7]), "%u", (unsigned)g_compLora.hop_limit);
        else
            strcpy(vals[7], "?");
        if (g_compLoraValid)
            snprintf(vals[8], sizeof(vals[8]), "%s", g_compLora.tx_power ? optName(kPowerOpts, kPowerCount, g_compLora.tx_power) : "max");
        else
            strcpy(vals[8], "?");
        snprintf(vals[9], sizeof(vals[9]), "%s",
                 g_compDeviceValid ? optName(kRebroadOpts, kRebroadCount, (int)g_compDevice.rebroadcast_mode) : "?");
    } else {
        snprintf(vals[6], sizeof(vals[6]), "%s", optName(kRoleOpts2, kRoleCount, (int)config.device.role));
        snprintf(vals[7], sizeof(vals[7]), "%u", (unsigned)config.lora.hop_limit);
        snprintf(vals[8], sizeof(vals[8]), "%s", config.lora.tx_power ? optName(kPowerOpts, kPowerCount, config.lora.tx_power) : "max");
        snprintf(vals[9], sizeof(vals[9]), "%s", optName(kRebroadOpts, kRebroadCount, (int)config.device.rebroadcast_mode));
    }
    {
        int om = g_utcOffsetMin, ah = om < 0 ? -om : om;
        if (ah % 60)
            snprintf(vals[10], sizeof(vals[10]), "UTC%c%d:%02d", om < 0 ? '-' : '+', ah / 60, ah % 60);
        else
            snprintf(vals[10], sizeof(vals[10]), "UTC%c%d", om < 0 ? '-' : '+', ah / 60);
    }
    if (config.network.wifi_enabled)
        snprintf(vals[11], sizeof(vals[11]), "%s", config.network.wifi_ssid[0] ? config.network.wifi_ssid : "on");
    else
        strcpy(vals[11], "off");
    strcpy(vals[12], moduleConfig.mqtt.enabled ? "on" : "off");
    strcpy(vals[13], "never");
    for (int i = 0; i < kScreenCount; i++)
        if (kScreenOpts[i].value == (int)g_screenOffSec)
            strcpy(vals[13], kScreenOpts[i].name);
    if (g_radioCompanion)
        snprintf(vals[14], sizeof(vals[14]), "BLE: %s", g_peerName[0] ? g_peerName : "(no node)");
    else
        strcpy(vals[14], "onboard");
    snprintf(vals[15], sizeof(vals[15]), "%s", sdFontState()); // unicode font source (read-only)
    {
        uint32_t now = getTime(false); // device clock: the row doubles as the RTC status
        if (now >= kValidEpoch) {
            uint32_t loc = now + g_utcOffsetMin * 60;
            snprintf(vals[16], sizeof(vals[16]), "%02u:%02u", (unsigned)((loc / 3600u) % 24u),
                     (unsigned)((loc / 60u) % 60u));
        } else
            strcpy(vals[16], "not set");
    }
    if (g_radioCompanion && !g_compPositionValid)
        strcpy(vals[17], "?");
    else {
        const meshtastic_Config_PositionConfig &pc = g_radioCompanion ? g_compPosition : config.position;
        strcpy(vals[17], pc.gps_mode == meshtastic_Config_PositionConfig_GpsMode_ENABLED ? "on" : "off");
    }
    strcpy(vals[18], kSortOpts[g_nodeSort < kSortCount ? g_nodeSort : 0].name);
    strcpy(vals[34], kNameStyleOpts[g_nameStyle < kNameStyleCount ? g_nameStyle : 0].name);
    {
        int on = 0;
        for (int i = 0; i < kSfxCount; i++)
            if (g_sfxMask & (1u << i))
                on++;
        snprintf(vals[19], sizeof(vals[19]), "%d/%d", on, kSfxCount);
    }
    {
        meshtastic_Channel ch = g_radioCompanion ? g_compChans[0] : channels.getByIndex(0);
        bool ok = ch.has_settings;
        if (!ok)
            strcpy(vals[21], "?");
        else if (!ch.settings.psk.size)
            strcpy(vals[21], "none");
        else if (ch.settings.psk.size == 1 && ch.settings.psk.bytes[0] == 1)
            strcpy(vals[21], "default");
        else
            snprintf(vals[21], sizeof(vals[21]), "%u bytes", (unsigned)ch.settings.psk.size);
        strcpy(vals[22], ok ? (ch.settings.uplink_enabled ? "on" : "off") : "?");
        strcpy(vals[23], ok ? (ch.settings.downlink_enabled ? "on" : "off") : "?");
    }
    if (!g_radioCompanion || g_compPositionValid) {
        const meshtastic_Config_PositionConfig &pc = g_radioCompanion ? g_compPosition : config.position;
        snprintf(vals[24], sizeof(vals[24]), "%s",
                 optName(kPosBcastOpts, kPosBcastCount, pc.position_broadcast_secs));
        strcpy(vals[25], pc.position_broadcast_smart_enabled ? "on" : "off");
        snprintf(vals[26], sizeof(vals[26]), "%s",
                 optName(kGpsUpdateOpts, kGpsUpdateCount, pc.gps_update_interval));
    } else
        strcpy(vals[24], "?"), strcpy(vals[25], "?"), strcpy(vals[26], "?");
    if (!g_radioCompanion || g_compBluetoothValid) {
        const meshtastic_Config_BluetoothConfig &bc = g_radioCompanion ? g_compBluetooth : config.bluetooth;
        strcpy(vals[27], bc.enabled ? "on" : "off");
    } else
        strcpy(vals[27], "?");
    if (!g_radioCompanion || g_compPowerValid) {
        const meshtastic_Config_PowerConfig &pc = g_radioCompanion ? g_compPower : config.power;
        strcpy(vals[28], pc.is_power_saving ? "on" : "off");
        snprintf(vals[29], sizeof(vals[29]), "%s", optName(kWaitBtOpts, kWaitBtCount, pc.wait_bluetooth_secs));
    } else
        strcpy(vals[28], "?"), strcpy(vals[29], "?");
    if (!g_radioCompanion || g_compDeviceValid) {
        const meshtastic_Config_DeviceConfig &dc = g_radioCompanion ? g_compDevice : config.device;
        snprintf(vals[30], sizeof(vals[30]), "%s", optName(kBuzzerOpts, kBuzzerCount, dc.buzzer_mode));
        snprintf(vals[31], sizeof(vals[31]), "%s",
                 optName(kNodeInfoOpts, kNodeInfoCount, dc.node_info_broadcast_secs));
    } else
        strcpy(vals[30], "?"), strcpy(vals[31], "?");
    strcpy(vals[32], rebootArmed ? "ENTER again" : ">");
    strcpy(vals[33], ">");

    // What the current level shows: top = sections + direct entries (with a
    // representative value as the preview), sub = the section's flat items.
    const char *rowLabel[kNumSettings];
    const char *rowVal[kNumSettings];
    int listCount;
    if (setSection < 0) {
        static const char *topNames[kTopCount] = {"Node", "LoRa", "Position", "Channels", "Network", "MQTT",
                                                  "Bluetooth", "Power", "Device", "Modules", "Radio", "Sound"};
        // Sections show a ">" marker, not a value: previewing ONE of many
        // sub-items ("LoRa: MediumFast") read as if that WAS the setting and
        // sent people hunting in the wrong place. Direct entries (WiFi, MQTT,
        // Radio, Sound) are single-valued, so their previews stay.
        static const uint8_t topPreview[kTopCount] = {0, 0, 0, 0, 11, 12, 0, 0, 0, 33, 14, 19};
        static const bool topIsSection[kTopCount] = {true, true, true, true, false, false,
                                                     true, true, true, false, false, false};
        listCount = kTopCount;
        for (int i = 0; i < kTopCount; i++) {
            rowLabel[i] = topNames[i];
            rowVal[i] = topIsSection[i] ? ">" : vals[topPreview[i]];
        }
    } else {
        const uint8_t *items = secItems(setSection, listCount);
        for (int i = 0; i < listCount; i++) {
            rowLabel[i] = labels[items[i]];
            rowVal[i] = vals[items[i]];
        }
    }

    const int rowH = 15, top = 15, maxRows = (124 - top) / rowH;
    if (setSel < setScroll)
        setScroll = setSel;
    if (setSel >= setScroll + maxRows)
        setScroll = setSel - maxRows + 1;
    if (setScroll < 0)
        setScroll = 0;
    for (int r = 0; r < maxRows; r++) {
        int i = setScroll + r;
        if (i >= listCount)
            break;
        int y = top + r * rowH;
        if (i == setSel)
            g->fillRect(0, y - 1, 240, rowH, 0x2945); // selection highlight

        g->setFont(&lgfx::fonts::FreeSansBold9pt7b); // same size as the contact list
        g->setTextSize(1);
        g->setTextColor(0xFFFF);
        g->setCursor(6, y + 1);
        g->print(rowLabel[i]);
        int lw = g->textWidth(rowLabel[i]);

        char vbuf[24];
        snprintf(vbuf, sizeof(vbuf), "%s", rowVal[i]);
        fitWidth(g, vbuf, 230 - (6 + lw));
        g->setTextColor(0x9CD3);
        g->setCursor(236 - g->textWidth(vbuf), y + 1);
        g->print(vbuf);
    }

    drawFooter(g, setSection < 0 ? "up/dn   ENTER open   ESC back" : "up/dn   ENTER edit   ESC sections");

    if (haveCanvas)
        canvas.pushSprite(0, 0);
}

// WiFi / MQTT sub-settings page (booleans toggle on Enter, text via the name editor).
void AdvUI::drawNetPage()
{
    lgfx::LGFXBase *g = haveCanvas ? static_cast<lgfx::LGFXBase *>(&canvas) : static_cast<lgfx::LGFXBase *>(&display);

    g->fillScreen(0x0000);
    g->setFont(&lgfx::fonts::Font0);
    g->setTextSize(1);
    g->setTextColor(0x07FF);
    g->setCursor(4, 3);
    g->print(netPage == 0 ? "WiFi" : "MQTT");
    if (netPage == 1) {
        // Live connection state in the header: a user staring at correct-looking
        // settings can't otherwise tell "connected" from "still trying" (field
        // question). isConnectedDirectly() is the broker link itself.
        const char *st;
        uint16_t sc;
        if (!moduleConfig.mqtt.enabled) {
            st = "off";
            sc = 0x8410;
        } else if (mqtt && mqtt->isConnectedDirectly()) {
            st = "connected";
            sc = 0x07E0;
        } else if (!channels.anyMqttEnabled()) {
            // The engine parks the MQTT thread for good unless a channel opts in
            // (uplink or downlink), so "connecting..." here was a lie: nothing was
            // ever dialled. Say what's actually missing — the toggles are below.
            st = "no channel";
            sc = 0xF800;
        } else if (moduleConfig.mqtt.proxy_to_client_enabled) {
            st = "via phone"; // proxied: a direct socket is never opened by design
            sc = 0x07FF;
        } else {
            st = "connecting...";
            sc = 0xFFE0;
        }
        g->setTextColor(sc);
        g->setCursor(238 - (int)strlen(st) * 6, 3);
        g->print(st);
    }
    g->drawFastHLine(0, 13, 240, 0x39C7);

    const NetField *f = netFields(netPage);
    int cnt = netFieldCount(netPage);
    const int rowH = 15, top = 15, maxRows = (124 - top) / rowH;
    if (netSel < netScroll)
        netScroll = netSel;
    if (netSel >= netScroll + maxRows)
        netScroll = netSel - maxRows + 1;
    if (netScroll < 0)
        netScroll = 0;

    for (int r = 0; r < maxRows; r++) {
        int i = netScroll + r;
        if (i >= cnt)
            break;
        int y = top + r * rowH;
        if (i == netSel)
            g->fillRect(0, y - 1, 240, rowH, 0x2945);
        g->setFont(&lgfx::fonts::FreeSansBold9pt7b);
        g->setTextSize(1);
        g->setTextColor(0xFFFF);
        g->setCursor(6, y + 1);
        g->print(f[i].label);
        int lw = g->textWidth(f[i].label);

        char v[26];
        bool on = false;
        if (f[i].isBool) {
            on = netGetBool(netPage, i);
            strcpy(v, on ? "on" : "off");
        } else {
            const char *t = netGetText(netPage, i);
            bool pass = (netPage == 0 && i == 2) || (netPage == 1 && i == 3);
            if (!t[0])
                strcpy(v, (netPage == 1 && i == 1) ? "(default)" : "(unset)");
            else if (pass) {
                int n = (int)strlen(t);
                if (n > 20)
                    n = 20;
                memset(v, '*', n);
                v[n] = 0;
            } else {
                strncpy(v, t, sizeof(v));
                v[sizeof(v) - 1] = 0;
            }
        }
        g->setTextColor(on ? 0x07E0 : 0x9CD3); // green when a toggle is on
        fitWidth(g, v, 230 - (6 + lw));
        g->setCursor(236 - g->textWidth(v), y + 1);
        g->print(v);
    }

#if HAS_WIFI
    // Live connection status (WiFi page only): the rows above show what's configured,
    // this shows what the radio is actually doing right now — so a wrong network or a
    // 5 GHz SSID reads as "AP not found" on the device instead of just silently not
    // connecting (which is exactly how it used to fail with no on-device feedback).
    if (netPage == 0 && config.network.wifi_enabled) {
        int sy = top + 3 * rowH + 8; // just below the 3 WiFi fields
        g->drawFastHLine(0, sy - 6, 240, 0x39C7);
        g->setFont(&lgfx::fonts::FreeSansBold9pt7b);
        g->setTextSize(1);
        g->setTextColor(0xFFFF);
        g->setCursor(6, sy);
        g->print("Status");

        char st[24];
        uint16_t col;
        bool connected = false;
        if (netDirty) {
            // Edits on this page aren't live until ESC saves + reboots — the radio
            // still runs the old config, so a WiFi.status() readout here would be
            // misleading (it reads "connecting" while nothing is actually happening).
            col = 0xFFE0; // yellow
            strcpy(st, "ESC to apply");
        } else {
            int ws = WiFi.status();
            uint8_t rsn = getWifiDisconnectReason();
            if (ws == WL_CONNECTED) {
                col = 0x07E0; // green
                strcpy(st, "connected");
                connected = true;
            } else if (ws == WL_NO_SSID_AVAIL || rsn == 201) { // 201 = NO_AP_FOUND
                col = 0xF800;                                  // red
                strcpy(st, "AP not found");
            } else if (ws == WL_CONNECT_FAILED || rsn == 15 || rsn == 2) { // bad password / auth
                col = 0xF800;
                strcpy(st, "auth failed");
            } else {
                col = 0xFFE0; // yellow
                strcpy(st, "connecting...");
            }
        }
        fitWidth(g, st, 150);
        g->setTextColor(col);
        g->setCursor(236 - g->textWidth(st), sy);
        g->print(st);

        if (connected) { // second line: IP + signal once the link is up
            char ln[40];
            snprintf(ln, sizeof(ln), "%s  %ddBm", WiFi.localIP().toString().c_str(), (int)WiFi.RSSI());
            g->setFont(&lgfx::fonts::Font0);
            g->setTextColor(0x9CD3);
            g->setCursor(6, sy + 16);
            g->print(ln);
        }
    }
#endif

    drawFooter(g, netDirty ? "ENTER edit   ESC save+reboot" : "ENTER edit   ESC back");

    if (haveCanvas)
        canvas.pushSprite(0, 0);
}

// Per-SFX on/off toggles (persisted in /advui_ui.bin via g_sfxMask).
void AdvUI::drawSoundPage()
{
    lgfx::LGFXBase *g = haveCanvas ? static_cast<lgfx::LGFXBase *>(&canvas) : static_cast<lgfx::LGFXBase *>(&display);

    g->fillScreen(0x0000);
    g->setFont(&lgfx::fonts::Font0);
    g->setTextSize(1);
    g->setTextColor(0x07FF);
    g->setCursor(4, 3);
    g->print("Sound");
    {
        int on = 0;
        for (int i = 0; i < kSfxCount; i++)
            if (g_sfxMask & (1u << i))
                on++;
        char st[12];
        snprintf(st, sizeof(st), "%d/%d", on, kSfxCount);
        g->setTextColor(0x8410);
        g->setCursor(238 - (int)strlen(st) * 6, 3);
        g->print(st);
    }
    g->drawFastHLine(0, 13, 240, 0x39C7);

    const int rowH = 15, top = 15, maxRows = (124 - top) / rowH;
    if (sndSel < sndScroll)
        sndScroll = sndSel;
    if (sndSel >= sndScroll + maxRows)
        sndScroll = sndSel - maxRows + 1;
    if (sndScroll < 0)
        sndScroll = 0;

    for (int r = 0; r < maxRows; r++) {
        int i = sndScroll + r;
        if (i >= kSfxCount)
            break;
        int y = top + r * rowH;
        if (i == sndSel)
            g->fillRect(0, y - 1, 240, rowH, 0x2945);
        g->setFont(&lgfx::fonts::FreeSansBold9pt7b);
        g->setTextSize(1);
        g->setTextColor(0xFFFF);
        g->setCursor(6, y + 1);
        g->print(kSfxLabels[i]);

        bool on = (g_sfxMask & (1u << i)) != 0;
        const char *v = on ? "on" : "off";
        g->setTextColor(on ? 0x07E0 : 0x9CD3);
        g->setCursor(236 - g->textWidth(v), y + 1);
        g->print(v);
    }

    drawFooter(g, "ENTER toggle   ESC back");

    if (haveCanvas)
        canvas.pushSprite(0, 0);
}

void AdvUI::drawModPage()
{
    lgfx::LGFXBase *g = haveCanvas ? static_cast<lgfx::LGFXBase *>(&canvas) : static_cast<lgfx::LGFXBase *>(&display);
    static const char *labels[] = {"NeighborInfo", "Neighbor over LoRa", "ExtNotify", "Ext alert message",
                                   "Environment measure", "Device interval"};
    g->fillScreen(0x0000);
    g->setFont(&lgfx::fonts::Font0);
    g->setTextSize(1);
    g->setTextColor(0x07FF);
    g->setCursor(4, 3);
    g->print("Modules");
    g->drawFastHLine(0, 13, 240, 0x39C7);
    const int rowH = 15, top = 15, maxRows = (124 - top) / rowH;
    if (modSel < modScroll)
        modScroll = modSel;
    if (modSel >= modScroll + maxRows)
        modScroll = modSel - maxRows + 1;
    for (int r = 0; r < maxRows; r++) {
        int i = modScroll + r;
        if (i >= kModCount)
            break;
        int field = kModFields[i];
        int y = top + r * rowH;
        if (i == modSel)
            g->fillRect(0, y - 1, 240, rowH, 0x2945);
        g->setFont(&lgfx::fonts::FreeSansBold9pt7b);
        g->setTextColor(0xFFFF);
        g->setCursor(6, y + 1);
        g->print(labels[field]);
        char value[20];
        if (field == 0)
            strcpy(value, moduleConfig.neighbor_info.enabled ? "on" : "off");
        else if (field == 1)
            strcpy(value, moduleConfig.neighbor_info.transmit_over_lora ? "on" : "off");
        else if (field == 2)
            strcpy(value, moduleConfig.external_notification.enabled ? "on" : "off");
        else if (field == 3)
            strcpy(value, moduleConfig.external_notification.alert_message ? "on" : "off");
        else if (field == 4)
            strcpy(value, moduleConfig.telemetry.environment_measurement_enabled ? "on" : "off");
        else if (!moduleConfig.telemetry.device_update_interval)
            strcpy(value, "default");
        else
            snprintf(value, sizeof(value), "%us", (unsigned)moduleConfig.telemetry.device_update_interval);
        g->setTextColor(0x9CD3);
        g->setCursor(236 - g->textWidth(value), y + 1);
        g->print(value);
    }
    drawFooter(g, modDirty ? "ENTER change   ESC save+reboot" : "ENTER change   ESC back");
    if (haveCanvas)
        canvas.pushSprite(0, 0);
}

// Companion: scan for Meshtastic nodes over BLE and pick the radio to pair with.
void AdvUI::drawBleScan()
{
    lgfx::LGFXBase *g = haveCanvas ? static_cast<lgfx::LGFXBase *>(&canvas) : static_cast<lgfx::LGFXBase *>(&display);

    g->fillScreen(0x0000);
    g->setFont(&lgfx::fonts::Font0);
    g->setTextSize(1);
    g->setTextColor(0x07FF);
    g->setCursor(4, 3);
    g->print("Find node");
    g->setTextColor(g_scanning ? 0xFFE0 : 0x8410);
    char st[20];
    if (g_scanning)
        strcpy(st, "scanning...");
    else
        snprintf(st, sizeof(st), "%d found", g_scanCount);
    g->setCursor(238 - g->textWidth(st), 3);
    g->print(st);
    g->drawFastHLine(0, 13, 240, 0x39C7);

    if (bleSel >= g_scanCount)
        bleSel = g_scanCount ? g_scanCount - 1 : 0;
    const int rowH = 18, top = 15;
    if (g_scanCount == 0) {
        g->setFont(&lgfx::fonts::FreeSansBold9pt7b);
        g->setTextColor(0x630C);
        g->setCursor(6, 50);
        g->print(g_bleUnsupported ? "Companion image needed" : g_scanning ? "Listening..." : "No nodes found");
        g->setFont(&lgfx::fonts::Font0);
        g->setTextColor(0x8410);
        g->setCursor(6, 70);
        g->print(g_bleUnsupported ? "flash the companion firmware from the installer"
                                  : "node powered + BT on, phone app closed");
    }
    for (int i = 0; i < g_scanCount && i < 5; i++) {
        int y = top + i * rowH;
        if (i == bleSel)
            g->fillRect(0, y - 1, 240, rowH, 0x2945);
        char nm[24];
        snprintf(nm, sizeof(nm), "%s", g_scanHits[i].name[0] ? g_scanHits[i].name : g_scanHits[i].addr);
        fitWidthEmotes(g, nm, 180);
        bool saved = g_peerAddr[0] && !strcmp(g_peerAddr, g_scanHits[i].addr);
        printLineEmotes(g, 6, y + 1, nm, saved ? 0xFFE0 : 0xFFFF, 1);
        char rb[10];
        snprintf(rb, sizeof(rb), "%ddB", g_scanHits[i].rssi);
        g->setFont(&lgfx::fonts::Font0);
        g->setTextColor(g_scanHits[i].rssi > -70 ? 0x07E0 : 0x8410);
        g->setCursor(236 - g->textWidth(rb), y + 5);
        g->print(rb);
    }

    if (bleSavedMs && millis() - bleSavedMs < 4000) {
        g->setFont(&lgfx::fonts::Font0);
        g->setTextColor(0x07E0);
        g->setCursor(4, 108);
        g->printf("saved: %s  (link lands in A3)", g_peerName);
    }
    drawFooter(g, "up/dn  ENTER connect  R rescan  ESC");

    if (haveCanvas)
        canvas.pushSprite(0, 0);
}

// Companion: the node is showing a pairing PIN on its screen — type it here.
void AdvUI::drawBlePin()
{
    lgfx::LGFXBase *g = haveCanvas ? static_cast<lgfx::LGFXBase *>(&canvas) : static_cast<lgfx::LGFXBase *>(&display);

    g->fillScreen(0x0000);
    g->setFont(&lgfx::fonts::Font0);
    g->setTextSize(1);
    g->setTextColor(0x07FF);
    g->setCursor(4, 3);
    g->printf("Pairing with %s", g_peerName);
    g->drawFastHLine(0, 13, 240, 0x39C7);

    g->setTextColor(0x8410);
    g->setCursor(24, 34);
    g->print("enter the PIN shown on the node");

    g->setFont(&lgfx::fonts::FreeSansBold9pt7b);
    g->setTextSize(2);
    g->setTextColor(0xFFFF);
    char shown[16];
    snprintf(shown, sizeof(shown), "%s_", pinBuf);
    g->setCursor((240 - g->textWidth(shown)) / 2, 58);
    g->print(shown);
    g->setTextSize(1);

    g->setFont(&lgfx::fonts::Font0);
    g->setTextColor(0x630C);
    g->setCursor(30, 96);
    g->print("node has no screen? try 123456");

    drawFooter(g, "digits  ENTER ok  ESC cancel");

    if (haveCanvas)
        canvas.pushSprite(0, 0);
}

// Local mode: a phone is pairing with US — show the passkey it must enter (the
// stock screen that would display it is compiled out).
void AdvUI::drawBtPin()
{
    lgfx::LGFXBase *g = haveCanvas ? static_cast<lgfx::LGFXBase *>(&canvas) : static_cast<lgfx::LGFXBase *>(&display);

    g->fillScreen(0x0000);
    g->setFont(&lgfx::fonts::Font0);
    g->setTextSize(1);
    g->setTextColor(0x07FF);
    g->setCursor(4, 3);
    g->print("Bluetooth pairing");
    g->drawFastHLine(0, 13, 240, 0x39C7);

    g->setTextColor(0x8410);
    g->setCursor(30, 30);
    g->print("enter this code on the phone");

    char pin[16] = "";
    if (bluetoothStatus->getConnectionState() == meshtastic::BluetoothStatus::ConnectionState::PAIRING)
        // The engine stores the passkey via std::to_string, which drops leading
        // zeros (its own screen re-pads with %06u; the status string doesn't).
        // A "1234" shown for passkey 001234 makes the phone reject the pairing.
        snprintf(pin, sizeof(pin), "%06u", (unsigned)strtoul(bluetoothStatus->getPasskey().c_str(), nullptr, 10));
    g->setFont(&lgfx::fonts::FreeSansBold9pt7b);
    g->setTextSize(2);
    g->setTextColor(0xFFFF);
    g->setCursor((240 - g->textWidth(pin)) / 2, 56);
    g->print(pin);
    g->setTextSize(1);

    drawFooter(g, "ESC hide");

    if (haveCanvas)
        canvas.pushSprite(0, 0);
}

// Companion: link progress/status against the saved node.
void AdvUI::drawBleLink()
{
    lgfx::LGFXBase *g = haveCanvas ? static_cast<lgfx::LGFXBase *>(&canvas) : static_cast<lgfx::LGFXBase *>(&display);

    g->fillScreen(0x0000);
    g->setFont(&lgfx::fonts::Font0);
    g->setTextSize(1);
    g->setTextColor(0x07FF);
    g->setCursor(4, 3);
    g->print("Companion link");
    g->drawFastHLine(0, 13, 240, 0x39C7);

    g->setFont(&lgfx::fonts::FreeSansBold9pt7b);
    g->setTextSize(1);
    g->setTextColor(0xFFFF);
    g->setCursor(6, 24);
    char nm[26];
    snprintf(nm, sizeof(nm), "%s", g_peerName[0] ? g_peerName : g_peerAddr);
    fitWidth(g, nm, 228);
    g->print(nm);

    const char *st;
    uint16_t sc;
    switch (g_linkState) {
    case BLE_CONNECTING: st = "connecting..."; sc = 0xFFE0; break;
    case BLE_PAIRING:    st = "pairing: PIN on the node"; sc = 0xFFE0; break;
    case BLE_CONNECTED:  st = "connected"; sc = 0x07E0; break;
    case BLE_FAILED:     st = g_linkErr[0] ? g_linkErr : "failed"; sc = 0xF800; break;
    default:             st = "idle"; sc = 0x8410; break;
    }
    g->setCursor(6, 48);
    g->setTextColor(sc);
    g->print(st);

    g->setFont(&lgfx::fonts::Font0);
    g->setTextColor(0x9CD3);
    g->setCursor(6, 72);
    g->printf("packets rx: %u", (unsigned)g_linkRxPkts);
    if (g_linkMyNode) {
        g->setCursor(6, 84);
        g->printf("node id: !%08x", (unsigned)g_linkMyNode);
    }
    if (g_linkRssi) {
        g->setCursor(130, 72);
        g->printf("link: %ddB", (int)g_linkRssi);
    }
    if (g_linkNodeBatt >= 0) {
        g->setCursor(130, 84);
        g->printf("node batt: %d%%", (int)g_linkNodeBatt);
    }
    if (g_linkState == BLE_CONNECTED && g_linkConfigDone) {
        g->setTextColor(0x07E0);
        g->setCursor(6, 102);
        g->printf("link OK - %d nodes synced", (int)g_compNodeCount);
    }

    drawFooter(g, g_linkState == BLE_FAILED ? "auto-retry  R now  F forget  ESC"
                                            : "R reconnect  F forget  ESC scan");

    if (haveCanvas)
        canvas.pushSprite(0, 0);
}

void AdvUI::drawPickList()
{
    lgfx::LGFXBase *g = haveCanvas ? static_cast<lgfx::LGFXBase *>(&canvas) : static_cast<lgfx::LGFXBase *>(&display);

    g->fillScreen(0x0000);

    PickList pl = pickListFor(pickTarget);
    const EnumOpt *opts = pl.opts;
    int cnt = pl.cnt;

    g->setFont(&lgfx::fonts::Font0);
    g->setTextSize(1);
    g->setTextColor(0x07FF); // cyan
    g->setCursor(4, 3);
    g->print(pl.title);
    g->drawFastHLine(0, 13, 240, 0x39C7);

    const int rowH = 18, top = 15, maxRows = (124 - top) / rowH;
    if (pickSel < pickScroll)
        pickScroll = pickSel;
    if (pickSel >= pickScroll + maxRows)
        pickScroll = pickSel - maxRows + 1;
    if (pickScroll < 0)
        pickScroll = 0;

    int y = top;
    for (int r = 0; r < maxRows; r++) {
        int i = pickScroll + r;
        if (i >= cnt)
            break;
        if (i == pickSel)
            g->fillRect(0, y - 1, 240, rowH, 0x2945);
        g->setFont(&lgfx::fonts::FreeSansBold9pt7b);
        g->setTextSize(1);
        g->setTextColor(0xFFFF);
        g->setCursor(8, y + 1);
        g->print(opts[i].name);
        y += rowH;
    }

    drawFooter(g, "up/dn   ENTER select   ESC back");

    if (haveCanvas)
        canvas.pushSprite(0, 0);
}

void AdvUI::drawReboot()
{
    lgfx::LGFXBase *g = haveCanvas ? static_cast<lgfx::LGFXBase *>(&canvas) : static_cast<lgfx::LGFXBase *>(&display);

    g->fillScreen(0x0000);
    g->setFont(&lgfx::fonts::FreeSansBold9pt7b);
    g->setTextSize(1);
    g->setTextColor(0xFFE0); // yellow
    const char *t1 = "Applying settings";
    g->setCursor((240 - g->textWidth(t1)) / 2, 50);
    g->print(t1);
    g->setTextColor(0x8410);
    const char *t2 = "rebooting...";
    g->setCursor((240 - g->textWidth(t2)) / 2, 74);
    g->print(t2);

    if (haveCanvas)
        canvas.pushSprite(0, 0);
}

// Emoji palette: a grid of bitmaps; Enter inserts the picked emoji into the message.
void AdvUI::drawEmoji()
{
    lgfx::LGFXBase *g = haveCanvas ? static_cast<lgfx::LGFXBase *>(&canvas) : static_cast<lgfx::LGFXBase *>(&display);

    g->fillScreen(0x0000);
    g->setFont(&lgfx::fonts::Font0);
    g->setTextSize(1);
    g->setTextColor(0x07FF); // cyan
    g->setCursor(4, 3);
    g->print("Emoji");
    g->drawFastHLine(0, 13, 240, 0x39C7);

    const int cols = 6, cellW = 40, cellH = 26, top = 16;
    for (int i = 0; i < kEmojiCount; i++) {
        int x = (i % cols) * cellW, y = top + (i / cols) * cellH;
        if (i == emojiSel)
            g->fillRect(x + 1, y, cellW - 2, cellH, 0x2945); // selection highlight
        const graphics::Emote *em = nullptr;
        if (emoteMatch(kEmojiPalette[i], &em) > 0 && em)
            g->drawXBitmap(x + (cellW - em->width) / 2, y + (cellH - em->height) / 2, em->bitmap, em->width, em->height,
                           0xFFFF);
    }
    drawFooter(g, "arrows  ENTER insert  ESC back");

    if (haveCanvas)
        canvas.pushSprite(0, 0);
}

#ifdef ADVUI_SCREENSHOT
static bool shotLive = false; // 'L' over serial: dump the frame right after the next render

// Dumps the current canvas (rgb332) as hex over serial, framed by markers, so a host
// script can rebuild a PNG. Dev-only: gated out of the release build.
void AdvUI::screenshot(const char *name)
{
    if (!haveCanvas)
        return;
    Serial.setTxTimeoutMs(1000); // blocking TX: the USB-CDC guard (0) drops bytes on big writes
    const uint8_t *buf = (const uint8_t *)canvas.getBuffer();
    int w = display.width(), h = display.height();
    int stride = (int)(canvas.bufferLength() / h);
    Serial.printf("\n@@SHOT %s %d %d\n", name, w, h);
    static const char hexd[] = "0123456789abcdef";
    char line[512];
    for (int y = 0; y < h; y++) {
        int p = 0;
        for (int x = 0; x < w; x++) {
            uint8_t v = buf[y * stride + x];
            line[p++] = hexd[v >> 4];
            line[p++] = hexd[v & 0xF];
        }
        line[p] = 0;
        Serial.println(line);
        Serial.flush(); // one row at a time so nothing is dropped
    }
    Serial.println("@@END");
    Serial.flush();
    Serial.setTxTimeoutMs(0); // restore the USB-CDC guard
    delay(30);
}

// Renders each screen with sample data and dumps it, then restores all state in RAM
// (nothing is persisted — saveMsgs is never called, and the message ring is snapshotted
// and put back). No reboot, so the USB CDC stays up for the host to read.
void AdvUI::runDemoDump()
{
    uint32_t me = myNodeNum();

    static Msg backup[kMaxMsgs];
    memcpy(backup, g_msgs, sizeof(g_msgs));
    static Reaction rBackup[kMaxReacts];
    memcpy(rBackup, g_reacts, sizeof(g_reacts));
    int brC = g_reactCount, brN = g_reactNext;
    int bCount = g_msgCount;
    bool bDirty = g_msgsDirty;
    Mode bMode = mode;
    uint32_t bSel = selectedNum;
    int bChan = selectedChannel, bScroll = chatScroll;

    drawSplash();
    screenshot("splash");

    mode = MODE_NODES;
    sel = 0;
    scrollTop = 0;
    rebuildFiltered();
    drawNodeList();
    screenshot("nodes");

    // Controlled demo history: clear the real ring (restored from backup on exit) so
    // screenshots show only our sample data, not real (possibly non-English) chats.
    g_msgCount = 0;
    uint32_t peer = (filteredCount > 0 && nodeDB) ? nodeDB->getMeshNodeByIndex(filtered[0])->num : me;
    uint32_t other = (filteredCount > 1 && nodeDB) ? nodeDB->getMeshNodeByIndex(filtered[1])->num : peer + 1;
    uint32_t t = 1751720400;
    // a channel conversation from a different node, left unread -> envelope in the chats list
    addMsg(other, NODENUM_BROADCAST, 0, t - 200, true, "Anyone up for a mesh test? \U0001F440", 0, MSG_IN);
    // a DM: mostly English with one Cyrillic line to showcase non-Latin text
    addMsg(peer, me, 0, t, false, "Hey, you on the mesh?", 0, MSG_IN);
    addMsg(me, peer, 0, t + 60, false, "Yep, 5/5 \U0001F44D", 1, MSG_DELIVERED);
    addMsg(peer, me, 0, t + 120, false, "Отлично, погнали \U0001F525", 3, MSG_IN); // Cyrillic showcase
    addMsg(me, peer, 0, t + 180, false, "On my way \U0001F642", 2, MSG_SENDING);
    g_reactCount = 0;
    g_reactNext = 0;
    addReaction(1, peer, "\U0001F44D"); // their tapback on our "Yep, 5/5"
    selectedChannel = -1;
    selectedNum = peer;
    chatScroll = 0;
    mode = MODE_NODE;
    drawNode();
    screenshot("chat");

    reactSel = 1; // react mode: strip open on the Cyrillic message
    reactStrip = true;
    reactPick = 0;
    drawNode();
    screenshot("react");
    reactSel = -1;
    reactStrip = false;
    pendingReplyId = 0;

    sel = 0;
    scrollTop = 0;
    mode = MODE_CHATS;
    drawChats();
    screenshot("chats");

    emojiSel = 0;
    mode = MODE_EMOJI;
    drawEmoji();
    screenshot("emoji");

    setSel = 0;
    setSection = -1; // the sectioned top menu (Node / LoRa / WiFi / ...)
    mode = MODE_SETTINGS;
    drawSettings();
    screenshot("settings");

    setSection = 1; // the LoRa section expanded (region, preset, role, hops, power...)
    setSel = 0;
    setScroll = 0;
    drawSettings();
    screenshot("lora");
    setSection = -1;

    pickTarget = 2;
    pickSel = optIndex(kUtcOpts, kUtcCount, 180); // Moscow, for a nice sample
    pickScroll = pickSel > 3 ? pickSel - 3 : 0;
    mode = MODE_PICKLIST;
    drawPickList();
    screenshot("utc");

    // WiFi / MQTT pages with sample values (restored right after — never saved)
    meshtastic_Config_NetworkConfig bnet = config.network;
    meshtastic_ModuleConfig_MQTTConfig bmqtt = moduleConfig.mqtt;
    config.network.wifi_enabled = true;
    strcpy(config.network.wifi_ssid, "HomeWiFi");
    strcpy(config.network.wifi_psk, "s3cret-pass");
    moduleConfig.mqtt.enabled = true;
    moduleConfig.mqtt.address[0] = 0;
    moduleConfig.mqtt.encryption_enabled = true;
    strcpy(moduleConfig.mqtt.root, "msh");
    netSel = 0;
    netScroll = 0;
    netPage = 0;
    drawNetPage();
    screenshot("wifi");
    netPage = 1;
    drawNetPage();
    screenshot("mqtt");
    config.network = bnet;
    moduleConfig.mqtt = bmqtt;

    // Unicode showcase: several scripts in one thread (needs the font partition/SD)
    g_msgCount = 0;
    g_reactCount = 0;
    g_reactNext = 0;
    addMsg(peer, me, 0, t - 200, false, "\xe4\xbd\xa0\xe5\xa5\xbd\xef\xbc\x81", 0, MSG_IN);         // 你好！ (Chinese)
    addMsg(peer, me, 0, t - 160, false, "\xe3\x81\x93\xe3\x82\x93\xe3\x81\xab\xe3\x81\xa1\xe3\x81\xaf", 0, MSG_IN); // こんにちは (Japanese)
    addMsg(me, peer, 0, t - 120, false, "\xce\x93\xce\xb5\xce\xb9\xce\xb1! \xd7\xa9\xd7\x9c\xd7\x95\xd7\x9d", 0, MSG_DELIVERED); // Γεια! שלום
    addMsg(peer, me, 0, t - 60, false, "\xed\x95\x9c\xea\xb5\xad\xec\x96\xb4 \xf0\x9f\x91\x8d", 0, MSG_IN); // 한국어 👍 (Korean + emoji)
    selectedChannel = -1;
    selectedNum = peer;
    chatScroll = 0;
    mode = MODE_NODE;
    drawNode();
    screenshot("unicode");

    // Companion screens (sample link state; these globals only matter in companion mode)
    g_scanCount = 3;
    g_scanning = false;
    snprintf(g_scanHits[0].name, sizeof(g_scanHits[0].name), "Heltec-V3 mesh");
    snprintf(g_scanHits[0].addr, sizeof(g_scanHits[0].addr), "a1:b2:c3:d4:e5:f6");
    g_scanHits[0].rssi = -52;
    snprintf(g_scanHits[1].name, sizeof(g_scanHits[1].name), "T-Beam Garden");
    snprintf(g_scanHits[1].addr, sizeof(g_scanHits[1].addr), "11:22:33:44:55:66");
    g_scanHits[1].rssi = -74;
    snprintf(g_scanHits[2].name, sizeof(g_scanHits[2].name), "RAK-Roof");
    snprintf(g_scanHits[2].addr, sizeof(g_scanHits[2].addr), "aa:bb:cc:dd:ee:ff");
    g_scanHits[2].rssi = -81;
    bleSel = 0;
    mode = MODE_BLESCAN;
    drawBleScan();
    screenshot("bscan");

    snprintf(g_peerName, sizeof(g_peerName), "Heltec-V3 mesh");
    snprintf(pinBuf, sizeof(pinBuf), "6579");
    pinLen = 4;
    mode = MODE_BLEPIN;
    drawBlePin();
    screenshot("bpin");

    g_linkState = BLE_CONNECTED;
    g_linkConfigDone = true;
    g_linkRxPkts = 214;
    g_linkMyNode = 0x8fa02080;
    g_linkRssi = -58;
    g_linkNodeBatt = 87;
    g_compNodeCount = 42;
    mode = MODE_BLELINK;
    drawBleLink();
    screenshot("blink");
    g_linkState = BLE_IDLE;
    g_linkConfigDone = false;
    g_scanCount = 0;
    g_peerName[0] = 0;
    pinLen = 0;
    pinBuf[0] = 0;

    // --- Usage-scenario frames (a01..) for the animated hero: pick the chat,
    // type, send, get the delivery check, receive the reply, scroll the history.
    InputMode bInput = g_inputMode;
    g_inputMode = INPUT_EN;
    imeReset();
    g_msgCount = 0;
    g_reactCount = 0;
    g_reactNext = 0;
    addMsg(peer, me, 0, t - 900, false, "Radio check?", 11, MSG_IN);
    addMsg(me, peer, 0, t - 840, false, "Loud and clear \U0001F44D", 12, MSG_DELIVERED);
    addMsg(peer, me, 0, t - 300, false, "Bridge at seven?", 13, MSG_IN);
    addMsg(me, peer, 0, t - 240, false, "Deal", 14, MSG_DELIVERED);
    addMsg(peer, me, 0, t, true, "Ты где? \U0001F440", 15, MSG_IN); // unread -> the envelope on home

    sel = 0;
    scrollTop = 0;
    mode = MODE_CHATS;
    drawChats();
    screenshot("a01"); // home: the DM on top with an unread envelope

    selectedChannel = -1;
    selectedNum = peer;
    chatAnchorMsgIdx = firstUnreadIdx();
    chatScroll = 0;
    mode = MODE_NODE;
    drawNode();
    screenshot("a02"); // opened at the first unread

    mode = MODE_COMPOSE;
    const char *typing[] = {"O", "On m", "On my w", "On my way", "On my way \U0001F642"};
    for (unsigned i = 0; i < sizeof(typing) / sizeof(typing[0]); i++) {
        snprintf(msgBuf, sizeof(msgBuf), "%s", typing[i]);
        msgLen = (uint8_t)strlen(msgBuf);
        drawNode();
        char nm[8];
        snprintf(nm, sizeof(nm), "a%02u", 3 + i);
        screenshot(nm); // a03..a07: the reply being typed
    }
    msgBuf[0] = 0;
    msgLen = 0;
    addMsg(me, peer, 0, t + 60, false, "On my way \U0001F642", 16, MSG_SENDING);
    mode = MODE_NODE;
    chatScroll = 0;
    drawNode();
    screenshot("a08"); // sent: the pending dot
    for (int i = 0; i < g_msgCount; i++)
        if (g_msgs[i].id == 16)
            g_msgs[i].status = MSG_DELIVERED; // the routing ACK lands
    drawNode();
    screenshot("a09"); // the green check
    addMsg(peer, me, 0, t + 120, false, "Same, see you there \U0001F44D", 17, MSG_IN);
    drawNode();
    screenshot("a10"); // their reply arrives
    chatScroll = 4;
    drawNode();
    screenshot("a11"); // scrolling back through the history
    chatScroll = 8;
    drawNode();
    screenshot("a12");
    chatScroll = 0;
    drawNode();
    screenshot("a13"); // back at the newest message
    g_inputMode = bInput;
    imeReset();

    Serial.println("@@DONE");
    Serial.flush();

    memcpy(g_msgs, backup, sizeof(g_msgs)); // put the real conversation ring back
    memcpy(g_reacts, rBackup, sizeof(g_reacts));
    g_reactCount = brC;
    g_reactNext = brN;
    g_msgCount = bCount;
    g_msgsDirty = bDirty;
    mode = bMode;
    selectedNum = bSel;
    selectedChannel = bChan;
    chatScroll = bScroll;
    rebuildFiltered();
    while (Serial.available())
        Serial.read(); // drop any buffered triggers so we don't dump again in a burst
}
#endif

// Applies a radio-config pick (by pickTarget: 0 region, 1 preset, 5 role,
// 6 hop limit, 7 TX power, 8 rebroadcast mode), persists it, and schedules the
// reboot the radio needs. In companion mode it goes to the linked node as a
// set_config admin message instead — the node saves and reboots itself.
void AdvUI::applyLoRa(int target, int value)
{
    bool devCfg = target == 5 || target == 8; // role / rebroadcast live in DeviceConfig

    if (g_radioCompanion) {
        if (devCfg ? !g_compDeviceValid : !g_compLoraValid)
            return;
        meshtastic_AdminMessage adm = meshtastic_AdminMessage_init_default;
        adm.which_payload_variant = meshtastic_AdminMessage_set_config_tag;
        if (devCfg) {
            adm.set_config.which_payload_variant = meshtastic_Config_device_tag;
            meshtastic_Config_DeviceConfig &dc = adm.set_config.payload_variant.device;
            dc = g_compDevice;
            if (target == 5)
                dc.role = (meshtastic_Config_DeviceConfig_Role)value;
            else
                dc.rebroadcast_mode = (meshtastic_Config_DeviceConfig_RebroadcastMode)value;
            if (sendAdminToNode(adm)) {
                g_compDevice = dc; // optimistically ours; the reconnect config stream confirms
                mode = MODE_BLELINK;
            }
            return;
        }
        adm.set_config.which_payload_variant = meshtastic_Config_lora_tag;
        meshtastic_Config_LoRaConfig &lc = adm.set_config.payload_variant.lora;
        lc = g_compLora;
        switch (target) {
        case 0: lc.region = (meshtastic_Config_LoRaConfig_RegionCode)value; break;
        case 6: lc.hop_limit = (uint32_t)value; break;
        case 7: lc.tx_power = value; break;
        case 11: lc.channel_num = value; break;
        default:
            lc.use_preset = true;
            lc.modem_preset = (meshtastic_Config_LoRaConfig_ModemPreset)value;
        }
        if (sendAdminToNode(adm)) {
            g_compLora = lc;
            g_compPreset = (int)lc.modem_preset;
            mode = MODE_BLELINK; // watch the node reboot + the link come back
        }
        return;
    }

    switch (target) {
    case 0: config.lora.region = (meshtastic_Config_LoRaConfig_RegionCode)value; break;
    case 5: config.device.role = (meshtastic_Config_DeviceConfig_Role)value; break;
    case 6: config.lora.hop_limit = (uint32_t)value; break;
    case 7: config.lora.tx_power = value; break;
    case 8: config.device.rebroadcast_mode = (meshtastic_Config_DeviceConfig_RebroadcastMode)value; break;
    case 11: config.lora.channel_num = value; break;
    default:
        config.lora.use_preset = true;
        config.lora.modem_preset = (meshtastic_Config_LoRaConfig_ModemPreset)value;
    }
    if (nodeDB)
        nodeDB->saveToDisk(SEGMENT_CONFIG);
    rebootAtMsec = millis() + 1500;
    mode = MODE_REBOOT;
}

void AdvUI::applyPicked(int target, int value)
{
    if (target == 0 || target == 1 || target == 5 || target == 6 || target == 7 || target == 8 || target == 11) {
        applyLoRa(target, value);
        return;
    }

    bool positionCfg = target == 9 || target == 12 || target == 13 || target == 18;
    bool bluetoothCfg = target == 19;
    bool powerCfg = target == 14 || target == 20;
    if (g_radioCompanion) {
        if ((positionCfg && !g_compPositionValid) || (bluetoothCfg && !g_compBluetoothValid) ||
            (powerCfg && !g_compPowerValid) || (!positionCfg && !bluetoothCfg && !powerCfg && !g_compDeviceValid))
            return;
        meshtastic_AdminMessage adm = meshtastic_AdminMessage_init_default;
        adm.which_payload_variant = meshtastic_AdminMessage_set_config_tag;
        bool sent = false;
        if (positionCfg) {
            adm.set_config.which_payload_variant = meshtastic_Config_position_tag;
            auto &pc = adm.set_config.payload_variant.position;
            pc = g_compPosition;
            if (target == 9)
                pc.gps_mode = value ? meshtastic_Config_PositionConfig_GpsMode_ENABLED
                                    : meshtastic_Config_PositionConfig_GpsMode_DISABLED;
            else if (target == 12)
                pc.position_broadcast_secs = value;
            else if (target == 13)
                pc.gps_update_interval = value;
            else
                pc.position_broadcast_smart_enabled = value;
            if (sendAdminToNode(adm)) {
                g_compPosition = pc;
                sent = true;
            }
        } else if (bluetoothCfg) {
            adm.set_config.which_payload_variant = meshtastic_Config_bluetooth_tag;
            auto &bc = adm.set_config.payload_variant.bluetooth;
            bc = g_compBluetooth;
            bc.enabled = value;
            if (sendAdminToNode(adm)) {
                g_compBluetooth = bc;
                sent = true;
            }
        } else if (powerCfg) {
            adm.set_config.which_payload_variant = meshtastic_Config_power_tag;
            auto &pc = adm.set_config.payload_variant.power;
            pc = g_compPower;
            if (target == 14)
                pc.wait_bluetooth_secs = value;
            else
                pc.is_power_saving = value;
            if (sendAdminToNode(adm)) {
                g_compPower = pc;
                sent = true;
            }
        } else {
            adm.set_config.which_payload_variant = meshtastic_Config_device_tag;
            auto &dc = adm.set_config.payload_variant.device;
            dc = g_compDevice;
            if (target == 15)
                dc.buzzer_mode = (meshtastic_Config_DeviceConfig_BuzzerMode)value;
            else
                dc.node_info_broadcast_secs = value;
            if (sendAdminToNode(adm)) {
                g_compDevice = dc;
                sent = true;
            }
        }
        if (sent)
            mode = MODE_BLELINK;
        return;
    }

    if (target == 9)
        config.position.gps_mode = value ? meshtastic_Config_PositionConfig_GpsMode_ENABLED
                                         : meshtastic_Config_PositionConfig_GpsMode_DISABLED;
    else if (target == 12)
        config.position.position_broadcast_secs = value;
    else if (target == 13)
        config.position.gps_update_interval = value;
    else if (target == 18)
        config.position.position_broadcast_smart_enabled = value;
    else if (target == 19)
        config.bluetooth.enabled = value;
    else if (target == 14)
        config.power.wait_bluetooth_secs = value;
    else if (target == 20)
        config.power.is_power_saving = value;
    else if (target == 15)
        config.device.buzzer_mode = (meshtastic_Config_DeviceConfig_BuzzerMode)value;
    else
        config.device.node_info_broadcast_secs = value;
    config.has_position = config.has_position || positionCfg;
    config.has_bluetooth = config.has_bluetooth || bluetoothCfg;
    config.has_power = config.has_power || powerCfg;
    if (nodeDB)
        nodeDB->saveToDisk(SEGMENT_CONFIG);
    rebootAtMsec = millis() + 1500;
    mode = MODE_REBOOT;
}

// Opens the editor/picker for one flat settings item (see the labels table).
void AdvUI::openSetting(int item)
{
    if (item <= 1) { // 0 = long name, 1 = short name
        editTarget = item;
        const char *cur;
        if (g_radioCompanion) { // editing the linked node's names (remote admin)
            meshtastic_NodeInfoLite *lm = g_linkMyNode ? nodeByNum(g_linkMyNode) : nullptr;
            cur = lm ? (item == 1 ? lm->short_name : lm->long_name) : "";
        } else {
            cur = (item == 1) ? owner.short_name : owner.long_name;
        }
        strncpy(nameBuf, cur, sizeof(nameBuf));
        nameBuf[sizeof(nameBuf) - 1] = 0;
        nameLen = strlen(nameBuf);
        nameReturn = MODE_SETTINGS;
        mode = MODE_SETNAME;
    } else if (item == 2) { // Region
        if (g_radioCompanion && !g_compLoraValid)
            return; // config not synced yet: nothing to edit against
        pickTarget = 0;
        pickSel = optIndex(kRegionOpts, kRegionCount, (int)(g_radioCompanion ? g_compLora.region : config.lora.region));
        pickScroll = 0;
        mode = MODE_PICKLIST;
    } else if (item == 3) { // Preset
        if (g_radioCompanion && !g_compLoraValid)
            return;
        pickTarget = 1;
        pickSel =
            optIndex(kPresetOpts, kPresetCount, (int)(g_radioCompanion ? g_compLora.modem_preset : config.lora.modem_preset));
        pickScroll = 0;
        mode = MODE_PICKLIST;
    } else if (item == 4) { // Channel slot
        if (g_radioCompanion && !g_compLoraValid)
            return;
        pickTarget = 11;
        pickSel = optIndex(kSlotOpts, kSlotCount, g_radioCompanion ? g_compLora.channel_num : config.lora.channel_num);
        pickScroll = 0;
        mode = MODE_PICKLIST;
    } else if (item == 5) { // Frequency (MHz)
        if (g_radioCompanion && !g_compLoraValid)
            return;
        editTarget = 2;
        float ovr = g_radioCompanion ? g_compLora.override_frequency : config.lora.override_frequency;
        if (ovr > 0)
            snprintf(nameBuf, sizeof(nameBuf), "%.3f", (double)ovr);
        else
            nameBuf[0] = 0;
        nameLen = strlen(nameBuf);
        nameReturn = MODE_SETTINGS;
        mode = MODE_SETNAME;
    } else if (item == 20 || item == 21) { // Channel name / PSK
        if (g_radioCompanion && !g_compChans[0].has_settings)
            return; // channel not synced yet: nothing to round-trip
        editTarget = item == 20 ? 3 : 5;
        if (item == 20)
            strncpy(nameBuf, g_radioCompanion ? g_compChans[0].settings.name : channels.getByIndex(0).settings.name,
                    sizeof(nameBuf));
        else
            nameBuf[0] = 0;
        nameBuf[sizeof(nameBuf) - 1] = 0;
        nameLen = strlen(nameBuf);
        nameReturn = MODE_SETTINGS;
        mode = MODE_SETNAME;
    } else if (item == 6) { // Role
        if (g_radioCompanion && !g_compDeviceValid)
            return;
        pickTarget = 5;
        pickSel = optIndex(kRoleOpts2, kRoleCount, (int)(g_radioCompanion ? g_compDevice.role : config.device.role));
        pickScroll = 0;
        mode = MODE_PICKLIST;
    } else if (item == 7) { // Hop limit
        if (g_radioCompanion && !g_compLoraValid)
            return;
        pickTarget = 6;
        pickSel = optIndex(kHopOpts, kHopCount, (int)(g_radioCompanion ? g_compLora.hop_limit : config.lora.hop_limit));
        pickScroll = 0;
        mode = MODE_PICKLIST;
    } else if (item == 8) { // TX power
        if (g_radioCompanion && !g_compLoraValid)
            return;
        pickTarget = 7;
        pickSel = optIndex(kPowerOpts, kPowerCount, (int)(g_radioCompanion ? g_compLora.tx_power : config.lora.tx_power));
        pickScroll = 0;
        mode = MODE_PICKLIST;
    } else if (item == 9) { // Rebroadcast mode
        if (g_radioCompanion && !g_compDeviceValid)
            return;
        pickTarget = 8;
        pickSel = optIndex(kRebroadOpts, kRebroadCount,
                           (int)(g_radioCompanion ? g_compDevice.rebroadcast_mode : config.device.rebroadcast_mode));
        pickScroll = 0;
        mode = MODE_PICKLIST;
    } else if (item == 10) { // UTC offset -> city/offset picker
        pickTarget = 2;
        pickSel = optIndex(kUtcOpts, kUtcCount, g_utcOffsetMin);
        pickScroll = 0;
        mode = MODE_PICKLIST;
    } else if (item == 18) { // node-list sort -> mode picker
        pickTarget = 10;
        pickSel = optIndex(kSortOpts, kSortCount, (int)g_nodeSort);
        pickScroll = 0;
        mode = MODE_PICKLIST;
    } else if (item == 34) { // display names: Short / Long / ID
        pickTarget = 18;
        pickSel = optIndex(kNameStyleOpts, kNameStyleCount, (int)g_nameStyle);
        pickScroll = 0;
        mode = MODE_PICKLIST;
    } else if (item == 16) { // manual clock -> HH:MM entry (applied in applyName)
        editTarget = 4;
        nameBuf[0] = 0;
        nameLen = 0;
        nameReturn = MODE_SETTINGS;
        mode = MODE_SETNAME;
    } else if (item == 13) { // Screen auto-off -> timeout picker
        pickTarget = 4;
        pickSel = optIndex(kScreenOpts, kScreenCount, (int)g_screenOffSec);
        pickScroll = 0;
        mode = MODE_PICKLIST;
    } else if (item == 14) { // Radio backend -> onboard/companion picker
        pickTarget = 3;
        pickSel = g_radioCompanion ? 1 : 0;
        pickScroll = 0;
        mode = MODE_PICKLIST;
    } else if (item == 17) { // GPS on/off
        if (g_radioCompanion && !g_compPositionValid)
            return;
        pickTarget = 9;
        pickSel = optIndex(kGpsOpts, kGpsCount,
                           (g_radioCompanion ? g_compPosition.gps_mode : config.position.gps_mode) ==
                                   meshtastic_Config_PositionConfig_GpsMode_ENABLED
                               ? 1
                               : 0);
        pickScroll = 0;
        mode = MODE_PICKLIST;
    } else if (item == 22 || item == 23) {
        meshtastic_Channel ch = g_radioCompanion ? g_compChans[0] : channels.getByIndex(0);
        if (!ch.has_settings)
            return;
        if (item == 22)
            ch.settings.uplink_enabled = !ch.settings.uplink_enabled;
        else
            ch.settings.downlink_enabled = !ch.settings.downlink_enabled;
        if (g_radioCompanion) {
            meshtastic_AdminMessage adm = meshtastic_AdminMessage_init_default;
            adm.which_payload_variant = meshtastic_AdminMessage_set_channel_tag;
            adm.set_channel = ch;
            if (sendAdminToNode(adm))
                g_compChans[0] = ch;
        } else {
            channels.setChannel(ch);
            channels.onConfigChanged();
            if (nodeDB)
                nodeDB->saveToDisk(SEGMENT_CHANNELS);
        }
    } else if (item == 24 || item == 26) {
        if (g_radioCompanion && !g_compPositionValid)
            return;
        pickTarget = item == 24 ? 12 : 13;
        int value = item == 24 ? (g_radioCompanion ? g_compPosition.position_broadcast_secs
                                                   : config.position.position_broadcast_secs)
                               : (g_radioCompanion ? g_compPosition.gps_update_interval
                                                   : config.position.gps_update_interval);
        PickList p = pickListFor(pickTarget);
        pickSel = optIndex(p.opts, p.cnt, value);
        pickScroll = 0;
        mode = MODE_PICKLIST;
    } else if (item == 25) {
        if (g_radioCompanion && !g_compPositionValid)
            return;
        applyPicked(18, !(g_radioCompanion ? g_compPosition.position_broadcast_smart_enabled
                                           : config.position.position_broadcast_smart_enabled));
    } else if (item == 27) {
        if (g_radioCompanion && !g_compBluetoothValid)
            return;
        applyPicked(19, !(g_radioCompanion ? g_compBluetooth.enabled : config.bluetooth.enabled));
    } else if (item == 28) {
        if (g_radioCompanion && !g_compPowerValid)
            return;
        applyPicked(20, !(g_radioCompanion ? g_compPower.is_power_saving : config.power.is_power_saving));
    } else if (item == 29 || item == 30 || item == 31) {
        if ((item == 29 && g_radioCompanion && !g_compPowerValid) ||
            (item != 29 && g_radioCompanion && !g_compDeviceValid))
            return;
        pickTarget = item == 29 ? 14 : item == 30 ? 15 : 16;
        int value;
        if (item == 29)
            value = (int)(g_radioCompanion ? g_compPower.wait_bluetooth_secs : config.power.wait_bluetooth_secs);
        else if (item == 30)
            value = (int)(g_radioCompanion ? g_compDevice.buzzer_mode : config.device.buzzer_mode);
        else
            value = (int)(g_radioCompanion ? g_compDevice.node_info_broadcast_secs : config.device.node_info_broadcast_secs);
        PickList p = pickListFor(pickTarget);
        pickSel = optIndex(p.opts, p.cnt, value);
        pickScroll = 0;
        mode = MODE_PICKLIST;
    } else if (item == 32) {
        if (!rebootArmed) {
            rebootArmed = true; // first Enter arms; second confirms (shown as "ENTER again")
            return;
        }
        rebootArmed = false;
        if (g_radioCompanion) {
            meshtastic_AdminMessage adm = meshtastic_AdminMessage_init_default;
            adm.which_payload_variant = meshtastic_AdminMessage_reboot_seconds_tag;
            adm.reboot_seconds = 1;
            if (sendAdminToNode(adm))
                mode = MODE_BLELINK;
        } else {
            rebootAtMsec = millis() + 500;
            mode = MODE_REBOOT;
        }
    } else if (item == 33) {
        modSel = modScroll = 0;
        modDirty = false;
        mode = MODE_MODPAGE;
    } else if (item == 11 || item == 12) { // WiFi / MQTT sub-page
        netPage = item == 11 ? 0 : 1;
        netSel = 0;
        netScroll = 0;
        netDirty = false;
        mode = MODE_NETPAGE;
    } else if (item == 19) { // Sound: per-SFX on/off
        sndSel = 0;
        sndScroll = 0;
        mode = MODE_SNDPAGE;
    }
}

void AdvUI::handleKey(char ch)
{
    // Coalesce every playSfx in this press into one winner (see g_sfxKeyBatch).
    struct KeySfxGuard {
        KeySfxGuard() { beginKeySfxBatch(); }
        ~KeySfxGuard() { endKeySfxBatch(); }
    } keySfxGuard;

    unsigned char c = (unsigned char)ch;
    bool esc = c == 0x1b;   // ESC
    bool bksp = c == 0x08;  // BSP
    bool enter = c == 0x0d; // SELECT
    bool up = c == 0xb5;    // UP
    bool down = c == 0xb6;  // DOWN
    bool left = c == 0xb4;  // LEFT  -> favourite
    bool right = c == 0xb7; // RIGHT -> unfavourite
    bool tab = c == 0x09;   // TAB   -> emoji picker
    bool printable = c >= 0x20 && c < 0x7f;

    // Provisional key-class cue; a later louder call in this handler replaces it
    // (SEND beats CONFIRM, NAV beats KEY). Only one tone starts, at flush.
    // On the Sound page itself stay quiet — Enter's toggle preview is the only cue.
    // Volume nudges play their own preview inside nudgeSfxVol.
    // Chats-home blank is silent (like locking a phone) — skip the cancel beep.
    bool chatsBlank = esc && mode == MODE_CHATS && !confirmDel;
    if (mode != MODE_SNDPAGE && c != AdvKeyboard::kVolUp && c != AdvKeyboard::kVolDown && !chatsBlank) {
        if (c == AdvKeyboard::kLongEsc)
            playSfx(SFX_CONFIRM); // opens Settings
        else if (c == AdvKeyboard::kLang || c == AdvKeyboard::kNodeInfo)
            playSfx(SFX_NAV);
        else if (enter)
            playSfx(SFX_CONFIRM);
        else if (esc)
            playSfx(SFX_CANCEL);
        else if (up || down || left || right || tab)
            playSfx(SFX_NAV);
        else
            playSfx(SFX_KEY); // printable, backspace, anything else
    }

    if (c == AdvKeyboard::kLongEsc) { // long-press ESC opens settings from anywhere
        setSel = 0;
        setScroll = 0;
        setSection = -1;
        mode = MODE_SETTINGS;
        return;
    }

    // Chats home: short ESC blanks the screen (any key wakes). Long-press still
    // opens Settings; during delete-confirm Esc stays "no" (handled below).
    if (chatsBlank) {
        screenSleep();
        return;
    }

    // Chats list: Ctrl+, / Ctrl+. (also with Shift as < >) nudge master volume.
    if ((c == AdvKeyboard::kVolUp || c == AdvKeyboard::kVolDown) && mode == MODE_CHATS) {
        nudgeSfxVol(c == AdvKeyboard::kVolUp ? 1 : -1);
        return;
    }

    if (c == AdvKeyboard::kLang) { // Fn+L: cycle EN/RU/PY/SP input modes
        cycleInputMode();
        pendingLat = 0;
        imeReset();
        g_msgsDirty = true; // the layout choice is persisted with the message file
        return;
    }

    if (mode == MODE_SETNAME) {
        unsigned maxLen = editMax(editTarget);
        if (maxLen > sizeof(nameBuf) - 1) // never write past the shared editor buffer
            maxLen = sizeof(nameBuf) - 1;
        bool numeric = (editTarget == 2 || editTarget == 4); // frequency: digits + '.'; clock: digits + ':'
        if (esc) {
            imeReset();
            pendingLat = 0;
            mode = nameReturn;
        } else if (enter) {
            if (inputIsZh() && imeHasRaw())
                imeCommit(nameBuf, nameLen, sizeof(nameBuf), maxLen);
            // Blank channel name/PSK select their respective defaults.
            bool rebooting = (nameLen || editTarget == 3 || editTarget == 5) && applyName();
            imeReset();
            pendingLat = 0;
            if (!rebooting)
                mode = nameReturn;
        } else if (bksp) {
            pendingLat = 0;
            if (inputIsZh() && imeBackspace()) {
                // remove latin preedit first; committed UTF-8 text stays untouched
            } else if (nameLen) {
                while (nameLen > 0 && ((unsigned char)nameBuf[nameLen - 1] & 0xC0) == 0x80)
                    nameBuf[--nameLen] = 0; // whole UTF-8 char (Cyrillic is 2 bytes)
                if (nameLen)
                    nameBuf[--nameLen] = 0;
            }
        } else if (inputIsRu() && !numeric && editTarget < 20 && editTarget != 5 && printable &&
                   nameLen + 2 < sizeof(nameBuf)) {
            translitFeed(nameBuf, nameLen, sizeof(nameBuf), c, pendingLat); // WiFi/MQTT fields stay Latin
        } else if (inputIsZh() && !numeric && editTarget < 20 && editTarget != 5 && printable) {
            if (imeCanFeed((char)c)) {
                imeFeed((char)c);
            } else if ((c == '[' || c == ']') && imeHasRaw() && g_imeCandCount) {
                imePage(c == ']' ? +1 : -1);
            } else if (c >= '1' && c <= '0' + kImePageSize && imeHasRaw()) {
                imePickDigit((uint8_t)(c - '1'), nameBuf, nameLen, sizeof(nameBuf), maxLen);
            } else if (c == ' ') {
                if (!imeCommit(nameBuf, nameLen, sizeof(nameBuf), maxLen) && nameLen < maxLen) {
                    nameBuf[nameLen++] = ' ';
                    nameBuf[nameLen] = 0;
                }
            } else if (!numeric) {
                if (imeHasRaw())
                    imeCommit(nameBuf, nameLen, sizeof(nameBuf), maxLen);
                if (nameLen < maxLen) {
                    nameBuf[nameLen++] = c;
                    nameBuf[nameLen] = 0;
                }
            }
        } else if (printable && nameLen < maxLen &&
                   (!numeric || (c >= '0' && c <= '9') || c == (editTarget == 4 ? ':' : '.'))) {
            nameBuf[nameLen++] = c;
            nameBuf[nameLen] = 0;
        }
        return;
    }

    if (mode == MODE_BTPIN) {
        if (esc)
            mode = btPinReturn; // pairing keeps going in the background
        return;
    }

    if (mode == MODE_SETTINGS) {
        int listCount = kTopCount;
        const uint8_t *items = setSection < 0 ? nullptr : secItems(setSection, listCount);
        if (esc) {
            rebootArmed = false;
            if (setSection >= 0) { // back to the top level, cursor on the section's row
                static const uint8_t topForSection[] = {0, 1, 2, 3, 6, 7, 8};
                setSel = topForSection[setSection < 7 ? setSection : 6];
                setSection = -1;
                setScroll = 0;
            } else {
                mode = MODE_NODES;
            }
        } else if (up) {
            rebootArmed = false;
            if (setSel > 0)
                setSel--;
        } else if (down) {
            rebootArmed = false;
            if (setSel < listCount - 1)
                setSel++;
        } else if (enter) {
            if (setSection < 0) {
                switch (setSel) {
                case 0:
                case 1:
                case 2:
                case 3:
                    setSection = setSel;
                    setSel = 0;
                    setScroll = 0;
                    break;
                case 6:
                case 7:
                case 8:
                    setSection = setSel - 2;
                    setSel = 0;
                    setScroll = 0;
                    break;
                case 4: openSetting(11); break;
                case 5: openSetting(12); break;
                case 9: openSetting(33); break;
                case 10: openSetting(14); break;
                case 11: openSetting(19); break;
                }
            } else {
                openSetting(items[setSel]);
            }
        }
        return;
    }

    if (mode == MODE_NETPAGE) {
        int cnt = netFieldCount(netPage);
        if (esc) {
            if (netDirty && nodeDB) { // apply on the way out (WiFi needs a reboot)
                config.has_network = true; // ensure the optional submessages serialise
                moduleConfig.has_mqtt = true;
                nodeDB->saveToDisk(SEGMENT_CONFIG | SEGMENT_MODULECONFIG);
                rebootAtMsec = millis() + 1500;
                mode = MODE_REBOOT;
            } else {
                mode = MODE_SETTINGS;
            }
        } else if (up) {
            if (netSel > 0)
                netSel--;
        } else if (down) {
            if (netSel < cnt - 1)
                netSel++;
        } else if (enter) {
            if (netFields(netPage)[netSel].isBool) {
                netSetBool(netPage, netSel, !netGetBool(netPage, netSel));
                netDirty = true;
            } else { // text field -> reuse the name editor
                editTarget = 20 + netPage * 10 + netSel;
                strncpy(nameBuf, netGetText(netPage, netSel), sizeof(nameBuf));
                nameBuf[sizeof(nameBuf) - 1] = 0;
                nameLen = strlen(nameBuf);
                nameReturn = MODE_NETPAGE;
                mode = MODE_SETNAME;
            }
        }
        return;
    }

    if (mode == MODE_SNDPAGE) {
        if (esc) {
            playSfx(SFX_CANCEL);
            mode = MODE_SETTINGS;
        } else if (up) {
            if (sndSel > 0)
                sndSel--;
        } else if (down) {
            if (sndSel < kSfxCount - 1)
                sndSel++;
        } else if (enter) {
            uint16_t bit = (uint16_t)(1u << sndSel);
            bool on = !(g_sfxMask & bit);
            if (on)
                g_sfxMask |= bit;
            else
                g_sfxMask &= (uint16_t)~bit;
            saveUiCfg();
            // Preview the tone when enabling (force so a just-enabled bit always plays).
            if (on)
                playSfx((Sfx)sndSel, true);
        }
        return;
    }

    if (mode == MODE_MODPAGE) {
        if (esc) {
            if (modDirty) {
                if (nodeDB)
                    nodeDB->saveToDisk(SEGMENT_MODULECONFIG);
                rebootAtMsec = millis() + 1500;
                mode = MODE_REBOOT;
            } else
                mode = MODE_SETTINGS;
        } else if (up) {
            if (modSel > 0)
                modSel--;
        } else if (down) {
            if (modSel < kModCount - 1)
                modSel++;
        } else if (enter) {
            bool changed = true;
            switch (kModFields[modSel]) {
            case 0:
#if !MESHTASTIC_EXCLUDE_NEIGHBORINFO
                moduleConfig.has_neighbor_info = true;
                moduleConfig.neighbor_info.enabled = !moduleConfig.neighbor_info.enabled;
#else
                changed = false;
#endif
                break;
            case 1:
#if !MESHTASTIC_EXCLUDE_NEIGHBORINFO
                moduleConfig.has_neighbor_info = true;
                moduleConfig.neighbor_info.transmit_over_lora = !moduleConfig.neighbor_info.transmit_over_lora;
#else
                changed = false;
#endif
                break;
            case 2:
#if !MESHTASTIC_EXCLUDE_EXTERNALNOTIFICATION
                moduleConfig.has_external_notification = true;
                moduleConfig.external_notification.enabled = !moduleConfig.external_notification.enabled;
#else
                changed = false;
#endif
                break;
            case 3:
#if !MESHTASTIC_EXCLUDE_EXTERNALNOTIFICATION
                moduleConfig.has_external_notification = true;
                moduleConfig.external_notification.alert_message = !moduleConfig.external_notification.alert_message;
#else
                changed = false;
#endif
                break;
            case 4:
                moduleConfig.has_telemetry = true;
                moduleConfig.telemetry.environment_measurement_enabled =
                    !moduleConfig.telemetry.environment_measurement_enabled;
                break;
            default: {
                static const uint32_t values[] = {0, 300, 900, 1800, 3600};
                int i = 0;
                while (i < (int)(sizeof(values) / sizeof(values[0])) - 1 &&
                       values[i] != moduleConfig.telemetry.device_update_interval)
                    i++;
                moduleConfig.has_telemetry = true;
                moduleConfig.telemetry.device_update_interval =
                    values[(i + 1) % (sizeof(values) / sizeof(values[0]))];
                break;
            }
            }
            modDirty = modDirty || changed;
        }
        return;
    }

    if (mode == MODE_BLESCAN) {
        if (esc) {
            bleScanStop();
            setSel = 0;
            mode = MODE_SETTINGS; // back out (e.g. to flip the radio back to onboard)
        } else if (up) {
            if (bleSel > 0)
                bleSel--;
        } else if (down) {
            if (bleSel < g_scanCount - 1)
                bleSel++;
        } else if (enter) {
            if (bleSel < g_scanCount) { // remember the node and connect to it
                snprintf(g_peerAddr, sizeof(g_peerAddr), "%s", g_scanHits[bleSel].addr);
                snprintf(g_peerName, sizeof(g_peerName), "%s",
                         g_scanHits[bleSel].name[0] ? g_scanHits[bleSel].name : g_scanHits[bleSel].addr);
                g_peerType = g_scanHits[bleSel].type;
                saveRadioCfg();
                bleAttemptMark();
                bleAttemptArmed = true;
                bleConnectAsync(g_peerAddr, g_peerType);
                mode = MODE_BLELINK;
            }
        } else if (c == 'r' || c == 'R') {
            bleScanStart();
        }
        return;
    }

    if (mode == MODE_BLEPIN) {
        if (esc) {
            bleCancelPin();
            mode = MODE_BLELINK;
        } else if (enter) {
            if (pinLen) {
                bleSubmitPin((uint32_t)strtoul(pinBuf, nullptr, 10));
                mode = MODE_BLELINK;
            }
        } else if (bksp) {
            if (pinLen)
                pinBuf[--pinLen] = 0;
        } else if (c >= '0' && c <= '9' && pinLen < 6) {
            pinBuf[pinLen++] = c;
            pinBuf[pinLen] = 0;
        }
        return;
    }

    if (mode == MODE_BLELINK) {
        if (esc) { // just a status page now: leave it, the link stays up
            sel = 0;
            scrollTop = 0;
            mode = MODE_CHATS;
        } else if (c == 'r' || c == 'R') {
            if (g_linkState != BLE_CONNECTING && g_linkState != BLE_PAIRING) {
                bleAttemptMark();
                bleAttemptArmed = true;
                bleConnectAsync(g_peerAddr, g_peerType);
            }
        } else if (c == 'f' || c == 'F') { // forget the node -> back to the scan
            bleDisconnect();
            g_peerAddr[0] = 0;
            g_peerName[0] = 0;
            g_peerType = 0;
            saveRadioCfg();
            bleSel = 0;
            mode = MODE_BLESCAN;
            bleScanStart();
        }
        return;
    }

    if (mode == MODE_PICKLIST) {
        int cnt = pickListFor(pickTarget).cnt;
        if (esc) {
            mode = MODE_SETTINGS;
        } else if (up) {
            if (pickSel > 0)
                pickSel--;
        } else if (down) {
            if (pickSel < cnt - 1)
                pickSel++;
        } else if (enter) {
            if (pickTarget == 10) { // node-list sort: applied live, own tiny file
                g_nodeSort = (uint8_t)kSortOpts[pickSel].value;
                saveUiCfg();
                mode = MODE_SETTINGS;
            } else if (pickTarget == 18) { // Device → Names
                g_nameStyle = (uint8_t)kNameStyleOpts[pickSel].value;
                saveUiCfg();
                mode = MODE_SETTINGS;
            } else if (pickTarget == 4) { // screen auto-off: applied live, persisted with msgs
                g_screenOffSec = kScreenOpts[pickSel].value;
                g_msgsDirty = true;
                mode = MODE_SETTINGS;
            } else if (pickTarget == 2) { // UTC offset: applied live, persisted with msgs
                g_utcOffsetMin = kUtcOpts[pickSel].value;
                g_msgsDirty = true;
                mode = MODE_SETTINGS;
            } else if (pickTarget == 3) { // radio backend: persist + reboot into the new role
                bool comp = kRadioOpts[pickSel].value == 1;
                if (comp != g_radioCompanion) {
                    g_radioCompanion = comp;
                    saveRadioCfg();
                    rebootAtMsec = millis() + 1500;
                    mode = MODE_REBOOT;
                } else if (comp) { // already companion: open the link status (F there re-scans)
                    if (g_peerAddr[0]) {
                        mode = MODE_BLELINK;
                    } else {
                        bleSel = 0;
                        mode = MODE_BLESCAN;
                        bleScanStart();
                    }
                } else {
                    mode = MODE_SETTINGS;
                }
            } else {
                applyPicked(pickTarget, pickListFor(pickTarget).opts[pickSel].value);
            }
        }
        return;
    }

    if (mode == MODE_REBOOT)
        return; // rebooting shortly; ignore input

    if (mode == MODE_NODEMENU) {
        if (esc) {
            mode = menuReturn;
            return;
        }
        if (up) {
            if (actSel > 0)
                actSel--;
            return;
        }
        if (down) {
            if (actSel < NA_COUNT - 1)
                actSel++;
            return;
        }
        if (enter) {
            runNodeAction(actSel);
            return;
        }
        return;
    }

    if (mode == MODE_NODEINFO) {
        if (esc) {
            g_actState = ACT_IDLE;
            mode = MODE_NODEMENU;
            return;
        }
        if (up) {
            if (infoScroll > 0)
                infoScroll--;
            return;
        }
        if (down) {
            const int maxRows = (124 - 15) / 15;
            if (infoNumRows > maxRows && infoScroll < infoNumRows - maxRows)
                infoScroll++;
            return;
        }
        if (c == 'r' || c == 'R') {
            requestNodeInfo(selectedNum); // re-ask the mesh; page stays open
            return;
        }
        if (enter) {
            // Jump into the conversation with this node.
            chatScroll = 0;
            chatAnchorMsgIdx = firstUnreadIdx();
            reactSel = -1;
            reactStrip = false;
            pendingReplyId = 0;
            histDepth = 0;
            histCount = 0;
            histSeam = true;
            histAvail = -1;
            chatAtTop = false;
            viewAnchorId = 0;
            lastDrawScroll = 0;
            mode = MODE_NODE;
            return;
        }
        return;
    }

    if (mode == MODE_ACTRESULT) {
        if (esc) {
            g_actState = ACT_IDLE;
            mode = MODE_NODEMENU;
            return;
        }
        if ((c == 'r' || c == 'R') && g_actState != ACT_WAIT && actKind >= NA_TELEM) {
            runNodeAction(actKind);
            return;
        }
        return;
    }

    if (mode == MODE_NEIGHBORS) {
        if (esc) {
            if (g_nbrState == NBR_WAIT)
                g_nbrState = NBR_IDLE;
            mode = MODE_NODEMENU;
            return;
        }
        if ((c == 'r' || c == 'R') && g_nbrState != NBR_WAIT) {
            startNeighborReq(g_nbrTarget ? g_nbrTarget : selectedNum);
            return;
        }
        if (up && g_nbrState == NBR_DONE) {
            if (nbrScroll > 0)
                nbrScroll--;
            return;
        }
        if (down && g_nbrState == NBR_DONE) {
            nbrScroll++;
            return;
        }
        return;
    }

    if (mode == MODE_TRACE) {
        if (esc) {
            if (g_traceState == TRACE_WAIT)
                g_traceState = TRACE_IDLE; // abandon in-flight wait
            mode = MODE_NODEMENU;
            return;
        }
        if ((c == 'r' || c == 'R') && g_traceState != TRACE_WAIT) {
            startTrace(g_traceTarget ? g_traceTarget : selectedNum);
            return;
        }
        if (up && g_traceState != TRACE_WAIT) {
            if (traceScroll > 0)
                traceScroll--;
            return;
        }
        if (down && g_traceState != TRACE_WAIT) {
            traceScroll++; // drawTrace clamps
            return;
        }
        return;
    }

    if (mode == MODE_NODE && reactStrip) { // quick-reaction strip is open
        if (esc) {
            reactStrip = false;
        } else if (left) {
            if (reactPick > 0)
                reactPick--;
        } else if (right) {
            if (reactPick < 5)
                reactPick++;
        } else if (enter) {
            int idx = matchedFromNewest(reactSel);
            if (idx >= 0)
                sendReaction(idx, kQuickReacts[reactPick]);
            reactStrip = false;
            reactSel = -1;
        }
        return;
    }

    if (mode == MODE_NODE && reactSel >= 0) { // picking which message to react to
        if (esc) {
            reactSel = -1;
        } else if (up) {
            if (matchedFromNewest(reactSel + 1) >= 0)
                reactSel++; // older
        } else if (down) {
            if (reactSel > 0)
                reactSel--;
            else
                reactSel = -1; // stepping past the newest exits react mode
        } else if (enter) {
            int smi = matchedFromNewest(reactSel);
            if (smi >= 0 && g_msgs[smi].id != 0) { // old history has no id to reference
                if (pickReply) { // LEFT flow: compose a quoted reply to this message
                    pendingReplyId = g_msgs[smi].id;
                    utf8Copy(replyPrev, g_msgs[smi].text, (int)sizeof(replyPrev) - 1);
                    reactSel = -1;
                    msgBuf[0] = 0;
                    msgLen = 0;
                    pendingLat = 0;
                    imeReset();
                    chatScroll = 0;
                    mode = MODE_COMPOSE;
                } else { // RIGHT flow: quick-reaction strip
                    reactStrip = true;
                    reactPick = 0;
                }
            }
        }
        return;
    }

    if (mode == MODE_NODE) {
        if (esc || bksp) {
            histExit(); // one press leaves the chat from anywhere, history included
            if (g_msgsDirty) { // flush read-state now — a reset right after would lose it
                saveMsgs();
                g_msgsDirty = false;
                g_lastSaveMs = millis();
            }
            mode = nodeReturn;
        } else if (up) {
            // A held arrow drains several key events between two frames, but the
            // edge conditions describe the LAST DRAWN frame — consuming chatAtTop
            // limits window slides to one per rendered frame; the view anchor then
            // keeps the content still, so a slide reads as one more line of scroll.
            if (chatAtTop) { // window top: slide the window deeper into the archive
                chatAtTop = false;
                if (histAvail < 0) // lazy: counted only when someone actually scrolls up here
                    histAvail = histCountFor(selectedChannel >= 0, (uint8_t)(selectedChannel >= 0 ? selectedChannel : 0),
                                             selectedNum);
                if (histDepth < histAvail) {
                    int want = histDepth + kHistSlide;
                    histStage(want > histAvail ? histAvail : want);
                    chatScroll = lastDrawScroll + 1; // the keypress itself still moves a line
                } // else: the very top of everything we have
            } else
                chatScroll++; // older; drawNode clamps to the top of the thread
        } else if (down) {
            if (histDepth > 0 && !histSeam && chatScroll == 0) { // window bottom, gap below
                histStage(histDepth - kHistSlide); // slide back toward the seam
                chatScroll = lastDrawScroll - 1;   // and keep moving one line newer
            } else if (chatScroll > 0)
                chatScroll--; // back toward the newest
        } else if (histDepth > 0 && !(histSeam && chatScroll == 0)) {
            histExit(); // deep in history: an action key returns to the live view first
        } else if (right || left) { // pick a message: RIGHT = react, LEFT = reply
            if (matchedFromNewest(0) >= 0) {
                reactSel = 0;
                pickReply = left;
            }
        } else if (enter && selectedChannel < 0) { // resend the newest failed DM in place
            uint32_t me = myNodeNum();
            for (int i = g_msgCount - 1; i >= 0; i--) {
                int idx = i;
                Msg &m = g_msgs[idx];
                if (m.from == me && m.to == selectedNum && m.status == MSG_FAILED) {
                    uint32_t id = sendTextPacket(selectedNum, m.text);
                    if (id) {
                        m.id = id; // the new ACK will find it by this id
                        m.status = MSG_SENDING;
                        m.err = 0;
                        m.rxTime = getTime(false);
                        g_msgsDirty = true;
                        playSfx(SFX_SEND);
                    }
                    break;
                }
            }
        } else if (tab) {
            msgLen = 0; // start a fresh reply built from the picked emoji
            msgBuf[0] = 0;
            imeReset();
            chatScroll = 0;
            emojiReturn = MODE_NODE;
            emojiSel = 0;
            mode = MODE_EMOJI;
        } else if (printable) {
            chatScroll = 0; // jump to the bottom to compose in context
            msgBuf[0] = 0;  // start composing a reply to this node
            msgLen = 0;
            pendingLat = 0;
            imeReset();
            if (inputIsRu())
                translitFeed(msgBuf, msgLen, sizeof(msgBuf), c, pendingLat);
            else if (inputIsZh()) {
                if (imeCanFeed((char)c))
                    imeFeed((char)c);
                else {
                    msgBuf[msgLen++] = c;
                    msgBuf[msgLen] = 0;
                }
            }
            else {
                msgBuf[msgLen++] = c;
                msgBuf[msgLen] = 0;
            }
            mode = MODE_COMPOSE;
        }
        return;
    }

    if (mode == MODE_EMOJI) {
        if (esc) {
            mode = emojiReturn;
        } else if (left) {
            if (emojiSel > 0)
                emojiSel--;
        } else if (right) {
            if (emojiSel < kEmojiCount - 1)
                emojiSel++;
        } else if (up) {
            if (emojiSel >= 6)
                emojiSel -= 6;
        } else if (down) {
            if (emojiSel + 6 < kEmojiCount)
                emojiSel += 6;
        } else if (enter) {
            const char *lab = kEmojiPalette[emojiSel];
            size_t ll = strlen(lab);
            if (msgLen + ll < sizeof(msgBuf) - 1) {
                strcpy(msgBuf + msgLen, lab);
                msgLen += ll;
            }
            mode = MODE_COMPOSE; // continue composing with the emoji inserted
        }
        return;
    }

    if (mode == MODE_COMPOSE) {
        if (inputIsZh() && imeHasRaw()) {
            if (printable && c == '[' && g_imeCandCount) {
                imePage(-1);
                return;
            }
            if (printable && c == ']' && g_imeCandCount) {
                imePage(+1);
                return;
            }
            if (printable && c >= '1' && c <= '0' + kImePageSize) {
                imePickDigit((uint8_t)(c - '1'), msgBuf, msgLen, sizeof(msgBuf));
                return;
            }
        }
        if (esc) {
            pendingReplyId = 0; // cancelling compose drops the quote too
            pendingLat = 0;
            imeReset();
            mode = MODE_NODE;
        } else if (tab) {
            emojiReturn = MODE_COMPOSE; // add an emoji into the current message
            emojiSel = 0;
            mode = MODE_EMOJI;
        } else if (enter) {
            if (inputIsZh() && imeHasRaw()) {
                imeCommit(msgBuf, msgLen, sizeof(msgBuf));
                return;
            }
            if (msgLen) {
                if (selectedChannel >= 0)
                    sendChannel(selectedChannel, msgBuf, pendingReplyId);
                else
                    sendMessage(selectedNum, msgBuf, pendingReplyId);
                playSfx(SFX_SEND);
            }
            pendingReplyId = 0;
            msgLen = 0;
            msgBuf[0] = 0;
            pendingLat = 0;
            imeReset();
            chatScroll = 0; // show the just-sent message at the bottom
            mode = MODE_NODE;
        } else if (bksp) {
            pendingLat = 0;
            if (!(inputIsZh() && imeBackspace())) {
                while (msgLen > 0 && ((unsigned char)msgBuf[msgLen - 1] & 0xC0) == 0x80)
                    msgBuf[--msgLen] = 0; // drop UTF-8 continuation bytes, then the lead byte
                if (msgLen)
                    msgBuf[--msgLen] = 0;
            }
        } else if (inputIsRu() && printable && msgLen + 2 < sizeof(msgBuf)) {
            translitFeed(msgBuf, msgLen, sizeof(msgBuf), c, pendingLat);
        } else if (inputIsZh() && printable) {
            if (imeCanFeed((char)c)) {
                imeFeed((char)c);
            } else if (c == ' ') {
                if (!imeCommit(msgBuf, msgLen, sizeof(msgBuf)) && msgLen < sizeof(msgBuf) - 1) {
                    msgBuf[msgLen++] = ' ';
                    msgBuf[msgLen] = 0;
                }
            } else if (c >= '1' && c <= '0' + kImePageSize && imeHasRaw()) {
                imePickDigit((uint8_t)(c - '1'), msgBuf, msgLen, sizeof(msgBuf));
            } else if ((c == '[' || c == ']') && imeHasRaw() && g_imeCandCount) {
                imePage(c == ']' ? +1 : -1);
            } else {
                if (imeHasRaw())
                    imeCommit(msgBuf, msgLen, sizeof(msgBuf));
                if (msgLen < sizeof(msgBuf) - 1) {
                    msgBuf[msgLen++] = c;
                    msgBuf[msgLen] = 0;
                }
            }
        } else if (printable && msgLen < sizeof(msgBuf) - 1) {
            msgBuf[msgLen++] = c;
            msgBuf[msgLen] = 0;
        }
        return;
    }

    // Home: recent conversations. Typing opens node search; Tab switches to all nodes.
    if (mode == MODE_CHATS) {
        buildConversations();
        if (bksp) { // Del arms the delete confirmation
            if (sel < convCount)
                confirmDel = true;
            return;
        }
        if (confirmDel) { // pending delete: Enter confirms, any other key cancels
            if (enter && sel < convCount) {
                deleteConversation(conv[sel]);
                buildConversations();
                if (sel >= convCount)
                    sel = convCount ? convCount - 1 : 0;
                playSfx(SFX_ERROR);
            }
            confirmDel = false;
            return;
        }
        if (up) {
            if (sel > 0)
                sel--;
            return;
        }
        if (down) {
            if (sel < convCount - 1)
                sel++;
            return;
        }
        if (enter) {
            openConv(sel);
            return;
        }
        if (left || right) { // favourite the conversation's channel / peer node
            if (sel < convCount) {
                Conv &c = conv[sel];
                if (c.isChan) {
                    if (left)
                        g_favChannels |= (1u << c.ch);
                    else
                        g_favChannels &= ~(1u << c.ch);
                    g_msgsDirty = true;
                } else if (nodeDB && !g_radioCompanion) {
                    nodeDB->set_favorite(left, c.node);
                }
            }
            return;
        }
        if (tab) {
            mode = MODE_NODES;
            sel = 0;
            scrollTop = 0;
            return;
        }
        if (!printable)
            return;
        mode = MODE_PICKER; // a printable char: search all nodes
        queryLen = 0;
        query[0] = 0;
        sel = 0;
        scrollTop = 0;
        // fall through to MODE_PICKER handling
    }

    // Home node list: navigable directly (cursor + scroll); typing opens the filter.
    if (mode == MODE_NODES) {
        rebuildFiltered();
        int total = chanCount + filteredCount;
        if (esc || tab) { // back to the chats home
            mode = MODE_CHATS;
            sel = 0;
            scrollTop = 0;
            return;
        }
        if (bksp) { // Del cycles All → Online → LoRa → MQTT → Favourites → Unread
            cycleNodeFilter();
            sel = 0;
            scrollTop = 0;
            playSfx(SFX_NAV);
            return;
        }
        if (up) {
            if (sel > 0)
                sel--;
            return;
        }
        if (down) {
            if (sel < total - 1)
                sel++;
            return;
        }
        if (c == AdvKeyboard::kNodeInfo) {
            if (sel < total)
                openNodeMenu(sel);
            return;
        }
        if (enter) {
            if (sel < total)
                openEntry(sel); // channel or node
            return;
        }
        if (left || right) { // favourite / unfavourite the selected entry (channel or node)
            if (sel < total)
                favEntry(sel, left);
            return;
        }
        if (!printable)
            return; // short ESC / anything else: nothing at the root
        // a printable char: switch to the filter picker and let it consume the char below
        mode = MODE_PICKER;
        queryLen = 0;
        query[0] = 0;
        sel = 0;
        scrollTop = 0;
        // fall through to MODE_PICKER handling
    }

    // MODE_PICKER
    if (esc) {
        mode = MODE_CHATS;
        queryLen = 0;
        query[0] = 0;
        sel = 0;
        scrollTop = 0;
        return;
    }

    rebuildFiltered();
    int total = chanCount + filteredCount;

    if (up) {
        if (sel > 0)
            sel--;
        return;
    }
    if (down) {
        if (sel < total - 1)
            sel++;
        return;
    }
    if (c == AdvKeyboard::kNodeInfo) {
        if (sel < total)
            openNodeMenu(sel);
        return;
    }
    if (enter) {
        if (sel < total)
            openEntry(sel); // channel or node
        return;
    }
    if (left || right) { // favourite / unfavourite the selected entry
        if (sel < total)
            favEntry(sel, left);
        return;
    }
    if (bksp) {
        if (queryLen) {
            query[--queryLen] = 0;
        } else {
            // Empty search bar: Del cycles the same node filter as MODE_NODES.
            cycleNodeFilter();
            playSfx(SFX_NAV);
        }
        sel = 0;
        scrollTop = 0;
        return;
    }
    if (printable && queryLen < sizeof(query) - 1) {
        query[queryLen++] = c;
        query[queryLen] = 0;
        sel = 0;
        scrollTop = 0;
    }
}

int32_t AdvUI::runOnce()
{
    if (!inited) {
        initHardware();
        inited = true;
    }

    flushUiCfgSave(); // deferred volume (etc.) prefs — never block a key beep

    { // Heap watchdog: log ONLY on a fresh all-time low (>=1 KB below the last), so a
      // stable device stays silent — no periodic spam, nothing to grow an SD log. A
      // leak shows as a stepping descent; steady operation prints nothing after warmup.
        static uint32_t loggedMin = 0xFFFFFFFF;
        uint32_t mn = ESP.getMinFreeHeap();
        if (mn + 1024 < loggedMin) {
            loggedMin = mn;
            LOG_WARN("advui: heap new low free=%u min=%u largest=%u", (unsigned)ESP.getFreeHeap(), (unsigned)mn,
                     (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
        }
    }

    { // Sample the honest (off-charge) battery % every 30 s and persist it when it
      // moves, so the header can show a real figure while USB hides the true charge.
        static uint32_t lastBattMs = 0;
        if (powerStatus && powerStatus->getHasBattery() && !batteryCharging() &&
            (!lastBattMs || millis() - lastBattMs > 30000)) {
            lastBattMs = millis();
            int p = powerStatus->getBatteryChargePercent();
            if (p >= 0 && p <= 100 && p != g_battRest) {
                g_battRest = p;
                saveUiCfg();
            }
        }
    }

    { // Remember the last honestly-known day (manual-clock date base), once a minute.
        static uint32_t lastEpochNoteMs = 0;
        if (millis() - lastEpochNoteMs > 60 * 1000UL) {
            lastEpochNoteMs = millis();
            epochNote();
        }
    }

    { // The clock just synced (phone, NTP, mesh or the Clock setting): messages that
      // arrived clockless this boot carry uptime stamps — rewrite them to real time,
      // real = now - (uptime_now - uptime_then). One-shot per boot.
        static bool clockSeen = false;
        uint32_t now = getTime(false);
        if (!clockSeen && now >= kValidEpoch) {
            clockSeen = true;
            uint32_t up = millis() / 1000;
            int fixed = 0;
            for (int i = 0; i < g_msgCount; i++) {
                uint32_t rt = g_msgs[i].rxTime;
                if (rt && rt < kValidEpoch) {
                    g_msgs[i].rxTime = now - (up > rt ? up - rt : 0);
                    g_msgsDirty = true;
                    uiDirty = true;
                    fixed++;
                }
            }
            LOG_INFO("advui: clock synced at uptime %us, backfilled %d stamps", (unsigned)up, fixed);
        }
    }

#ifdef ADVUI_SCREENSHOT
    // Remote debug driving over serial (dev builds only): 'S' = demo dump,
    // 'L' = live screenshot, 'K'+byte = inject a key ('^'=ESC '~'=ENTER
    // 'U'/'D'/'<'/'>'=arrows '!'=long-ESC, anything else = the char itself).
    static bool shotPendingKey = false;
    while (Serial.available()) {
        int sc = Serial.read();
        if (!screenOn)
            screenWake(); // remote session must survive the screen auto-off: the
                          // render (and so the 'L' dump) is gated on a lit screen
        if (shotPendingKey) {
            shotPendingKey = false;
            unsigned char k = (unsigned char)sc;
            if (sc == '^')
                k = 0x1b;
            else if (sc == '~')
                k = 0x0d;
            else if (sc == 'U')
                k = 0xb5;
            else if (sc == 'D')
                k = 0xb6;
            else if (sc == '<')
                k = 0xb4;
            else if (sc == '>')
                k = 0xb7;
            else if (sc == '!')
                k = AdvKeyboard::kLongEsc;
            handleKey((char)k);
            lastActivityMs = millis(); // remote keys hold the screen awake like real ones
            uiDirty = true;
        } else if (sc == 'S')
            runDemoDump(); // dump every screen with sample data, then reboot
        else if (sc == 'L')
            shotLive = true;
        else if (sc == 'K')
            shotPendingKey = true;
        else if (sc == 'G') { // ghost DM: SMP emoji + a 191-byte Cyrillic text (render/width tests)
            addMsg(0x000BEEF1, myNodeNum(), 0, 0, true, "SMP: \U0001F480\U0001F923\U0001F970 sel: ❤️ ok", 777,
                   MSG_IN);
            addReaction(777, 0x000BEEF1, "\U0001F480");
            addMsg(0x000BEEF1, myNodeNum(), 0, 0, true,
                   "Погода огонь, как и пробки на каде. Кому с юга на север гоу по ЗСД. От зуздальского уже час до "
                   "мурино стоим.",
                   778, MSG_IN);
            uiDirty = true;
        } else if (sc == 'H') { // 48 numbered ghost DMs: overflows the ring into the archive
            char t[40];
            for (int i = 1; i <= 48; i++) {
                snprintf(t, sizeof(t), "hist test %d/48", i);
                addMsg(0x000BEEF1, myNodeNum(), 0, 0, i > 40, t, 7000 + i, MSG_IN);
            }
            uiDirty = true;
        }
    }
#endif

    if (g_radioCompanion) { // companion: mesh packets arrive from the BLE pump's ring
        uint8_t pbuf[512];
        uint16_t plen;
        static meshtastic_FromRadio fr; // large struct: keep off the stack
        while (bleNextPacket(pbuf, &plen)) {
            fr = meshtastic_FromRadio_init_default;
            if (pb_decode_from_bytes(pbuf, plen, &meshtastic_FromRadio_msg, &fr)) {
                handleFromRadio(fr); // same pipeline: messages, reactions, delivery ACKs
                uiDirty = true;
            }
        }
    }

#ifdef HAS_I2S
    // Track SFX completion. AudioThread::runOnce() is the only pump —
    // isPlaying() is query-only (dual-pump raced and crackled randomly).
    // Message tones nag like stock ExternalNotification: when the phrase ends
    // and the nag window is still open, start it again.
    if (g_sfxPlaying || g_sfxNagUntil) {
        bool playing = audioThread && audioThread->isPlaying();
        if (g_sfxPlaying && !playing) {
            if (audioThread)
                audioThread->stop();
            g_sfxPlaying = false;
            g_sfxPri = 0;
        }
        if (g_sfxNagUntil) {
            if ((int32_t)(millis() - g_sfxNagUntil) >= 0) {
                if (!playing) {
                    g_sfxNagUntil = 0; // timeout reached and song finished
                }
            } else if (!playing && g_sfxVol && (g_sfxMask & (1u << g_sfxNagTone))) {
                applySfxGain();
                playCommPuterSfx(g_sfxNagTone);
                g_sfxPlaying = true;
                g_sfxPri = kSfxPri[g_sfxNagTone];
            }
        }
    }
#endif
#ifdef HAS_NEOPIXEL
    if (g_ledOffMs && millis() > g_ledOffMs) { // clear the notification flash
        rgbLedWrite(NEOPIXEL_DATA, 0, 0, 0);
        g_ledOffMs = 0;
    }
#endif

    kb.setNavKeys(mode != MODE_SETNAME && mode != MODE_COMPOSE); // symbols while typing, arrows otherwise
    kb.trigger();
    bool keyDuringSplash = false;
    bool wakeOnly = !screenOn; // keys pressed on a dark screen only wake it
    bool sawKey = false;
    while (kb.hasEvent()) {
        char ch = kb.dequeueEvent();
        sawKey = true;
        stopSfxNag(); // stock: any input cancels the ringtone nag (before the new key's SFX)
        if (wakeOnly) {
            // swallowed: the wake key must not also act
            playSfx(SFX_KEY);
        } else if (splashDone)
            handleKey(ch);
        else {
            keyDuringSplash = true; // any key dismisses the splash early
            playSfx(SFX_KEY);
        }
        kb.trigger(); // re-read the FIFO as we drain (matches the stock poll loop)
    }
    if (sawKey) {
        lastActivityMs = millis();
        uiDirty = true;
    }
#ifdef HAS_I2S
    if (!kb.navHeld())
        g_sfxHoldLatch = false; // next physical press may click again
#endif
    if (wakeOnly && sawKey)
        screenWake();
    kb.clearInt(); // re-arm the TCA8418 interrupt, else it stops reporting after the first event

    if (!splashDone && (keyDuringSplash || millis() - bootMs > 2000))
        splashDone = true;

    // Announce ourselves early so neighbours see us right away — stock waits ~30s.
    if (splashDone && !announced && nodeInfoModule) {
        nodeInfoModule->sendOurNodeInfo(NODENUM_BROADCAST, false);
        announced = true;
    }

    // Nameless-node healing. On a busy mesh the periodic NodeInfo broadcast
    // drowns in collisions, so entries sit as bare "!hex" indefinitely (field
    // report; also took five broadcast attempts to name one of our own nodes).
    // A directed exchange is unicast and reliable: send our info with
    // want_response and the reply carries their name. One node per pass, a
    // pass every 10 min, each node asked at most once per 6 h — negligible
    // airtime even on a congested channel.
    if (splashDone && !g_radioCompanion && nodeInfoModule && nodeDB) {
        static uint32_t nextAskMs = 60 * 1000UL; // let the boot-time chatter settle first
        static uint32_t asked[16], askedAtMs[16];
        static uint8_t askSlot = 0;
        if ((int32_t)(millis() - nextAskMs) >= 0) {
            nextAskMs = millis() + 10 * 60 * 1000UL;
            uint32_t me = myNodeNum();
            for (int i = 0; i < (int)nodeDB->getNumMeshNodes(); i++) {
                meshtastic_NodeInfoLite *n = nodeDB->getMeshNodeByIndex(i);
                if (!n || n->num == me || n->short_name[0] || n->long_name[0])
                    continue;
                if (sinceLastSeen(n) > 2 * 60 * 60)
                    continue; // not around: don't spend airtime on it
                bool fresh = false;
                for (int k = 0; k < 16; k++)
                    if (asked[k] == n->num && millis() - askedAtMs[k] < 6 * 60 * 60 * 1000UL)
                        fresh = true;
                if (fresh)
                    continue;
                asked[askSlot & 15] = n->num;
                askedAtMs[askSlot & 15] = millis();
                askSlot++;
                // shorterTimeout=true: allocReply() otherwise throttles our
                // NodeInfo to ~10 min, so a recent periodic broadcast would
                // swallow this directed ask — the exact failure it's healing.
                // The 60 s floor still can't be tripped: we pace asks 10 min apart.
                nodeInfoModule->sendOurNodeInfo(n->num, true, 0, true);
                LOG_INFO("advui: asked !%08x for its name", (unsigned)n->num);
                break;
            }
        }
    }

    // First-boot onboarding: a fresh install has no LoRa region, so the radio can't
    // transmit. Drop new users straight into the region picker instead of a dead node.
    if (splashDone && !regionPrompted) {
        regionPrompted = true;
        if (!g_radioCompanion && config.lora.region == meshtastic_Config_LoRaConfig_RegionCode_UNSET) {
            pickTarget = 0;
            pickSel = 0;
            pickScroll = 0;
            mode = MODE_PICKLIST;
        }
    }

    // Companion mode: after the splash, reconnect to the saved node, or scan for one.
    // If the previous connect attempt never finished (crash), don't retry on boot —
    // otherwise a crashing link would reboot-loop the device.
    if (splashDone && g_radioCompanion && !companionEntered) {
        companionEntered = true;
        bleSel = 0;
        if (g_peerAddr[0] && !bleAttemptPending()) {
            bleAttemptMark();
            bleAttemptArmed = true;
            bleConnectAsync(g_peerAddr, g_peerType);
            mode = MODE_BLELINK;
        } else {
            bleAttemptClear();
            mode = MODE_BLESCAN;
            bleScanStart();
        }
    }

    // A finished connect attempt (either way, gracefully) clears the crash guard.
    if (g_linkState == BLE_CONNECTED || g_linkState == BLE_FAILED) {
        if (bleAttemptArmed) {
            bleAttemptClear();
            bleAttemptArmed = false;
        }
    }

    // Once the config download lands, drop the user into the chats — the terminal
    // is ready. The link screen stays reachable for drops (auto-retry shows there).
    if (g_radioCompanion) {
        if (g_linkState != BLE_CONNECTED)
            linkJumped = false;
        else if (!linkJumped && g_linkConfigDone && (mode == MODE_BLELINK || mode == MODE_BLEPIN)) {
            linkJumped = true;
            sel = 0;
            scrollTop = 0;
            mode = MODE_CHATS;
        }
    }

    // Auto-reconnect: a dropped (or otherwise idle) companion link retries every ~7s
    // wherever the user is (except the scan — leaving there means re-picking a node).
    if (g_radioCompanion && (g_linkState == BLE_FAILED || g_linkState == BLE_IDLE) && g_peerAddr[0] &&
        companionEntered && mode != MODE_BLESCAN && mode != MODE_BLEPIN && millis() - bleRetryMs > 7000) {
        bleRetryMs = millis();
        bleAttemptMark();
        bleAttemptArmed = true;
        bleConnectAsync(g_peerAddr, g_peerType);
    }

    // A phone is pairing with us (local mode): pop the passkey screen, waking the
    // display if needed — same as stock behaviour, just on our UI.
    if (!g_radioCompanion && splashDone) {
        bool phonePairing = bluetoothStatus->getConnectionState() == meshtastic::BluetoothStatus::ConnectionState::PAIRING;
        if (phonePairing && mode != MODE_BTPIN) {
            btPinReturn = (mode == MODE_COMPOSE || mode == MODE_NODE) ? MODE_NODE : MODE_CHATS;
            mode = MODE_BTPIN;
            if (!screenOn)
                screenWake();
        } else if (!phonePairing && mode == MODE_BTPIN) {
            mode = btPinReturn; // pairing finished (either way)
        }
    }

    // Pairing wants a passkey: drop whatever we're doing and show the PIN screen.
    if (g_pinRequested && mode != MODE_BLEPIN) {
        pinLen = 0;
        pinBuf[0] = 0;
        mode = MODE_BLEPIN;
    }
    blePump(); // drain the companion link's FromRadio stream (no-op when not connected)

    // Traceroute / neighbors / action-result: timeout the wait, refresh elapsed UI.
    if (g_traceState == TRACE_WAIT) {
        if (millis() - g_traceStartMs > kTraceTimeoutMs)
            finishTraceFail("No response");
        if (mode == MODE_TRACE)
            uiDirty = true;
    }
    if (g_nbrState == NBR_WAIT) {
        if (millis() - g_nbrStartMs > kNbrTimeoutMs)
            finishNbrFail("No response");
        if (mode == MODE_NEIGHBORS)
            uiDirty = true;
    }
    if (g_actState == ACT_WAIT) {
        if (millis() - g_actStartMs > kActTimeoutMs)
            finishActFail("No response");
        if (mode == MODE_ACTRESULT)
            uiDirty = true;
    }

    // Keep the volume toast painted, then clear it once it expires.
    if (g_volToastMs) {
        if (millis() - g_volToastMs < 1500)
            uiDirty = true;
        else
            g_volToastMs = 0, uiDirty = true;
    }

    // Persist the conversation, debounced, so we don't hammer the flash.
    if (g_msgsDirty && millis() - g_lastSaveMs > 3000) {
        saveMsgs();
        g_msgsDirty = false;
        g_lastSaveMs = millis();
    }

    // Screen auto-off: no input for the configured time cuts the display rail.
    // Setup/transient screens keep it awake, and a PIN request relights it (pairing
    // needs the user). While dark, skip all rendering — the panel is unpowered.
    bool sleepable = splashDone && g_screenOffSec > 0 && mode != MODE_BLEPIN && mode != MODE_BLESCAN &&
                     mode != MODE_REBOOT && mode != MODE_BTPIN;
    if (screenOn && sleepable && millis() - lastActivityMs >= (uint32_t)g_screenOffSec * 1000)
        screenSleep();
    if (!screenOn) {
        if (splashDone && !sleepable && g_screenOffSec > 0)
            screenWake(); // e.g. the pairing PIN screen opened while dark
        else {
#ifdef HAS_I2S
            // AudioThread self-pumps; keep a fast AdvUI tick so nag replays /
            // g_sfxPlaying clear promptly while the screen is dark.
            if (g_sfxPlaying || g_sfxNagUntil)
                return 20;
#endif
            return 200;
        }
    }

    // Redraw only when something changed: a key, a handled packet, a mode flip
    // from a non-key path (auto-jump, PIN popups), a live screen (splash timing,
    // scan hits, link counters), or the ~10 s refresh for battery %/ages. Idle
    // frames cost a full 32 KB render + SPI push at 5 Hz otherwise.
    bool liveScreen = !splashDone || mode == MODE_BLESCAN || mode == MODE_BLELINK || mode == MODE_TRACE ||
                      mode == MODE_NEIGHBORS || mode == MODE_ACTRESULT ||
                      (mode == MODE_NODEINFO && g_actState == ACT_WAIT);
    if (!(uiDirty || liveScreen || mode != lastDrawnMode || millis() - lastDrawMs > 10000)) {
#ifdef HAS_I2S
        if (g_sfxPlaying)
            return 20; // notice tone end promptly; AudioThread does the pump
#endif
        if (kb.navHeld())
            return 40; // a held key is auto-repeating: keep the fast cadence
        return 200;
    }
    uiDirty = false;
    lastDrawnMode = mode;
    lastDrawMs = millis();

    if (!splashDone)
        drawSplash();
    else if (kbMissing)
        drawKbMissing(); // wrong device: a clear notice beats a dead keyboard
    else if (mode == MODE_PICKER)
        drawPicker();
    else if (mode == MODE_NODEMENU)
        drawNodeMenu();
    else if (mode == MODE_NODEINFO)
        drawNodeInfo();
    else if (mode == MODE_ACTRESULT)
        drawActResult();
    else if (mode == MODE_NEIGHBORS)
        drawNeighbors();
    else if (mode == MODE_TRACE)
        drawTrace();
    else if (mode == MODE_NODE || mode == MODE_COMPOSE)
        drawNode();
    else if (mode == MODE_SETNAME)
        drawSetName();
    else if (mode == MODE_SETTINGS)
        drawSettings();
    else if (mode == MODE_NETPAGE)
        drawNetPage();
    else if (mode == MODE_SNDPAGE)
        drawSoundPage();
    else if (mode == MODE_MODPAGE)
        drawModPage();
    else if (mode == MODE_BLESCAN)
        drawBleScan();
    else if (mode == MODE_BLEPIN)
        drawBlePin();
    else if (mode == MODE_BLELINK)
        drawBleLink();
    else if (mode == MODE_BTPIN)
        drawBtPin();
    else if (mode == MODE_PICKLIST)
        drawPickList();
    else if (mode == MODE_REBOOT)
        drawReboot();
    else if (mode == MODE_EMOJI)
        drawEmoji();
    else if (mode == MODE_NODES)
        drawNodeList();
    else
        drawChats();

#ifdef ADVUI_SCREENSHOT
    if (shotLive) {
        shotLive = false;
        screenshot("live"); // whatever just rendered — real state, not demo data
    }
#endif

#ifdef HAS_I2S
    if (g_sfxPlaying)
        return 20; // pump the tone fast until it finishes
#endif
    if (splashDone && kb.navHeld())
        return 40; // a held arrow/backspace is repeating: poll+redraw fast for smooth scroll
    return splashDone ? 200 : 80; // 5 Hz normally; snappier while the splash is up
}

// Local-mode receive path. The UI used to subscribe as a PhoneAPI client, but
// the engine keeps ONE destructive to-phone queue shared by every client — our
// 200 ms polling starved a real phone of live packets and admin responses
// (initial config is per-client and worked, which made it look like a hang).
// A module gets an independent copy of every packet and consumes nothing:
// ProcessMessage::CONTINUE leaves the phone path untouched. loopbackOk also
// hands us phone-SENT messages, so they finally show on the device screen
// (the id dedupe in addMsg keeps our own sends from double-adding).
class AdvRxModule : public MeshModule
{
  public:
    explicit AdvRxModule(AdvUI *owner) : MeshModule("advrx"), ui(owner) { loopbackOk = true; }

  protected:
    bool wantPacket(const meshtastic_MeshPacket *p) override
    {
        if (g_radioCompanion) // companion feeds the UI over BLE; the local engine is idle
            return false;
        if (p->which_payload_variant != meshtastic_MeshPacket_decoded_tag)
            return false;
        return p->decoded.portnum == meshtastic_PortNum_TEXT_MESSAGE_APP ||
               p->decoded.portnum == meshtastic_PortNum_TRACEROUTE_APP ||
               p->decoded.portnum == meshtastic_PortNum_NEIGHBORINFO_APP ||
               p->decoded.portnum == meshtastic_PortNum_TELEMETRY_APP ||
               p->decoded.portnum == meshtastic_PortNum_NODEINFO_APP ||
               p->decoded.portnum == meshtastic_PortNum_POSITION_APP ||
               (p->decoded.portnum == meshtastic_PortNum_ROUTING_APP && p->decoded.request_id);
    }

    ProcessMessage handleReceived(const meshtastic_MeshPacket &mp) override
    {
        // Same thread as runOnce (the main loop), so calling straight into the
        // UI pipeline is safe — this is exactly what the queue drain used to do.
        meshtastic_FromRadio fr = meshtastic_FromRadio_init_zero;
        fr.which_payload_variant = meshtastic_FromRadio_packet_tag;
        fr.packet = mp;
        ui->onMeshPacket(fr);
        return ProcessMessage::CONTINUE; // the phone still gets its own copy
    }

    AdvUI *ui;
};

// Created once from an injected call in main.cpp (after setupModules); the
// OSThread base then self-schedules, so no main-loop edits are needed.
void advuiSetup()
{
    // Park the SD card's chip-select before the radio touches the bus. The slot
    // shares SPI with the SX1262 (SD CS 12, LoRa CS 5, same host), and a card
    // whose CS floats can hold MISO down — the radio then reads garbage and the
    // node wedges or reboots. Field reports of "keyboard dead, device restarts
    // by itself" cleared up by removing the card; this makes removing it
    // unnecessary. Runs from the setupModules() injection: after SPI.begin(),
    // still before initLoRa().
    pinMode(12, OUTPUT);
    digitalWrite(12, HIGH);

    static AdvUI advUI;
    static AdvRxModule advRx(&advUI); // registers with the module list built in setupModules()
}

} // namespace advui

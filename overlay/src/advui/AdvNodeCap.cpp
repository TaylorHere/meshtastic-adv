#include "FSCommon.h"
#include "mesh/NodeDB.h" // config (bluetooth.enabled)
#include "configuration.h"
#include <Esp.h>
#include <cstring>

// Shared companion-mode probe. NodeDB's constructor (via MAX_NUM_NODES) and the
// early Bluetooth boot path both need this *before* the UI loads /advui_radio.bin
// through loadRadioCfg(), so we read the file once and cache the bit.
static int8_t g_companionCached = -1; // -1 unknown, 0 local, 1 companion

static bool probeCompanionMode()
{
    if (g_companionCached >= 0)
        return g_companionCached == 1;

    bool companion = false;
    auto f = FSCom.open("/advui_radio.bin", FILE_O_READ);
    if (f) {
        uint8_t hdr[5] = {0};
        if (f.read(hdr, sizeof(hdr)) == (int)sizeof(hdr)) {
            uint32_t magic;
            memcpy(&magic, hdr, sizeof(magic));
            companion = magic == 0x41565231 /* AVR1 */ && hdr[4] == 1;
        }
        f.close();
    }
    g_companionCached = companion ? 1 : 0;
    return companion;
}

// Readable from C++ in the ESP32 HAL (shouldReleaseBluetoothMemory) and from
// the early main.cpp injection. Keeps the BLE controller's DRAM when companion
// mode needs it as a central, even though the phone peripheral is off.
bool advui_companion_mode()
{
    return probeCompanionMode();
}

// Called from main.cpp immediately after NodeDB loads prefs and *before*
// esp32ReleaseBluetoothMemoryIfUnused(). Turns off the stock phone peripheral
// so PowerFSM never starts NimbleBluetooth — which would eat the heap the
// companion central + SMP pairing need — without releasing the BLE controller
// memory (see the companion carve-out in shouldReleaseBluetoothMemory).
void advuiPrepareCompanionBoot()
{
    if (!probeCompanionMode())
        return;
    config.bluetooth.enabled = false;
    config.has_bluetooth = true;
    LOG_INFO("advui: companion boot — peripheral BT off, BLE RAM kept for central");
}

// Injected as MAX_NUM_NODES via build_flags (see the variant platformio.ini).
//
// In companion mode the UI reads mesh state from the linked node over BLE, so
// the local hot store shrinks to a token size: the ~22 KB a 200-node
// NodeInfoLite vector costs is exactly the DRAM the BLE central + SMP pairing
// need. 32 slots still fit our own entry plus any favourites, so switching
// back to onboard LoRa keeps them (the rest of the mesh is re-learned off the
// air).
//
// Local mode does NOT follow the stock flash-size tiering: this board has 16 MB
// flash but no PSRAM, so DRAM — not flash — is the ceiling. The stock 250-node
// tier is a ~40 KB NodeInfoLite vector, and that is exactly what tips a
// WiFi+HTTPS build into out-of-memory reboots on a busy mesh. Cap the hot store
// at 150 (matches WARM_NODE_COUNT, so each evicted node keeps exactly one warm
// slot and DMs to it still decrypt); the tail lives in the flash warm tier.
//
// Runs from NodeDB's constructor — after fsInit(), long before the UI loads
// its radio config — so it reads /advui_radio.bin (AVR1) directly.
int advui_max_num_nodes()
{
    static int cached = 0;
    if (cached)
        return cached;

    if (probeCompanionMode()) {
        cached = 32;
    } else {
        uint32_t flashMb = ESP.getFlashChipSize() / (1024 * 1024);
        cached = flashMb >= 7 ? 150 : 100;
    }
    return cached;
}

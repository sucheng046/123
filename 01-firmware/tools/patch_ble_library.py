#!/usr/bin/env python3
"""Restore CarKey's BLE library customizations on the pinned Arduino-ESP32 2.0.17 framework."""
from pathlib import Path
import os
import sys

root = Path(os.environ.get("PLATFORMIO_CORE_DIR", Path.home() / ".platformio"))
base = root / "packages" / "framework-arduinoespressif32" / "libraries" / "BLE" / "src"
h = base / "BLEDevice.h"
cpp = base / "BLEDevice.cpp"
adv = base / "BLEAdvertisedDevice.h"

for p in (h, cpp, adv):
    if not p.is_file():
        sys.exit(f"BLE framework file missing: {p}")

hs = h.read_text()
cs = cpp.read_text()
as_ = adv.read_text()

# Fail closed if PlatformIO resolves a different upstream BLE library layout.
if "static std::map<uint16_t, conn_status_t> m_connectedClientsMap;" not in hs:
    sys.exit("Unexpected BLEDevice.h: peer map declaration not found")
if "portMUX_TYPE BLEDevice::mux = portMUX_INITIALIZER_UNLOCKED;" not in cs:
    sys.exit("Unexpected BLEDevice.cpp: peer-map lock not found")
if "virtual void onResult(BLEAdvertisedDevice advertisedDevice) = 0;" not in as_:
    sys.exit("Unexpected BLEAdvertisedDevice.h callback signature")

hs = hs.replace(
    "static std::map<uint16_t, conn_status_t> m_connectedClientsMap;",
    "static std::map<uint16_t, conn_status_t> m_connectedClientsMap;\n"
    "\t// CarKey: defer BLEClient destruction until a serialized BLE event callback.\n"
    "\tstatic bool isPeerDevicePresent(void* peer);\n"
)
# Put the public API beside the existing peer-management methods. Match the
# actual 2.0.17 header spelling rather than whitespace-sensitive deinit text.
peer_api = "\tstatic void removePeerDevice(uint16_t conn_id, bool client);"
if peer_api not in hs:
    sys.exit("Unexpected BLEDevice.h: removePeerDevice declaration not found")
hs = hs.replace(
    peer_api,
    peer_api + "\n\tstatic void retireClientDeferred(BLEClient* client);\n"
    "\tstatic void drainRetireQueue();"
)

as_ = as_.replace(
    "virtual void onResult(BLEAdvertisedDevice advertisedDevice) = 0;",
    "virtual void onResult(BLEAdvertisedDevice& advertisedDevice) = 0;"
)

# The map lock is reused so checking peer membership and removing a peer are serialized.
anchor = "portMUX_TYPE BLEDevice::mux = portMUX_INITIALIZER_UNLOCKED;"
insert = r"""
// CarKey deferred retirement queue. Queue operations never allocate or delete.
static BLEClient* s_retireQueue[16] = {};
static uint8_t s_retireCount = 0;
static portMUX_TYPE s_retireMux = portMUX_INITIALIZER_UNLOCKED;

void BLEDevice::retireClientDeferred(BLEClient* client) {
	if (!client) return;
	portENTER_CRITICAL(&s_retireMux);
	bool exists = false;
	for (uint8_t i = 0; i < s_retireCount; ++i) {
		if (s_retireQueue[i] == client) { exists = true; break; }
	}
	if (!exists && s_retireCount < (sizeof(s_retireQueue) / sizeof(s_retireQueue[0]))) {
		s_retireQueue[s_retireCount++] = client;
	}
	portEXIT_CRITICAL(&s_retireMux);
}

bool BLEDevice::isPeerDevicePresent(void* peer) {
	bool found = false;
	portENTER_CRITICAL(&mux);
	for (auto it = m_connectedClientsMap.begin(); it != m_connectedClientsMap.end(); ++it) {
		if (it->second.peer_device == peer) { found = true; break; }
	}
	portEXIT_CRITICAL(&mux);
	return found;
}

void BLEDevice::drainRetireQueue() {
	BLEClient* pending[16] = {};
	uint8_t count = 0;
	portENTER_CRITICAL(&s_retireMux);
	count = s_retireCount;
	for (uint8_t i = 0; i < count; ++i) pending[i] = s_retireQueue[i];
	s_retireCount = 0;
	portEXIT_CRITICAL(&s_retireMux);

	for (uint8_t i = 0; i < count; ++i) {
		BLEClient* client = pending[i];
		if (!client) continue;
		// A live peer-table entry means BLE stack callbacks may still hold this pointer.
		if (isPeerDevicePresent(client)) {
			retireClientDeferred(client);
		} else {
			delete client;
		}
	}
}
"""
if "void BLEDevice::drainRetireQueue()" not in cs:
    if cs.count(anchor) != 1:
        sys.exit("Unexpected BLEDevice.cpp: cannot locate unique peer-map lock anchor")
    cs = cs.replace(anchor, anchor + "\n" + insert)

# Drain only at the start of serialized Bluedroid event callbacks. A disconnect callback
# removes the peer entry later in that same callback; a subsequent event performs deletion.
for signature in [
    "/* STATIC */ void BLEDevice::gattServerEventHandler(",
    "/* STATIC */ void BLEDevice::gattClientEventHandler(",
    "/* STATIC */ void BLEDevice::gapEventHandler("
]:
    pos = cs.find(signature)
    if pos < 0:
        sys.exit("Missing BLE event callback: " + signature)
    brace = cs.find("{", pos)
    if brace < 0:
        sys.exit("Malformed BLE event callback: " + signature)
    if "drainRetireQueue();" not in cs[brace:brace+160]:
        cs = cs[:brace+1] + "\n\tBLEDevice::drainRetireQueue(); // CarKey deferred client destruction" + cs[brace+1:]

h.write_text(hs)
cpp.write_text(cs)
adv.write_text(as_)
print("Patched Arduino-ESP32 BLE library: reference scan callback + deferred BLEClient retirement.")

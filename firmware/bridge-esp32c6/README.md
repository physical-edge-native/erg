# erg bridge board (Issue #244) — built in CI, not yet run on a board

A Seeed XIAO ESP32C6 (borrowed from dyne's equipment list) between the PC and the legs' radio:
- the PC's SLIP frames on USB become ESP-NOW broadcasts;
- the legs' packets become SLIP frames to the PC.

The bridge passes every packet unchanged and makes no message of its own, so it cannot keep the legs alive by
itself. If the PC program stops, or the bridge loses power or its USB link, the legs' alive timeout (0.3 s) damps them.

Build and flash with ESP-IDF 5.5:

    cd firmware/bridge-esp32c6
    idf.py set-target esp32c6
    idf.py menuconfig      # "erg bridge": the same ESP-NOW channel as the legs (ERG_RADIO_CHANNEL)
    idf.py build flash

The console is switched off, because the USB port carries the frames. On the PC:
`uv run python scripts/command_client.py --port PORT` (erg/command_client.py).

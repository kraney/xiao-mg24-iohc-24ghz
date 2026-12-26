# firmware_zigbee: the shade as a Zigbee Window Covering

The same XIAO MG24 that drives the 2.4 GHz io-homecontrol blind joins your Zigbee network (Home Assistant ZHA, as a router) and shows up as a **cover** with open, close, stop and position. One board, no second radio. The io-homecontrol PHY runs on a second RAIL instance under RAIL dynamic multiprotocol, time-sliced with the Zigbee stack.

> Status: experimental. Tested with one KLI 312-class solar blind and ZHA. Blind only (no skylight class), position is estimated.

## How it works

| File | Role |
|---|---|
| `iohc_dmp.c/.h` | Second RAIL instance with the io-homecontrol PHY. Each transmission claims the radio with a 200 µs scheduled RX window at priority 60 (Zigbee: TX 80–100, background RX 255), runs the `iohc_tx` scheduled engine pumped from a multitimer ISR, then idles and yields back to Zigbee. |
| `iohc_rail_config.c/.h` | The patched io-homecontrol PHY (`firmware/autogen_patches/rail_config.c`) with symbols prefixed `iohc_` so it links next to the Zigbee stack. |
| `app_common.h` | Stands in for the RAILtest globals `iohc_tx.c` reads; `iohc_dmp.c` defines them. |
| `velux_zb.c/.h` | `velux` CLI, controller identity in NVM3 (key `0x0A510`, user domain), command = N presses (default 2) of stage 1 + stage 2, each with its own counter. |
| `velux_wc.c/.h` | Window Covering server (cluster 0x0102): UpOpen / DownClose / Stop / GoToLiftPercentage via a runtime ZCL command subscription (the SDK has no Window Covering server plugin). The motor never reports, so `CurrentPositionLiftPercentage` is estimated from a 30 s full travel (`VELUX_WC_TRAVEL_MS`) and reported once a second while moving. |
| `app.c`, `main.c` | Z3Light application, reduced: never forms its own network (retries joining every 60 s), no light code. |
| `config/` | Configuration that differs from the Z3Light defaults (XIAO pins, CTUNE, binding table size, CLI prompt, ZCL endpoint config). |

The io-homecontrol frame/crypto and TX engine (`iohc_frame.*`, `iohc_tx.*`, `iohc_regs.h`) are shared with the standalone firmware and live in `../firmware/`.

Two `iohc_tx` details matter under multiprotocol RAIL:
- every packet passes the same scheduler priority (`iohc_tx_set_scheduler_info()`), so Zigbee cannot preempt mid-burst;
- `RAIL_Idle()` ends the scheduler transaction (it acts as a yield), so the scheduled engine only idles when the radio is not already idle. Calling it between packets causes a protocol switch per packet and the 1 ms grid is missed.

## Building (Simplicity Studio v5, Simplicity SDK 2025.6.3)

1. **New project:** *Zigbee - SoC Light* (Z3Light) for `EFR32MG24B220F1536IM48`, named `velux_zigbee`, in `~/SimplicityStudio/v5_workspace/`. The `.zap` file references the SDK at `../../../../SDKs/simplicity_sdk/`; keep that layout or fix the two `package` paths.
2. **Components** (`.slcp` → Software Components; install/uninstall through the UI, since Studio rewrites the `.slcp` from its own model and discards hand edits):
   - install **RAIL Library, Multiprotocol** (`rail_lib_multiprotocol`);
   - uninstall the ZLL components (commissioning common/server, identify, level control, utility, ZLL), Color Control Server, Level Control, Network Creator, Network Creator Security.
   - `velux_zigbee.slcp` here is the resulting component list, for reference.
3. **Copy files** into the project root: everything in this directory, plus `../firmware/iohc_frame.c/.h`, `iohc_tx.c/.h`, `iohc_regs.h`. Copy `config/` over the project's `config/`. Studio compiles every `.c` in the project root; no `.slcp` source entries are needed, and the `velux` CLI command registers itself at runtime.
4. **Force Generation**, then build. Check that the link line names `librail_multiprotocol_efr32xg24_gcc_release.a`. The ZAP editor may refuse to open ("ZAP server URL is unknown"); generation still works.
5. **Flash** (the app links at `0x08006000` and needs a Gecko bootloader):
   ```
   pyocd erase -t efr32mg24b220f1536im48 --chip
   pyocd flash -t efr32mg24b220f1536im48 bootloader-storage-internal-single-1536k.hex   # once
   pyocd flash -t efr32mg24b220f1536im48 velux_zigbee.hex
   ```
   Build the bootloader from *Bootloader - SoC Internal Storage (single image on 1536kB device)* for the same part. pyOCD cannot read `.s37`; flash the `.hex`.

   Flashing the standalone `../firmware` build onto the same board needs a full chip erase first: its pairing page at `0x0817C000` lies inside this build's NVM3 area.

## First use

Serial console at 115200 (prompt `velux>`):

```
velux setid <addr 6 hex> <key 32 hex> <seq>      # restore an identity you already registered
  or
velux set_transfer_key <32 hex>                  # see the main README for where it is published
velux pair_tx                                    # with the motor's learn window open
```

Then in Home Assistant: *Add device*, and on the board `plugin network-steering start 0`. It joins as a cover.

If ZHA still shows an old device signature for this board (e.g. it was a light before), delete the device in HA, restart HA, then `network leave` and steer again. If HA's cover gets stuck in *opening/closing*, check `option binding-table print` for a cluster 0x0102 binding; `option binding-table clear` and ZHA *Reconfigure* fix stale bindings.

## CLI

```
velux [status]            identity (no key), counter, last position, repeat setting
velux diag                scheduler / TX counters of the last transmission
velux open | close | stop
velux pos <0..100>        100 = open (Home Assistant convention)
velux repeat <1..3>       presses per command (default 2)
velux setid <addr> <key> <seq>
velux setseq <n>
velux set_transfer_key <hex32>
velux pair_tx [new] [dst=hhhh]
option print-rx-msgs enable   per-message ZCL log (off at boot)
```

Each transmission logs `[VELUX-TX] done grant_us=… hold_ms=… ok=… err=… min_slack_us=… late=…`. Healthy: `ok=108` / `ok=405`, `err=0`, `late=0`, `min_slack_us` around 330–450.

## Known behaviour

- Transmissions are clean, but the motor sometimes ignores commands shortly after stopping at an intermediate position (a reversal ~5 s after a partial move was ignored, ~15 s later it worked; not fully consistent). Sending each command as two presses, 1.5 s apart, mitigates most of it.
- Commands that look redundant are still sent: with one-way control, resending is the only way to recover from a miss.
- The position shown in Home Assistant is an estimate. It drifts if the physical remote is used.

## XIAO MG24 pins used

| Function | Pin |
|---|---|
| VCOM (USB serial) | USART0 TX PA08, RX PA09 |
| User LED (active low) | PA07 |
| Button (none on board) | PC00 / D0, optional |
| RF switch | PB05 = 1 (power), PB04 = 0 (onboard antenna) |
| HFXO CTUNE | 140 |

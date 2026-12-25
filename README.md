# ha-mr60bha2

MR60BHA2 60 GHz mmWave breath/heart radar (Seeed kit, XIAO ESP32-C6)
for Home Assistant. App-level product: HACS integration + bundled
card, zh/en following HA language. Design package in the firmware
repo; this public repo hosts the integration/card and firmware builds.

- `firmware/` ESPHome config + extended `seeed_mr60bha2` component
  (planar 2D targets x/y, phase waveforms, placement self-check with
  progress entity). GitHub Actions compiles the generic factory
  firmware: no credentials baked in, provision via fallback AP
  `mr60bha2-setup` + captive portal, then adopt in ESPHome Device
  Builder and set your API encryption key.
- Hardware truth: sector ±60° (reliable ±40°), vitals single still
  person 0.5–1.5 m, sleep is a derived estimate (no REM). Not a
  medical device. Fall/posture/gesture unsupported.

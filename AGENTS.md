# Project Guide — esphome-rv-level

## Local Preview & Testing
- **Dev server**: Run `python3 scripts/dev.py` (serves `data/htdocs/` on `http://127.0.0.1:8123`, maps `/meshopt_decoder.js` from `.esphome/web_host/*/js/meshopt_decoder_reference.js`, and mocks `/events` SSE for Live mode).
- **`meshopt_decoder.js` mapping**: `data/htdocs/level.html` imports `./meshopt_decoder.js`, which is not stored in `data/htdocs/`. In production, `rv-level.yaml` maps `/meshopt_decoder.js` from `.esphome/web_host/*/js/meshopt_decoder_reference.js`.
- **Demo vs. Live mode**:
  - Use `?demo=1` (and optional `&pitch=...&roll=...`) to preview with interactive sliders.
  - To test or screenshot **Live mode** (`Live` pill, `#demo-panel` hidden) without hardware, serve a `text/event-stream` SSE endpoint at `/events` emitting `event: state` payloads for `sensor/Van Pitch` and `sensor/Van Roll` (plus periodic `event: ping`).
- **JS syntax check**: After editing `data/htdocs/level.html`, validate the inline `<script>` with `node` (`new Function(scriptContent)`).

## Inspecting the Live ESPHome Device
- The device (`http://<ip>/level`) serves pre-compressed `Content-Encoding: br` over plain HTTP. Safari decodes it, but Chromium-based browsers reject Brotli over non-HTTPS/non-localhost origins (`net::ERR_CONTENT_DECODING_FAILED`). Use `curl -sS http://<ip>/level | brotli -d` or Safari to inspect live device responses.

## Flash Assets vs. Docs
- Keep documentation assets (e.g., `docs/screenshot.png`) **outside** `data/htdocs/` so `pwa_host` does not embed them into ESP32 flash.

## Capturing 2× Retina Screenshots (`382 × 644` iPhone Duo PWA)
- Run `python3 scripts/dev.py --screenshot` (outputs `docs/screenshot.png` at `764 × 1288` using Live mode without `#demo-panel`).
- Target layout: `382 × 644` CSS pixels (`764 × 1288` at 2× retina), in Live mode without `#demo-panel`.
- With headless Google Chrome on macOS:
  - **Avoid** `--disable-gpu --use-angle=swiftshader` with `--virtual-time-budget`—combined with `requestAnimationFrame` and an open SSE stream, it pegs CPU at 100%.
  - Use hardware GPU with `--headless=new --window-size=764,1288 --timeout=5000`.
  - Inject `html { zoom: 2; }` and force canvas `dpr = 2` in a temporary test route (avoid `--force-device-scale-factor=2 --window-size=382,644`, which halves the CSS viewport to `191 × 322` on macOS).
  - Include a ~1.8s delayed resource (e.g., a hidden `<img>` returning `204` after 1.8s) so `window.onload` waits for smooth tilt/camera animations to settle before `--screenshot` captures.

## iOS / iPhone Duo PWA Notes
- In the iPhone Duo outer-screen layout, iOS reserves the right-hand status/camera strip outside the webview (`env(safe-area-inset-right)` is `0px`), and `env(safe-area-inset-bottom)` can over-reserve empty space. `.app-shell` uses `position: fixed; inset: 0;` and `padding-block-end: clamp(0.5rem, env(safe-area-inset-bottom, 0px), 1.15rem)` so the `1fr` 3D stage fills the remaining height without scrolling.

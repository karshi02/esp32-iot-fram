# Smart Farm (ESP32 + DHT22 + BH1750 + Soil Sensor + Blynk)

ESP32 project for small smart-farm automation:
- DHT22 (Temp/Humidity)
- BH1750 (Light)
- Analog Soil Moisture (HD-38)
- Relays: Mist, Fan, Water Valve, Curtain Open/Close
- Control/monitor via Blynk

## Quick Start (PlatformIO)
1. Copy `include/secrets.h.example` to `include/secrets.h` and fill:
   - `BLYNK_TEMPLATE_ID`, `BLYNK_TEMPLATE_NAME`, `BLYNK_AUTH_TOKEN`
   - `WIFI_SSID`, `WIFI_PASSWORD`
2. Connect sensors to pins per `src/main.cpp`.
3. Build & Upload.

## Notes
- `include/secrets.h` is **gitignored**. Keep your secrets local.
- Calibrate soil ADC thresholds in `src/main.cpp`: `soilAdcDryValue`, `soilAdcWetValue`.

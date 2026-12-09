# SIOT-Smart-Plant
DESE71003 – Sensing and Internet of Things

Kerry, Chengliang Wang

Project Overview

An IoT system for autonomous watering and environmental monitoring of indoor herbs. The system uses an ESP32-S3 to monitor soil conditions, temperature, humidity and illuminance, automatically water a mint plant and upload measurements to ThingSpeak for remote monitoring.

RAW Data from thingspeak: feeds (21).csv

Dataset Fields

- Field 1: Air temperature (°C)
- Field 2: Relative humidity (%)
- Field 3: Illuminance (lux)
- Field 4: Soil ADC
- Field 5: Estimated water delivery (mL)
- Field 6: Wi-Fi signal strength (dBm)
- Field 7: Device uptime (s)
- Field 8: System status code

Gen 2 Status Codes (Field 8)

| Code | Meaning |
|---|---|
| 0 | Normal operation |
| 1 | Insufficient soil response |
| 2 | Invalid soil reading |
| 4 | Restart during an unfinished watering session |
| 5 | Persistent storage error |
| 6 | Automatic watering paused |
| 7 | Clock unavailable |
| 8 | Six doses without reaching the target |
| 9 | Unable to continue an open session |
| 10 | Cooldown between watering sessions |

Graphical representation of collected data:

- [90-hour automatic watering test](Graphs/90%20Hour%20Automatic%20test%20plot.png)
- [Environmental and soil measurements](Graphs/ADC%2C%20Temperature%2C%20Humidity%20%26%20Illuminance%20plots.png)
- [Controller telemetry](Graphs/Controller%20Telemetry%20plots.png)

The supplementary data visualisations were generated with assistance from ChatGPT using the original experimental dataset (feeds (21).csv).

Video Demonstration:

https://youtu.be/HWlYByEnkMQ

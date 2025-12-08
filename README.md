# 6D orientation sensing on XIAO BLE Sense with Zephyr

## Background

This sample shows how to perform 6D orientation sensing with Zephyr on the [XIAO BLE Sense board](https://www.seeedstudio.com/Seeed-XIAO-BLE-Sense-nRF52840-p-5253.html?srsltid=AfmBOor4mGMuat6e_hlfI43oR83K04zpOTt3Hf9JB4tCVhvRpzSuHDnS) from Seeed studios. View [the related blog post](https://bleboard.com/blog/orientation-detection-with-lsmdsl-zephyr) for more details about how this project is structured.

This sample will connect to a bleboard label component with the following configuration:

- Service UUID: `12345678-1234-5678-1234-56789abcdef0`
- Characteristic UUID: `12345678-1234-5678-1234-56789abcdef1`

<img width="3014" height="1644" alt="configuration" src="https://github.com/user-attachments/assets/81893631-dd61-4cc9-8eb0-360cd0ff4290" />

## Demo

When you connect to the device and start to play with it's orientation, you'll see the label component update with the latest output:

![demo](https://github.com/user-attachments/assets/705101b5-69e3-4626-b8d7-f26efbaa3a75)

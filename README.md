# squeeze_on_knob
A squeezebox(lite) implementation for the Waveshare Knob ESP32-S3 1.8 inch Development Board using Arduino IDE

*more information will follow soon - I'm still adding some features, plus bugfixes*

## Requirements

a Waveshare ESP32-S3 1.8inch Knob Display Development Board

*(eg https://www.amazon.nl/dp/B0FLYHF8KZ)*

a 32GB microSD card - formatted MBR, FAT32 *(larger cards are supported, but I did not test it)*

a Lyrion Music Server (https://en.wikipedia.org/wiki/Lyrion_Music_Server)

### Install with Arduino IDE:
```text
sudo apt update
sudo apt install -y arduino
```

### Arduino IDE Build & Flash Settings
* **Libraries Required:** `SensorLib`, `ESP32-audioI2S-master` and `lvgl` *(I had issues with `lvgl` and copied the `lvgl`-libraries from the Waveshare demo files over the preinstalled `lvgl`)*
* **Board:** `ESP32S3 Dev Module` or `Waveshare ESP32-S3-Touch-AMOLED-1.8`
* **USB mode:** `USB-OTG (TinyUSB)`
* **Flash Size:** `16MB (128Mb)`
* **Partition Scheme:** `16M Flash (3MB APP/9.9MB FATFS)`
* **PSRAM:** `OPI PSRAM`

## You need the demo files from Waveshare
*(i'm not going to upload the demo files, as they're not mine)*

### Download and unzip:

```text
wget https://files.waveshare.com/wiki/ESP32-S3-Knob-Touch-LCD-1.8/ESP32-S3-Knob-Touch-LCD-1.8-Demo.zip
unzip ESP32-S3-Knob-Touch-LCD-1.8-Demo.zip
```

### Copy libraries to your Arduino IDE:

```text
cp -r ~/ESP32-S3-Knob-Touch-LCD-1.8-Demo/Arduino/libraries/* ~/Arduino/libraries/
```

### Dependencies for the .ino - please copy into your Arduino Project folder: 

```text
cp ~/ESP32-S3-Knob-Touch-LCD-1.8-Demo/Arduino/examples/04_Encoder_Test/bidi_switch_knob.c ~/Arduino/waveshare_knob_squeezeclient
cp ~/ESP32-S3-Knob-Touch-LCD-1.8-Demo/Arduino/examples/04_Encoder_Test/bidi_switch_knob.h ~/Arduino/waveshare_knob_squeezeclient
cp ~/ESP32-S3-Knob-Touch-LCD-1.8-Demo/Arduino/examples/08_LVGL_Test/* ~/Arduino/waveshare_knob_squeezeclient
rm ~/Arduino/waveshare_knob_squeezeclient/08_LVGL_Test.ino
```

### Remove demo picture fron lcd_bsp.c

```text
sed -i '286s|lv_demo_widgets();|//lv_demo_widgets();|' ~/Arduino/waveshare_knob_squeezeclient/lcd_bsp.c
```

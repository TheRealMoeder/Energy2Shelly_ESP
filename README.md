# Energy2Shelly_ESP

[![CI](https://github.com/TheRealMoeder/Energy2Shelly_ESP/actions/workflows/main.yml/badge.svg)](https://github.com/TheRealMoeder/Energy2Shelly_ESP/actions/workflows/main.yml)

### Getting started
This is a Shelly Pro 3EM Emulator running on ESP8266 or ESP32 using various input sources for power data.<br>
This can be used for zero feed-in with Hoymiles MS-A2, Growatt NOAH/NEXA and Marstek Venus (testers needed!).

Kudos to @sdeigms excellent work at https://github.com/sdeigm/uni-meter which made this port easily possible.<br>
SMA Multicast code is based on https://www.mikrocontroller.net/topic/559607


# Installation
## Option 1: Compile yourself
Compile and flash for your microcontroller using [PlatformIO](https://platformio.org/)
## Option 2: Flash pre-compiled binary via browser 
Connect your ESP to your PC using USB and follow the instructions on the [webflasher](https://therealmoeder.github.io/Energy2Shelly_ESP/)
  
![webflasher](./screenshots/screenshot_08.png)
  > [!NOTE]
  > If you have trouble connecting to your ESP32-S3 or C3, hold BOOT and press RESET once before starting webflasher.
 
### Reconfiguration & Software Updates
After a successful initial setup, **Energy2Shelly no longer runs in Access Point (AP) mode**. You do not need to connect to a temporary Wi-Fi network anymore. Instead, the device is now available **locally within your home network**.


> 💡 **Tip:** If the page does not appear or shows an error after the reboot, **refresh/reload your browser**  to force a clean reconnect.


## Option 3: OTA
You can download new firmwares from the homepage to your computer and perform with **update** an OTA update.

## Option 4: Factory reset, if everything went wrong
Press 5 times reset button of the device within 60s. This will erase all configs and reboots in a fresh setup


# Configuration
#### 1. Power device and wait for a hotspot named "Energy2Shelly"
#### 2. Connect to that hotspot
#### 3. Enter wifi data using the captive portal or by opening http://192.168.4.1/
Click on **Configure Parameters** and a list of local available networks is presented. If the correct one is not in the list, go back to home page and enter configure parameters again. Chose a network and enter the password. Device needs a reset.

![wifi](./screenshots/screenshot_10.png)

#### 4. Check if your device is visible in the WLAN. <code>http://IP-address</code><br>
You can find the IP number in your router homepage or use **Scan Device IP** buttom from the [webflasher](https://therealmoeder.github.io/Energy2Shelly_ESP/). The guessed local subnetwork will be shown. If it is not properly detected, change the IP subnetwork to your needs. Then press **Scan local IPs**

![scan](./screenshots/screenshot_09.png)

Chose the new avaible device, press **Open**

If **Scan Device IP** is not working properly it is very likely some security settings are causing it. Download [scan.html](https://therealmoeder.github.io/Energy2Shelly_ESP/scan.html) and store it on your local drive. Open from your local drive.

#### 5. go to configuration page and enter the detailed configuration.

The device will ask for user and password. Default: empty. In configuration you can set a password. User name is not used; let it empty.

  #### The following options are available:
  - <code>MQTT</code>
    - Server IP, port, username, password and topic
    - Power values on the MQTT topic are expected in JSON format. The are multiple fields to define available values using a JSON Path-style syntax.
      You can also select between monophase and triphase power data.<br>
      
      example (monophase profile):
        - Total power JSON path -> <code>ENERGY.Power</code> for <code>{"ENERGY":{"Power":9.99}}</code><br>
        - Phase 1 power JSON path -> "no definition" <br>
        - Phase 2 power JSON path -> "no definition" <br>
        - Phase 3 power JSON path -> "no definition" <br>
        - Energy from grid JSON path -> <code>ENERGY.Consumption</code> for <code>{"ENERGY":{"Consumption":77}}</code><br>
        - Energy to grid JSON path ->  <code>ENERGY.Production</code> for  <code>{"ENERGY":{"Production":33}}</code><br>
              -> Energy2Shelly_ESP responds to <br><code>{"ENERGY":{"Power": 9.99,"Consumption":77,"Production":33}}</code><br>

      example (triphase profile):
        - Total power JSON path -> <code>ENERGY.Power</code> for <code>{"ENERGY":{"Power":7.3}}</code><br>
        - Phase 1 power JSON path -> <code>ENERGY.Pow1</code> for <code>{"ENERGY":{"Pow1":98}}</code><br>
        - Phase 2 power JSON path -> <code>ENERGY.Pow2</code> for <code>{"ENERGY":{"Pow2":196}}</code><br>
        - Phase 3 power JSON path -> <code>ENERGY.Pow3</code> for <code>{"ENERGY":{"Pow3":294}}</code><br>
        - Energy from grid JSON path -> <code>ENERGY.Consumption</code> for <code>{"ENERGY":{"Consumption":98}}</code>
        - Energy to grid JSON path ->  <code>ENERGY.Production</code> for  <code>{"ENERGY":{"Production":131}}</code><br>
              -> Energy2Shelly_ESP responds to <br><code>{"ENERGY":{"Power":7.3,"Pow1":98,"Pow2":196,"Pow3":294,"Consumption":98,"Production":131}}</code><br>
        
  - <code>SMA</code>
    - SMA Energy Meter or Home Manager UDP multicast data
    - if you have multiple SMA energy meters you can optionally provide the serial number of the source you want to use in the configuration options
  - <code>SHRDZM</code>
    - SHRDZM smart meter interface (common in Austria) with UDP unicast data
    - please enable UDP broadcasts to the IP of the ESP and port 9522 within SHRDZM
  - <code>HTTP</code>
    - a generic HTTP input
    - enter a query URL in the second parameter field which delivers JSON data and define at least the JSON Path for total power.
    - for full details on JSONPath configuration, check the section on MQTT above.<br>
  - <code>SUNSPEC</code>
    - generic SUNSPEC register data polling via Modbus TCP
    - you can setup host ip of Modbus device (e.g. Kostal Smart energy meter)
    - Modbus TCP port (usually 502)
    - Modbus Device ID of the unit ID (71 for KSEM)
  - <code>TIBBERPULSE</code>
    - Parses SML data from your Tibber Pulse IR locally using the [sml_parser](https://github.com/olliiiver/sml_parser) ESP library. This is a great option if you want to use Tibber Pulse data for zero feed-in with Hoymiles MS-A2, Growatt NOAH/NEXA, TSUN DCU2000lite or Marstek Venus inverters/batteries.
    - Follow [these](https://github.com/marq24/ha-tibber-pulse-local#tibber-pulse-ir-local) instructions to access your Tibber Pulse/Bridge data locally.
    - Provide the `IP address / hostname` and `port` of the WebSocket API, the `node id` of your Pulse IR in the Bridge configuration, plus `username` and `password` of your Tibber Bridge, in the configuration options so Energy2Shelly_ESP can connect and receive power data.
    - The parser automatically extracts `total power`, `phase power` and `energy from/to the grid` from the WebSocket API data stream and makes it available for the Shelly Pro 3EM Emulator.
    - The following power meters are confirmed to work:
      - **EMH EHZB**
      - **eBZ DD3**
      - **Iskra MT631**
      - **EMH EHZ**
      - **EasyMeter ESY11**
    - Most power meters with SML output should work out of the box. If you encounter an error, please open an issue with your meter's model and a sample data log.
  - <code>SMLSERIAL</code>
    - Reads SML data directly from an IR reading head (e.g. Hichi IR TTL, bitShake SmartMeterReader-UART) wired to a UART pin of the ESP, no WiFi bridge needed.
    - Wiring: reading head `VCC` -> `3V3`, `GND` -> `GND`, reading head `TX` -> configured `RX GPIO` of the ESP. The TX line of the ESP is not used.
    - Configuration: `RX GPIO` (default 20 on ESP32-C3, 16 on ESP32, 18 on ESP32-S3, 13/D7 on ESP8266), `Baud rate` (usually 9600) and `Invert RX signal` (usually false).
    - GPIO20 on the ESP32-C3 is only free on boards with native USB and no USB-UART chip (e.g. ESP32-C3 SuperMini). On boards like the ESP32-C3-DevKitM-1 GPIO20 is driven by the USB-UART chip, use another pin such as 4 or 10 there. Flash and USB pins are rejected.
    - Energy counters are only published if the meter sends them. Telegrams without a power value publish 0 W and are reported in the console (enter the meter PIN / enable extended data).
    - Same OBIS values as <code>TIBBERPULSE</code>: `1.8.0`, `2.8.0`, `16.7.0` and, if available, `36.7.0`/`56.7.0`/`76.7.0` for the phases. Many meters only send the current power after the PIN has been entered at the meter.
    - If the meter sends them, voltage (`32.7.0`/`52.7.0`/`72.7.0`), current (`31.7.0`/`51.7.0`/`71.7.0`), apparent power (`29.7.0`/`49.7.0`/`69.7.0`) and frequency (`14.7.0`) are used as well (also for <code>TIBBERPULSE</code>). Missing values keep the defaults (230 V, 50 Hz, current and apparent power derived from the active power).
    - The console shows a hex dump of the first received bytes and statistics every 30s, which helps to find wrong baud rate or invert settings.
    - On ESP32 a hardware UART (`Serial1`) is used, on ESP8266 SoftwareSerial. A reboot is required after changing the settings.
  - <code>Marstek CT002/003</code>
    - Enter CT IP adress
    - Enter CT MAC adress. Note: It is not the WiFi MAC adress. You must use your Marstek App and readout the MAC from device.
      Lower cases only, without ":"
    - Have a look at doc/Energy2Shelly_Marstek_CT00X.md

  #### Here are some sample generic HTTP query paths for common devices:
  - Fronius: <code>http://IP-address/solar_api/v1/GetMeterRealtimeData.cgi?Scope=System</code>
  - Tasmota devices: <code>http://IP-address/cm?cmnd=status%2010</code>
  - ioBroker datapoints: <code>http://IP-address:8082/getBulk/smartmeter.0.1-0:1_8_0__255.value,smartmeter.0.1-0:2_8_0__255.value,smartmeter.0.1-0:16_7_0__255.value/?json</code>
  
  The Shelly ID defaults to the ESP's MAC address, you may change this if you want to substitute an existing uni-meter configuration without reconnecting the battery to a new shelly device.
  
  #### Power offset option:
  - This option allows a positive or negative value to be added to the emulated Shelly's output data
  
  #### How the <code>phase_number</code> option can be used:
  - If you have a monophase setup, set <code>phase_number</code> to <code>1</code>. This asigns all power and energy data to phase 1.
  - If you have a triphase setup, set <code>phase_number</code> to <code>3</code>. This distributes power and energy data across all three phases.
  
  > [!NOTE]
  > This option controls how energy2shelly firmware outputs energy data, it does not change the input data. So if you have a triphase setup but want to assign all data to phase 1, set <code>phase_number</code> to <code>1</code>. The TRIPAHSE option in JSONPATH settings only controls how the firmware reads the input data, not how it outputs this data.

  #### don't forget to save the new settings. Some of the settings come into effect immediately, some of them need a reboot.

#### 6. reboot / power on/off the device or press the reset button
#### 7. Check the current power data at <code>http://IP-address</code><br>
- [ ] \(Optional) <code>http://IP-address/status</code><br>
- [ ] \(Optional) If you want to reset you Wifi-Configuration  go to <code>http://IP-address/reset</code> and reconnect to the Energy2Shelly hotspot.

#### 8. Check debug output at <code>http://IP-address/console</code><br>
- you can enable/disable autoscroll, save text data and clear console

#### 9. Or monitor the power consumption over time at <code>http://IP-address/plot</code><br>

# Currently supported microcontrollers
* ESP32-C3
* ESP32-S3 (>=4MByte Flash)
* ESP32-S3-N8 (>=8MByte Flash)
* ESP32
* ESP8266

# You found a bug
First, sorry. This software is not perfect.
1. Open an issue
- With helpful title - use descriptive keywords in the title and body so others can find your bug (avoiding duplicates).
- Which branch, what microcontroller, what setup
- Steps to reproduce the problem, with actual vs. expected results
- If you find a bug in our code, post the files and the lines.
2. Open a PR 😻
- Explain in detail your changes
- Ask for a review

# some screenshots from project
  ![wifi](./screenshots/screenshot_01.png)

  ### Settings
  ![settings](./screenshots/screenshot_02.png)
  ![settings](./screenshots/screenshot_03.png)

  ### main page <code>http://IP-address</code>
  ![main](./screenshots/screenshot_04.png)

  ### status page <code>http://IP-address/status</code>
  ![status](./screenshots/screenshot_05.png)

  ### console page <code>http://IP-address/console</code>
  ![console](./screenshots/screenshot_06.png)


  > [!NOTE]
  > Images may vary depending on the version. We always try to be up to date.

# Marstek CT & Energy2Shelly Integration: Setup & Findings

## 1. Initial Configuration
* **Retrieve the CT MAC Address.** Check the Marstek app to find the MAC address of your Current Transformer (CT). **Do not** use the standard Wi-Fi MAC address shown in your router.
* **Find and Reserve the IP Address.** Check your router's client list to locate the CT's IP address. Configure your router (via DHCP reservation) to always assign the same static IP address to the CT.
* **Apply Network Settings.** Enter both the CT MAC address and its static IP address into the Energy2Shelly configuration page.
* **Configure the RPC Port.** Select port `1010` for Shelly UDP-RPC calls.

## 2. Polling Intervals & Stability
* **Set Polling Interval.** Configure your desired polling interval and monitor the web console output for timeouts.
* **ESP8266 Performance.** A polling interval of `600ms` generally works well on an ESP8266.
* **Handling Timeouts.** If timeouts appear in the web console, enable the **"WiFi always hot"** option on the configuration page. Additionally, consider increasing the polling interval (e.g., to `3000ms` or `10000ms`) to relieve load on the CT and stabilize communication.
* **Automatic Wi-Fi Handling.** Note that Energy2Shelly automatically forces "hot Wi-Fi" while a UDP request for the `CT00X` is pending, and reverts to your configured setting afterward.

## 3. Observations & Best Practices
* **CT Polling Limitations.** The Marstek CT is not always stable under high polling frequencies and may switch to an "Off" state—especially when multiple devices request meter values simultaneously.
  * *Example:* A single Venus E3.0 polls every `1200ms`. With three units running unsynchronized, the average polling rate drops to `400ms`, which can result in request bursts just milliseconds apart.
* **Sporadic Timeouts.** If you still have issues, check and allow internet/cloud connection of the CT by the router.
* **Connection Drops & Packet Collisions.** Even three batteries polling directly can cause the CT to drop connections due to packet collisions. While the CT still responds to ICMP ping requests, the application layer backs off and stops returning meter data. If requests are paused, the application layer eventually recovers on its own and accepts queries again. However, under continuous, unrestricted polling, this recovery can sometimes take hours.
* **Phase Assignment Loss & Mislearning.** When batteries lose connection to the CT, they lose their assigned phase and automatically initiate a phase re-learning process once the connection is restored. If e.g. 3 batteries are running simultaneously, overlapping re-learning windows can cause them to detect and lock onto the wrong phase.
* **Recommended Architecture (Best Practice).** Make **Energy2Shelly the sole device** polling the Marstek CT and ensure it runs continuously as a proxy. Configure all Marstek batteries to connect to the emulated **Shelly Pro 3EM** provided by Energy2Shelly instead. Because connection drops are eliminated, phase detection remains permanently stable.


## 4. Roadmap / To-Do
* **IP-Based Phase Isolation (Power Outage Recovery):** Add an option on the configuration page to map battery IP addresses to specific phases. When a battery makes an RPC call, Energy2Shelly will only return the actual wattage for that battery's assigned phase while reporting `0 W` for the remaining two phases. This guarantees reliable phase detection if the entire system has to reboot simultaneously after a power outage and/or has lost assigned phase for any other reason.

## ⚠️ Hardware & Thermal Disclaimer
* **Thermal Management.** High-frequency polling and/or enabling the "WiFi always hot" feature can significantly increase CPU core temperatures on your microcontroller.
* **Cooling Recommendation.** Ensure proper thermal dissipation. Attaching cost-effective, self-adhesive aluminum or copper heat sinks to the chip is strongly recommended and typically sufficient to prevent overheating.

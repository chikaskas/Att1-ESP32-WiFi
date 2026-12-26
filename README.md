# Att1: ESP32 USB-WiFi Raw-TX-RX

## Intro

ESP32 enabled raw WiFi RX (promiscuous mode) and TX (packet injection) bridge.
Briefly, it is firmware that makes an ESP32 based devboard:
    - Hear (receive) almost all ESP32-supported 2.4GHz WiFi frames (802.11b/g/n) on the channel it is tuned to in that moment
    - And return it over the USB virtual serial pretty much as-is* for most frames using the [protocol](./docs/PROTOCOL.md).
    - Accept raw ESP32-supported 2.4GHz WiFi frames (802.11b/g/n) from the USB virtual serial connection using the [protocol](./docs/PROTOCOL.md).
    - And air (transmit) the frame pretty much as-is over WiFi
Turning an ESP32 devboard into a potential replacement for USB-WiFi adapter in some cases like WiFi related cyber-security learning. This project only provides the peripheral-side firmware and related host-side scripts and defines the communication protocol, the user still has to script whatever they want to send/receive or do with the peripheral (the ESP32-based devboard) themself. But that partial solution was the entire reason I made the project, more on that under.

*long frames may be stripped and other smaller changes to the frame may be made, more on that in the [protocol](./docs/PROTOCOL.md).

## Why I made this

Similar-looking ESP32 WiFi "hacking" solutions have their own UI for their specific or general purpose. However, this project allows the user to build the host-side program themself with the UI for the purpose they want without having to make the firmware as well. So instead of building the features into the firmware, a scanning feature for example, the user can script the host device (like a laptop) to send channel-switching commands and receive the frames forwarded by the ESP peripheral to make the scan report. I made this because I found myself needing different features and custom scripts that would be much easier to vibe-code because this firmware an protocol was the hard part that the AIs kept messing up and it was inefficient to build everything ground-up for different scripts.

## Recommended usage

As mentioned before, this project does not provide a full solution complete with UI, it only provides the firmware and defines the protocol to communicate with it along with some example host-side scripts that use that protocol. A typical use case of this that I can see is that someone feed this repo into an AI and ask it to write a custom host-side script that does whatever they want it to (this is my own use case). Another case I can imagine is that someone (human) reads the [protocol](./docs/PROTOCOL.md), some example host-side python [scripts](./host) that were used to test this, and potentially even the [firmware](./main/main.c) itself to write the host-side software themself.

## Current board support

As of now, it has only been made for and tested in my **ESP32-WROVER ✅** devboard (used 1 MB PSRAM). I want to make it work well on an **ESP32-C3 ❌** SuperMini because it is one of the cheapest ESP32. The reason it is not yet supported is due to shortage of RAM and its single-core architecture.

## AI use

Almost all of the code-writing was done by `DeepSeek V4.1 Flash 1214 Free` provided by OpenCode (free tier), to read what I have done and what AI has done, read under. This entire README was written by me (exept for any fact-checking the AI will do). The [README](./AI_gened_README.md) Deepseek generated is linked.

## How this project was made

The idea of turning an ESP32 into a raw USB-WiFi bridge came to me when I was struggling to vibecode the full solution for my multiple specific raw WiFi needs. Then I thought of and typed up a small protocol to prompt an AI. I then gave it to multiple consumer-LLMs like Gemini, Claude, ChatGPT and Deepseek which found issues and improvements to the protocol. Then I got Deepseek to write up the full refined protocol and tried to get it to code the firmware but it was inefficient so then I tried ChatGPT. ChatGPT was also inefficient so I then used Deepseek Flash in Opencode to do it. I then back-and-forth with the AI to make firmware-architecture decisions like using PSRAM and having a double-buffer system to not block the promiscuous-callback function when writing to external PSRAM as the internal DRAM was much faster. Then it tested the RX and TX capabilities in a real typical urban environment which revealed flaws like the callback function not transferring control frames the RX_IN buffer being full during bursts causing frame-drop. After some more back-and-forth and understanding the situation, I suggested some edits like changing the type of buffer from static slots to a fixed size buffer but variable lenght frame storage. Then we tested some deauthentication and EAPOL frame capture and cracking to simulate what a potential use case of this may be.
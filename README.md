# ESP32 Manchester LED Frame Decoder

This project is an ESP32-based decoder for a Manchester-encoded LED frame signal. It captures signal edges from a comparator input, detects the preamble and start delimiter, decodes the packet payload, and renders the resulting RGB frame data to a LED grid.

The decoder is designed for a "Tape Thingy" style signal stream made of repeated packets:

- silence between packets
- `0x55` preamble bytes for timing calibration
- `0xD5` start delimiter
- frame payload bits
- silence/reset before the next packet

## What It Does

- Captures signal transitions on ESP32 GPIO27 using an interrupt.
- Buffers edge timing events in a ring buffer.
- Runs capture and decoding on separate ESP32 cores.
- Uses the preamble to estimate Manchester bit timing.
- Detects the structural break from the alternating preamble into the `0xD5` delimiter.
- Parses payloads into RGB LED frames.
- Supports direct RGB frames and indexed palette frames.
- Outputs decoded frames either to a NeoPixel matrix or to Serial for debugging.

## Frame Format

Each packet begins with a frame header:

- width byte
- height byte
- bits-per-pixel byte

Width or height value `0` is treated as `1`.

When `bpp` is `0`, frames are direct RGB data with three bytes per pixel: red, green, and blue.

When `bpp` is `1..8`, frames are indexed-color data:

- the initial palette contains `2^bpp` RGB entries
- each frame starts with a palette-change bit
- if the bit is set, palette updates follow before pixel data
- pixel indexes are packed MSB-first without padding between frames

## Hardware

Default hardware configuration:

- comparator output connected to ESP32 GPIO27
- NeoPixel data output on GPIO12
- 16x16 LED matrix
- column-major serpentine LED layout

The comparator output must be 0 to 3.3 V, and the comparator ground must be connected to ESP32 ground.

## Output Modes

The active LED output driver is selected in `Config.h`.

- `LED_OUTPUT_DRIVER_NEOPIXEL` renders decoded frames to an Adafruit NeoPixel-compatible LED matrix.
- `LED_OUTPUT_DRIVER_SERIAL` prints decoded frame information over Serial for debugging.

Serial debug output can print either the frame number only or a full text dump of each decoded frame.

## Project Structure

- `decoder.ino` sets up Serial, LED output, Wi-Fi/Bluetooth shutdown, and the two FreeRTOS tasks.
- `CaptureTask.*` captures signal edges from the input pin.
- `EdgeRingBuffer.*` stores captured edge events between ISR/capture and decoder code.
- `ManchesterPacketDecoder.*` performs timing-based Manchester decoding and packet boundary detection.
- `LedProtocolParser.*` parses decoded payload bits into LED frame data.
- `LedFrameGrid.*` stores the current decoded RGB frame.
- `LedDriver.*`, `LedNeoPixelDriver.*`, and `LedSerialDriver.*` render or report decoded frames.
- `encoder/` and `encoder-video/` contain browser-side tools/assets used to generate or test encoded input streams.

## Current Status

This is an experimental decoder focused on reliable signal ingestion, packet alignment, and LED frame rendering on ESP32. The current implementation is tuned around the observed `0x55` preamble and MSB-first `0xD5` delimiter behavior documented in `decoder.ino`.


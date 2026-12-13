# altiguard

A lightweight, zero-dependency **C99** library for barometric altitude filtering, multi-sample apogee detection, and compact CRC-8 telemetry framing—designed for microcontrollers (AVR/Arduino, STM32, ESP32) and embedded avionics prototypes.

## Features

- **Zero heap allocation:** Uses fixed-size structs suitable for constrained MCUs.
- **EMA Altitude Filtering:** Smooths noisy barometric pressure readings before state evaluation.
- **Deterministic Apogee State Machine:** Transitions safely through `PAD -> ASCENT -> APOGEE -> DESCENT` with configurable confirmation samples to prevent false triggers from sensor spikes.
- **Portable Binary Telemetry Framing:** Little-endian manual serialization (`14 bytes`) with sync header (`0xAA 0x55`) and `CRC-8` integrity verification.

## Quick Start

### Build & Run Unit Tests
```bash
make test

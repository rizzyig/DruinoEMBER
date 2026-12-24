# DuinoEMBER Engine

**An experimental 3D game engine powered by an Arduino Uno.**

DuinoEMBER explores how far a resource-constrained 8-bit microcontroller can be pushed beyond conventional embedded applications, running interactive games with real-time rendering, artificial intelligence, physics, audio and physical hardware interaction.

The project is built around a simple question:

> How much of a modern game engine can we fit inside a 16 MHz microcontroller with only 2 KB of RAM?

## Project Status

- **Engine:** Experimental
- **First game:** The Forbidden House
- **Stable version:** P0.5.0
- **Experimental version:** P0.5.2
- **Platform:** Arduino Uno + Web Serial browser
- **Development:** Active research and experimentation

## Hardware Specifications

| Component | Specification |
|---|---|
| Microcontroller | ATmega328P |
| Architecture | 8-bit AVR |
| Clock speed | 16 MHz |
| Flash memory | 32 KB |
| Usable program storage | 32,256 bytes |
| SRAM | 2 KB |
| EEPROM | 1 KB |
| Communication | UART |
| Serial baud rate | 250,000 |
| External GPU | None |
| External RAM | None |

## Engine Philosophy

DuinoEMBER follows a microcontroller-first architecture.

The Arduino is responsible for authoritative gameplay, simulation, geometry calculations and hardware control. The browser acts primarily as a presentation and input layer.

The long-term objective is to move progressively more rendering responsibilities onto microcontrollers, eventually allowing the browser to function as a simple display terminal.

## System Architecture

```text
                  PLAYER INPUT
                       |
                       v
              +-----------------+
              |     Browser     |
              +-----------------+
                       |
                 Binary UART
                       |
                       v
              +-----------------+
              |   Arduino Uno   |
              |                 |
              | Game Simulation |
              | AI & Navigation |
              | Physics         |
              | Raycasting      |
              | Geometry        |
              | Audio Engine    |
              | Hardware I/O    |
              +-----------------+
                       |
              Compressed Geometry
                       |
                       v
              +-----------------+
              | Browser Renderer|
              | Textures        |
              | Lighting        |
              | HUD             |
              | Display         |
              +-----------------+
```

## Engine Features

### Rendering Engine

- Fixed-point raycasting
- 48 primary rendering rays
- Layered geometry
- Furniture depth occlusion
- Perspective-correct texture interpolation
- Multi-floor rendering
- Adjacent-floor portal rendering
- Procedural textures and mipmapping
- Distance-based fog
- Flashlight effects
- Polygon projection for menus and cutscenes
- Experimental multi-part 3D furniture geometry
- Cached geometry rendering

### Simulation Engine

- Fixed 50 Hz simulation
- Player movement and collision detection
- Continuous staircase traversal
- Multiple interconnected floors
- Inventory management
- Stamina system
- Noise propagation
- Environmental interactions
- Flashlight battery management
- Escape objectives
- Game-state management

### Artificial Intelligence

The engine includes an autonomous enemy controlled entirely by the Arduino.

AI capabilities include:

- Patrol behavior
- Player detection
- Line-of-sight checks
- Noise investigation
- Chase behavior
- Search behavior
- Multi-floor navigation
- Pathfinding
- Hiding-place detection

### Audio Engine

All game audio is generated directly by the Arduino.

- Dedicated Timer2 audio driver
- Passive piezo buzzer output
- Nonblocking audio playback
- Original title music
- Exploration soundtrack
- Chase soundtrack
- Dynamic heartbeat
- Interaction sound effects

The browser does not generate game audio.

### Hardware Integration

DuinoEMBER integrates physical electronics directly into gameplay.

| Hardware | Purpose |
|---|---|
| Arduino Uno | Main processing unit |
| LCD 1602 | Physical status display |
| RGB LED | Enemy proximity and alerts |
| Passive buzzer | Music and sound effects |
| S8050 transistor | Buzzer driver |
| Push buttons | Physical gameplay interactions |
| Potentiometer | Physical lock-picking mechanic |
| IR sensor | Reaction-based interactions |
| HC-SR04 | Physical proximity challenges |

## Communication Protocol

The engine uses a custom binary communication protocol over UART.

Features include:

- CRC validation
- Lossless geometry compression
- Cached-frame packets
- Compact input packets
- Full-frame recovery
- Packet sequence tracking
- Communication error detection
- Adaptive rendering budgets
- Performance telemetry

The protocol is designed to minimize bandwidth consumption while maintaining responsive gameplay.

## Memory and Performance Optimizations

Working within 2 KB of SRAM requires careful resource management.

Optimization techniques include:

- Fixed-point arithmetic
- PROGMEM storage
- Compact binary data structures
- Shared packet buffers
- Reduced global memory allocation
- Cached geometry
- Integer-based CRC calculations
- Direct hardware register access
- Nonblocking sensor processing
- Optimized raycasting
- Geometry compression
- Reduced LCD updates
- Compile-time memory checks

## Performance Benchmarks

The following results were recorded on physical Arduino Uno hardware.

| Metric | Stable P0.5.0 | Experimental P0.5.2 |
|---|---:|---:|
| Flash usage | 30,278 B | 31,474 B |
| Global SRAM usage | 1,327 B | 1,325 B |
| Available flash | 1,978 B | 782 B |
| Minimum sampled runtime SRAM | 642 B | 641 B |
| Average packet rate | 24.98/s | 23.80/s |
| Simulation frequency | 50.02 Hz | 50.00 Hz |
| Mean primary raycasting | 10.618 ms | 20.962 ms |
| CRC errors | 0 | 0 |
| Missing frames | 0 | 0 |
| Missed simulation ticks | 0 | 0 |

These measurements represent individual gameplay recordings rather than identical controlled benchmark routes.

## First Game: The Forbidden House

The Forbidden House is a first-person survival horror game built using DuinoEMBER.

The player must explore a multi-floor house, collect items, avoid an autonomous enemy and discover an escape route.

### Gameplay Features

- Five accessible levels, including a rooftop terrace
- Indoor and outdoor environments
- Autonomous enemy
- Multiple escape routes
- Collectible items
- Physical lock-picking
- Ultrasonic proximity challenges
- Hiding mechanics
- Throwable distractions
- Limited flashlight
- Stamina management
- Interactive doors
- Dynamic heartbeat
- Opening cutscene
- Main menu and settings
- Win and loss conditions

## Getting Started

### Requirements

- Arduino Uno or compatible ATmega328P board
- USB data cable
- Arduino IDE
- LiquidCrystal library
- Chromium-based browser with Web Serial support
- Appropriate external hardware for physical gameplay features

### Installation

1. Download the repository.
2. Open the stable Forbidden House Arduino sketch.
3. Select Arduino Uno in the Arduino IDE.
4. Select the appropriate serial port.
5. Compile and upload the firmware.
6. Close the Arduino Serial Monitor.
7. Open the matching HTML file in a compatible browser.
8. Connect to the Arduino using the browser interface.
9. Start the game.

Always use matching Arduino firmware and browser versions. Experimental versions may introduce incompatible protocol changes.

## Experimental 3D Geometry

P0.5.2 introduces a multi-part table constructed from geometric components instead of a flat decorative sprite.

This experiment demonstrates the possibility of more detailed furniture geometry on an 8-bit microcontroller.

However, the current intersection algorithm introduces a significant rendering cost when approaching the table, with peak rendering times exceeding 50 ms.

Further development of detailed geometry is planned for the ESP32 platform.

## Known Limitations

- Extremely limited flash and SRAM
- Low raycasting resolution
- Visible distant geometry quantization
- Browser-side texture rasterization
- Simplified lighting and physics
- Limited audio fidelity from a passive buzzer
- Performance degradation near experimental 3D geometry
- No general-purpose polygon mesh renderer during gameplay
- Engine components are currently integrated into the game firmware rather than packaged as an independent reusable library

These limitations are part of the project's experimental nature.

## Future Roadmap

### Arduino Uno

- Further memory optimization
- Reusable engine modules
- Polygon-based flight simulator
- Additional hardware-driven games

### ESP32

- Dual-microcontroller architecture
- Higher rendering resolution
- Improved 3D geometry
- Microcontroller-side texture rendering
- Dynamic lighting
- Animated objects
- Framebuffer rendering
- Wi-Fi-based communication
- Standalone display support

### Future Architecture

```text
Arduino Uno
    |
    | Gameplay, AI, physics,
    | sensors and audio
    |
    v
ESP32
    |
    | Rendering, textures,
    | lighting and framebuffer
    |
    v
Display / Browser
```

This architecture is planned and has not yet been implemented.

## Project Goals

DuinoEMBER is not intended to compete with Unity, Unreal Engine or other conventional game engines.

Its purpose is to explore:

- Embedded game development
- Software rendering
- Low-level programming
- Resource-constrained computing
- Real-time systems
- Hardware-software integration
- Efficient communication protocols
- Microcontroller-based entertainment systems

## Development

Developed through iterative experimentation, hardware testing, performance profiling and AI-assisted programming.

Every major optimization is evaluated against real hardware measurements wherever possible.

## License

See the repository's license information for usage and redistribution terms.

---

**DuinoEMBER — Exploring the limits of embedded gaming.**

*16 MHz. 2 KB RAM. A world to explore.*
Yes, I admit that AI has been used in this project, and I believe that it is for the good of it.
## Open Source Philosophy

DuinoEMBER is a freely available, AI-assisted experimental game engine created out of curiosity and a passion for embedded computing.

Everyone is welcome to use, modify, distribute, improve and build upon this project, including for commercial purposes, under the MIT License.

### Credits

- **Rizzy** — Project conception, hardware integration, testing and development direction.
- **ChatGPT** — AI-assisted programming, engine architecture, optimization and documentation.
- **Google Gemini** — Additional technical analysis and optimization suggestions.

This project is intended to encourage experimentation, learning and collaboration rather than restrict innovation.

If you build something using DuinoEMBER, acknowledging the original project is appreciated.

**Knowledge should be shared, not locked away.**


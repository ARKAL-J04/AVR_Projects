# AVR RS-485 / Modbus RTU Control Network

**Bare-metal embedded C firmware for a three-node serial network with remote relay actuation and temperature monitoring.**

![Platform](https://img.shields.io/badge/MCU-ATmega32%20%7C%20ATmega8-315B83) ![Language](https://img.shields.io/badge/Language-Embedded%20C-00599C) ![Protocol](https://img.shields.io/badge/Protocol-Modbus%20RTU-167C80) ![Simulation](https://img.shields.io/badge/Simulation-Proteus-6C4AB6)

> Individual hands-on embedded systems training project | GARD Technical Complex | 2025–2026

| Network | Remote I/O | Serial interface | MCU clock |
| :---: | :---: | :---: | :---: |
| 1 master + 2 addressed nodes | 4 relays + 2 LM35 sensors | 9,600 bps, 8N1 | 8 MHz |

![Proteus simulation showing node selection, relay control and temperature readout](docs/proteus-demo.png)

*Original simulation screenshot: the virtual terminal shows relay commands, a 27 °C reading, and selection and control of node 2.*

## 1. Overview

This project implements a centralized command interface for distributed embedded I/O. An ATmega32 master accepts human-readable terminal commands and translates them into binary Modbus RTU requests over a shared half-duplex RS-485 bus. Two ATmega8 slave nodes independently control local relays and return an LM35 temperature measurement.

The firmware uses direct AVR register access, an interrupt-driven receive path on the slave nodes, a software UART on the master, and a CRC-16 routine for frame integrity. It is implemented in CodeVisionAVR C, with the complete circuit modeled in Proteus.

## 2. System architecture

```mermaid
flowchart LR
    T[Virtual terminal] <-->|Hardware USART| M[ATmega32 master]
    M <-->|Software UART| X[MAX487]
    X <-->|RS-485 A/B| B[Shared bus]
    B <--> X1[MAX487]
    B <--> X2[MAX487]
    X1 <-->|Hardware USART| N1[ATmega8 node 1]
    X2 <-->|Hardware USART| N2[ATmega8 node 2]
    S1[LM35] -->|ADC0| N1
    S2[LM35] -->|ADC0| N2
    N1 --> R1[2 relay outputs]
    N2 --> R2[2 relay outputs]
```

| Component | Quantity | Role |
| --- | ---: | --- |
| ATmega32 | 1 | Command parser, Modbus master and serial interface |
| ATmega8 | 2 | Addressed slave firmware, ADC acquisition and relay control |
| MAX487 | 3 | Half-duplex differential RS-485 transceivers |
| LM35 | 2 | Analog temperature sensing, 10 mV/°C |
| 5 V relay | 4 | Remote switching outputs |
| BC547 + 1N4007 | 4 each | Transistor relay drivers and flyback diodes |
| LEDs + resistors | 4 | Visual relay-state indication |
| 120 Ω resistor | 1 shown | Bus termination in the supplied simulation |

The schematic also includes bus bias resistors and ADC reference capacitors. The circuit is a simulation prototype, not a production industrial wiring design.

### Pin assignments

| Signal | ATmega32 master | ATmega8 nodes |
| --- | --- | --- |
| Terminal RX / TX | PD0 / PD1 (hardware USART) | — |
| RS-485 TX / RX | PB0 / PB1 (software UART) | PD1 / PD0 (hardware USART) |
| RS-485 direction (DE and active-low RE) | PB2 | PD2 |
| Relay 1 / Relay 2 | — | PB0 / PB1 |
| LM35 analog input | — | PC0 / ADC0 |

## 3. Firmware design

### Master — ATmega32

- Reads terminal lines with character echo, backspace handling and case-insensitive command matching.
- Tracks the selected node (address 1 or 2) and generates Modbus requests.
- Implements a bit-banged 9,600-bps UART to keep the hardware USART available for the terminal.
- Controls transceiver direction, applies receive timeouts, checks response CRC, and prints status or errors.

[Master source code](firmware/AVR_Assignment_Final.c)

### Remote nodes — ATmega8

- Receive bytes through the USART RX interrupt into a 16-byte buffer.
- Use Timer0 overflow to detect approximately 4 ms of silence, signaling frame completion at the configured 8 MHz clock (prescaler 256, preload 131).
- Filter incoming requests by node address and CRC-16, then perform relay writes or temperature acquisition.
- Wait for UART transmission to complete before returning the transceiver to receive mode.
- Initialize both relay outputs to OFF.

[Node 1 firmware](firmware/ATmega8%20slaves/Slave%201/Slave_1.c) · [Node 2 firmware](firmware/ATmega8%20slaves/Slave%202/Slave_2.c)

The two slave programs are identical apart from their compile-time `SLAVE_ID` setting.

### Temperature acquisition

The ATmega8 uses its 10-bit ADC with the internal 2.56 V reference. With an ideal LM35 slope of 10 mV/°C, one ADC count corresponds nominally to 0.25 °C. The firmware returns an integer Celsius value using `(adc_val + 2) / 4`, which rounds to the nearest whole degree. No physical sensor calibration or accuracy characterization is included.

## 4. Modbus RTU interface

| Function | Address | Meaning |
| --- | --- | --- |
| `0x05` — Write Single Coil | `0x0000` | Relay 1 |
| `0x05` — Write Single Coil | `0x0001` | Relay 2 |
| `0x04` — Read Input Registers | `0x0000` | Temperature in integer °C (one register) |

Node IDs: `0x01`, `0x02`. Coil values: `0xFF00` (ON) and `0x0000` (OFF). CRC uses initial value `0xFFFF`, reflected polynomial `0xA001`, and low byte first on the wire. Requests are eight bytes; successful coil-write responses are eight bytes, and the temperature response is seven bytes.

```text
Coil write:  [ID] [05] [Address hi] [Address lo] [Value hi] [Value lo] [CRC lo] [CRC hi]
Read temp:   [ID] [04] [00] [00] [00] [01] [CRC lo] [CRC hi]
Temp reply:  [ID] [04] [02] [Temp hi] [Temp lo] [CRC lo] [CRC hi]
```

### Terminal command reference

| Command | Action |
| --- | --- |
| `node 1` / `node 2` | Select a remote node (`node1` and `node2` also accepted) |
| `relay-1 on` / `relay-1 off` | Enable or disable relay 1 on the selected node |
| `relay-2 on` / `relay-2 off` | Enable or disable relay 2 on the selected node |
| `temp?` / `temp` | Request the selected node's temperature |

Example sequence (the supplied screenshot documents the 27 °C readout and relay operation):

```text
Command: node 1
Node 1 Selected
Command: relay-2 on
Relay-2 is ON
Command: temp?
Temp : 27 C
Command: node 2
Node 2 Selected
Command: relay-1 on
Relay-1 is ON
```

## 5. Run the Proteus simulation

1. Download or clone this repository and preserve the folder structure.
2. Open [AVR_Assignment_Final.pdsprj](simulation/AVR_Assignment_Final.pdsprj) in Proteus Design Suite with AVR simulation support.
3. Open each MCU's properties and set its **Program File** to the corresponding supplied HEX image (the original project references files on its author's computer, so relinking is required). Set or verify each MCU clock at 8 MHz.

| Proteus device | Firmware image |
| --- | --- |
| U1 — ATmega32 master | [AVR_Assignment_Final.hex](firmware/Debug/Exe/AVR_Assignment_Final.hex) |
| U2 — ATmega8 node 1 | [Slave_1.hex](firmware/ATmega8%20slaves/Slave%201/Debug/Exe/Slave_1.hex) |
| U3 — ATmega8 node 2 | [Slave_2.hex](firmware/ATmega8%20slaves/Slave%202/Debug/Exe/Slave_2.hex) |

4. Check that the virtual terminal uses 9,600 baud, 8 data bits, no parity and one stop bit. Start the simulation.
5. Enter a node-selection command, switch each relay, and request temperature. Adjust the simulated LM35 temperature and repeat the query.

### Rebuild from source

The project settings identify CodeVisionAVR 3.14 Advanced. Open the `.prj` for each target, select the Debug build configuration, and compile. The included `.cproj` and `.atsln` files also preserve the original Atmel Studio integration metadata. The source uses CodeVision-specific headers, bit access and interrupt syntax, so it is not directly portable to avr-gcc without changes. Reassign the resulting HEX images in Proteus after rebuilding.

## 6. Validation and limitations

The supplied screenshot demonstrates interactive operation in Proteus. The included HEX files were checked for valid Intel HEX record checksums; the firmware was not recompiled or the simulation rerun during portfolio preparation.

- Implements a limited Modbus RTU subset, not a complete or certified Modbus stack. The slave does not implement exception responses or strict validation of every request field; the master checks address, function and CRC but does not compare every echoed coil-write field.
- Software UART timing and the nominal slave frame timeout depend on the configured clock and compiler behavior. Actual bus timing and electrical robustness require hardware tests.
- The ADC conversion assumes the nominal internal reference and LM35 transfer function; it is not a calibrated thermometer.
- Physical deployment would require appropriate driver/base-current design, termination at the physical bus ends, biasing, protection, power design and validation. The screenshot alone does not establish hardware testing of this network.

Suggested next steps: stricter protocol validation, timer-based serial timing, automated CRC and frame tests, and oscilloscope or logic-analyzer measurements on physical hardware.

## 7. Project files

```text
.
├── README.md
├── firmware/
│   ├── AVR_Assignment_Final.c       # ATmega32 master
│   ├── AVR_Assignment_Final.prj     # CodeVisionAVR project
│   ├── Debug/Exe/                   # Master HEX
│   └── ATmega8 slaves/
│       ├── Slave 1/                 # Node 1 source, settings and HEX
│       └── Slave 2/                 # Node 2 source, settings and HEX
├── simulation/
│   └── AVR_Assignment_Final.pdsprj  # Original Proteus schematic
└── docs/
    └── proteus-demo.png             # Original simulation screenshot
```

**Technologies:** Embedded C · AVR · ATmega32 · ATmega8 · USART · ADC · Timer interrupts · GPIO · RS-485 · Modbus RTU · CRC-16 · CodeVisionAVR · Proteus

**Author:** Arshia Kalantarian — [GitHub](https://github.com/ARKAL-J04)

This repository documents the AVR RS-485 training assignment. Other AVR/STM32 training exercises referenced in the broader CV entry are not included in the supplied project files.

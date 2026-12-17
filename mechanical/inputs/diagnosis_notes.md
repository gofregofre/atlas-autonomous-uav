> **Language:** **English** | [Català](ca/diagnosi_notes.md)

# Drone Analysis and Workshop Notes

## 

- The FC was inspected with QGroundControl to determine which open-source flight stacks were previously used (ArduPilot, Chivy).  
- ArduDec (simpler software than QGroundControl).

## Components and Specifications

- **FC:** Pixhawk 4 (with integrated IMU, barometer, and compass).  
- **ESC:** DShot600.  
- **Motors:** NIN 1404 II 2750 KV.  
- **Propellers:** 4024 propellers (minor nicks, still usable).  
- **Camera and Antenna:** FX nano 46 antenna (camera antenna, no explicit VTX).  
- **GPS:** No GPS (single cable port available for GPS / Serial 4/5).  
- **PMB:** Not required / not installed (the FC connects directly to the ESC; the POWER line would go to the PMB).

## Connections and Pin Mapping

- **Pinout (Pixhawk 4 to ESC):**  
  - Pixhawk Pin 1 -> ESC Pin 1  
  - Pixhawk Pin 2 -> ESC Pin 2  
  - Pixhawk Pin 3 -> ESC Pin 4  
  - Pixhawk Pin 4 -> ESC Pin 3  
- **RC Receiver / Transmitter Antenna:** Intended to bind with the transmitter; antenna connected to the FC (Ports 4 TBS / 5 ELRS).  
- **Disconnected Wires:** Disconnected black wire to be verified.

## Tests and Observations

- **Power Supply (LiPo):** When connecting the LiPo battery, if it stops beeping, behavior is normal.  
- **Motor Test (tested 1 by 1):**  
  - Front right: Works (A)  
  - Rear right: Works (B)  
  - Rear left: Does NOT work (C)  
  - Front left / Front right: Works (D)  
- **Sensor Status:**  
  - IMU: Working properly.  
  - Barometer: Working properly.  
  - Compass: Integrated and detected.  
  - Detects pitch, yaw nor roll currently *(ambiguous wording in original notes)*.  
  - Altimeter works.  

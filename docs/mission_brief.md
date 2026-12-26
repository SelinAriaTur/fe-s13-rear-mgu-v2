# Mission Brief — `FE_S13_Rear_MGU_v2`

- **Application & Duty Class:** `FIA Formula E Season 13 racing car main traction unit (rear MGU)`
- **Power / Torque / Speed Class:** `Regulated power/energy envelope; single-speed reduction gearbox. Target ~22,000 rpm max operating speed (initial 1.1x overspeed placeholder — advise if this should be expanded).`
- **DC-Bus Voltage & Inverter Class:** `1,000 V DC maximum bus voltage per FIA S13 regulations; SiC inverter at ~20 kHz switching frequency. Ground RESS supplier and cell interface parameters in FIA S13 Technical Regulations and public battery tender documentation, documenting confidential pack gaps as explicit Gate 1 engineering assumptions.`
- **Regulatory Body / Governing Sector:** `FIA S13 Technical and Sporting Regulations and any regulation or standard they reference`
- **Known Packaging, Ambient & Cooling Constraints:** `Low center-of-gravity single-seater packaging with direct winding cooling; heat exchanger and pump cooled via sidepod ram-air ducts (external air blowers at standstill). Official chassis CAD drawings are restricted, so packaging bounds are documented as explicit engineering assumptions.`
- **Optional Notes / Special Constraints:** `Energy-limited racing championship — prioritize efficiency. Target a 6-phase winding with 30 deg asymmetric phase shift (eliminating 5th and 7th MMF harmonics) and a Halbach surface-PM rotor array to maximize air-gap flux density.`

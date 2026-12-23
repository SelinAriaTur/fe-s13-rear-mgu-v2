# Mission Brief — `FE_S13_Rear_MGU_v2`

Fill in the fields below **before running Prompt 1.1** (`docs/workflow/prompts/1.1_mission_discovery.md`).
Replace every `<...>` placeholder with project-specific values or write `TBD — ask agent to benchmark`.

- **Application & Duty Class:** `FIA Formula E Season 13 racing car main traction unit MGU`
- **Power / Torque / Speed Class:** `Matching the regulations. I like to use a single speed reduction unit. Maybe a 22000rpm peak with an overspeed factor of 1.1 could work. Advise if this needs expanding.>`
- **DC-Bus Voltage & Inverter Class:** `1000Vdc. I must admit I do not know enough about the RESS supplied by Podium Advanced Engineering. Consider that Podium uses Molicel power cell in NCA chemistry for their pack. This is what I hear. Please confirm. I assume we will have a switching frequency of around 20kHz and we will use SiC inverter. Some more data could be in the FIA battery tender file attached.`
- **Regulatory Body / Governing Sector:** `FIA S13 Technical and Sporting Regulations and any regulation or standard they refer to`
- **Known Packaging, Ambient & Cooling Constraints:** `We need to work this out. My assumption is that this should be a low centre of gravity design. Probably direct winding cooling. As a formula racing car, we can have a heat exchanger and pump but air is directed via car side pod ducts, intake is via moving car. Standstill usually external air blowers are used. As I am not an insider of the championship, I will not be able to receive official car drawings. We just need to make a formula racing car assumptions.`
- **Optional Notes / Special Constraints:** `This is an mgu for an energy limited racing championship. Specific attention must be given for efficiency improvement. I am assuming 6 phase machine configuration with 30deg asymmetric phases to eliminate 5th and 7th harmonics. Also it should maximize airgap magnetic field density. Best magnet configuration with experience should be in halbach array. `

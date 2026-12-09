# Uniwerek KiCad footprint pack

Prepared 27 November 2026. KiCad 9 format (validated in KiCad 9.0.2). These are library parts, not a finished circuit or PCB.

## Install
1. Unzip beside your KiCad project.
2. Preferences > Manage Footprint Libraries > Project Specific Libraries > Add existing library; select Uniwerek.pretty. Set nickname Uniwerek.
3. Preferences > Manage Symbol Libraries > Project Specific Libraries > Add existing library; select Uniwerek.kicad_sym. Set nickname Uniwerek.
4. Place Uniwerek:ESP32_C3_SuperMini in your schematic. Other components can use KiCad's standard symbols and the footprint names below.
5. Print PCB at 1:1 and check the physical board/connectors before manufacture.

## Parts and footprints
| Part | Footprint in Uniwerek library | Schematic/pin notes |
|---|---|---|
| ESP32-C3 SuperMini | ESP32_C3_SuperMini_Socket | Matching symbol included. USB at top; two 8-pin socket rows, pitch 2.54 mm, row centres 15.24 mm. Nominal board 18 x 22.52 mm. Confirm your clone's physical dimensions. |
| Separate ESP32 socket strips | PinSocket_1x08_P2.54mm_Vertical | Alternative to combined module footprint; use two Conn_01x08 symbols. |
| DFR0568 regulator | DFR0568_Wired_Interface | FOUR SHORT WIRES, not direct mounting. Carrier pins: 1 VIN+, 2 VIN-, 3 VOUT-, 4 VOUT+. Map by printed pad labels on module, not by assumed physical order. Secure module with an insulated mount; do not leave it resting on exposed copper. |
| Generic four-pin header | PinHeader_1x04_P2.54mm_Vertical | Alternative regulator wire connection. Use Conn_01x04 symbol. |
| IRLML6344TRPBF MOSFET | SOT-23_Handsoldering | Surface mount with enlarged solder pads. Pin 1 gate, 2 source, 3 drain. Use Transistor_FET:IRLML6344 or matching GSD symbol. |
| Battery / other two-wire connections | JST_PH_B2B-PH-K_1x02_P2.00mm_Vertical | Matches JST B2B-PH-K-S(LF)(SN), through hole, 2.00 mm pitch. Conn_01x02 symbol. Establish positive/negative from actual battery plug; the series name alone does not define battery polarity. |
| Lab 1/4 W axial resistors | R_Axial_DIN0207_L6.3mm_D2.5mm_P7.62mm_Horizontal | 7.62 mm lead spacing. |
| Lab ceramic capacitors | C_Disc_D5.0mm_W2.5mm_P5.00mm | Example 5 mm lead spacing; measure actual lab parts. |
| Lab electrolytic capacitors | CP_Radial_D6.3mm_P2.50mm | Example 6.3 mm diameter and 2.5 mm pitch; measure actual lab parts. Pin 1 positive. |

The DFR0568 supplier documentation gives the board size and terminal functions but does not provide a verified pad-coordinate drawing. Therefore no guessed direct-mount regulator footprint is supplied. The wired interface is ready for the carrier PCB. A direct-mount land pattern still needs physical measurement or a manufacturer drawing.

ESP32 combined footprint numbering (top view, USB at top):
| Pad | Signal | Pad | Signal |
|---|---|---|---|
|1|GPIO5|16|5V|
|2|GPIO6|15|GND|
|3|GPIO7|14|3V3|
|4|GPIO8|13|GPIO4|
|5|GPIO9|12|GPIO3|
|6|GPIO10|11|GPIO2|
|7|GPIO20|10|GPIO1|
|8|GPIO21|9|GPIO0|

Place the antenna end at the carrier PCB edge, preferably overhanging it. Keep copper and components away from the antenna region. Check USB connector access with sockets installed.

## Purchase links checked 27 November 2026
- Battery: https://thepihut.com/products/2000mah-3-7v-lipo-battery — PKCell 3.7 V 2000 mAh, JST-PH, £10.80 including VAT, listed in stock. Seller states 0.5C recommended and 1C upper discharge performance: 1 A recommended / 2 A at 1C. This is a battery listing, not approval for an unspecified motor load.
- MOSFET: https://uk.rs-online.com/web/p/mosfets/7377225 — IRLML6344TRPBF, £12.20 including VAT for pack of 20, ready-to-ship stock. SOT-23, maximum RDS(on) 37 milliohm at VGS=2.5 V. Load and thermal sizing remain outside this pack.
- PCB battery/other two-wire connector: https://uk.rs-online.com/web/p/pcb-headers/8201422 — JST B2B-PH-K-S(LF)(SN), £0.88 including VAT for pack of five, listed in stock.
- Regulator already selected: https://thepihut.com/products/dc-dc-automatic-step-up-down-power-module-2-5-15v-to-3-3v-600ma — DFR0568, £3.20 including VAT.

Delivery to Hammersmith before Friday 4 December: Pi Hut battery orders use DHL (England/Wales); published UK DHL estimate next working day after dispatch. RS publishes next-working-day aims for stock orders. Order promptly and check the checkout arrival date, delivery fee and cutoff. These are estimates, not guaranteed bookings. RS guest small-order delivery is listed at £9.50; combining MOSFETs and connectors or using university procurement may reduce separate delivery costs.

Battery charging needs a suitable 1S LiPo charger; the ESP32 USB port does not charge this battery. This pack does not add a charger design.

## Sources / licences
- Nologo manufacturer dimensions and pinout: https://wiki.nologo.tech/en/product/esp32/esp32c3SuperMini/esp32C3SuperMini.html
- Manufacturer dimension image: https://wiki.nologo.tech/assets/img/esp32/esp32c3supermini/dimension.png
- DFRobot regulator: https://www.dfrobot.com/product-1765.html
- Infineon MOSFET datasheet: https://www.infineon.com/assets/row/public/documents/24/49/infineon-irlml6344-datasheet-en.pdf
- KiCad standard footprints copied from the installed KiCad libraries, https://gitlab.com/kicad/libraries/kicad-footprints (CC-BY-SA 4.0 with KiCad library exception). See KICAD-LICENSE.txt.
- The custom ESP32 symbol/socket and wired regulator interface in this pack are released under CC0-1.0. Board outline is nominal; pad coordinates are the design dimensions documented above.

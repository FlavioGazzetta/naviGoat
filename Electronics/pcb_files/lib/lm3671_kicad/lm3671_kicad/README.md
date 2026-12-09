# Adafruit 2745 LM3671 regulator: KiCad carrier footprint and symbol

Use this module: https://thepihut.com/products/adafruit-lm3671-3-3v-buck-converter-breakout-3-3v-output-600ma-max
Checked 27 November 2026: £4.90 incl. VAT, five units listed available. Minimum purchase one. Header included, soldering required. Order with your battery to share shipping. This selection replaces the earlier DFR0568 module recommendation.

## KiCad installation
Unzip beside your project. Preferences > Manage Footprint Libraries > Project Specific > Add existing library > select LM3671_Module.pretty. Set nickname LM3671_Module.
Preferences > Manage Symbol Libraries > Project Specific > Add existing library > select LM3671_Module.kicad_sym. Set nickname LM3671_Module.
Place Adafruit_2745_LM3671 from that library in your schematic. Its footprint is already assigned.

## Assembly and wiring
This footprint mounts the complete module horizontally ABOVE the carrier PCB on a straight four-pin header (2.54 mm pitch), with the module's components facing up. Use sufficient header height so the underside of the module cannot touch carrier copper/components. Alternatively use a 1x04 socket on the carrier and a male header on the module. Header centres are 2.54 mm apart in one row.

| Footprint / symbol pad | Module label | Connect to |
|---|---|---|
|1|EN|Leave unconnected for normal operation; onboard 100 kohm pull-up to VIN|
|2|VIN|Protected 1S LiPo positive|
|3|3.3V|ESP32 SuperMini 3V3 pin|
|4|GND|Battery negative and ESP32 GND|

In this footprint, pad 4 GND is the leftmost at (0,0); pad 1 EN is the rightmost at (7.62,0). Do not assume pad 1 is the leftmost. Follow the labels on the actual board.

A generic Connector_Generic:Conn_01x04 plus Connector_PinSocket_2.54mm:PinSocket_1x04_P2.54mm_Vertical also works electrically if you explicitly map the same functions to its pad order and allow room for the module. The supplied footprint includes the body envelope and aligned optional 2.5 mm mounting hole.

Board envelope is 10.16 x 15.24 mm from manufacturer CAD, approximately 10 x 16 mm on product listing. Pad drill is 1 mm, pad diameter 1.9 mm. The rectangular outline conservatively encloses the board's rounded corners. Mounting-hole location from CAD: 3.81 mm right and 10.16 mm above the carrier's GND pad. Carrier mounting hole is non-plated; use an insulating support/fastener.

The module already contains its required inductor and capacitors. No external setting resistors or inductor are needed. Add local ESP32 decoupling as usual. Disconnect battery/external power before USB programming unless you have implemented power isolation.

## Operating limitation
Manufacturer specifies 600 mA maximum output and 3.5–5.5 V input for regulated 3.3 V operation. This is a BUCK, so it cannot hold 3.3 V throughout the full 1S LiPo discharge down to 3 V: output falls once input headroom is lost. This is the same practical compromise accepted for a simple 3.3 V linear regulator. It is not a buck-boost.

## Delivery
Pi Hut publishes DHL Express next-working-day delivery after dispatch, with a 2 pm weekday order cutoff. Battery orders to England/Wales use DHL. Order promptly for the before-Friday-4-December deadline, and confirm the delivery estimate and total shipping price at checkout. No delivery guarantee has been obtained.

## Source and licensing
Pad locations, pad-to-net mapping, board outline and mounting-hole centre extracted from manufacturer board file:
https://github.com/adafruit/Adafruit-LM3671-Buck-Converter-PCB/blob/master/Adafruit%20LM3671%20Buck.brd
Manufacturer product: https://www.adafruit.com/product/2745
Original header mapping: Eagle JP1 pad 1 EN, 2 VIN, 3 3.3V, 4 GND. Converted from Eagle to top-view KiCad carrier coordinates without mirroring.

The KiCad files are derived from Adafruit's published design and distributed under the original Creative Commons Attribution-ShareAlike terms; see ADAFRUIT-LICENSE.txt and ADAFRUIT-README.md. Adafruit original Eagle source board is included for traceability. This is a carrier footprint, not the converter circuit itself.

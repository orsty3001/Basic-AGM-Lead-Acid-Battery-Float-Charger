# Rev B2 prototype assembly list

Match the schematic reference and top-side legend against the editable PCB. Some original footprints use their value as the legend. The electrical pin schedule gives the object ID for these parts. Verify the actual specimen where the part column calls for a fit or pinout check. For Q1, the EasyEDA footprint retains its original purchasing metadata. The gate-drive calculations use the Infineon IRF4905PbF listed here. Check gate charge, on-resistance and pinout before substituting the library part.

| Schematic | PCB legend | Part to fit | Manufacturer / part number |
| --- | --- | --- | --- |
| C1 | 47UF | 47 uF / 50 V | KNSCHA(科尼盛) RVT47UF50V67RV0029 |
| C2 | 47UF | 47 uF / 50 V | Rubycon(红宝石) 50TZV47M6.3X8 |
| C3 | 4.7UF | 4.7 uF | Panasonic EEU-FC1H4R7 |
| C4 | 100NF | 100 nF | Murata GCM188R71H104KA57D |
| C5 | 100NF | 100 nF | Murata GCM188R71H104KA57D |
| C6 | 100NF | 100 nF | Murata GCM188R71H104KA57D |
| C7 | 0.1UF | 100 nF | Murata GCM188R71H104KA57D |
| C8 | 100NF | 100 nF | Murata GCM188R71H104KA57D |
| C31 | C31 | 100 uF / 50 V | Panasonic EEUFR1H101 |
| C32 | C32 | 1000 uF / 10 V | Panasonic EEUFC1A102 |
| C33 | C33 | 100 nF / 50 V | KEMET C0805C104K5RACTU |
| C41 | C41 | 100 nF | Murata GCM188R71H104KA57D |
| D1 | D1 | B360A-13-F | Diodes Incorporated B360A-13-F |
| D2 | MBR560 | MBR560 | 吉林华微 MBR560-DO-201AD |
| D3 | ZENER | 1N4742A / 12 V | TC(德昌) 1N4742A |
| F1 | F1 5A | 5 A MINI | REOMAX SL-506P |
| F2 | F2 10A | 10 A MINI | REOMAX SL-506P |
| F3 | POLYFUSE | RXEF050 / 0.5 A hold | Littelfuse RXEF050 |
| H1 | HEATSINK | Insulated heatsink | Fit the existing footprint, an insulating interface and a matching insulating shoulder bushing. |
| J3 | SSD1306 | SSD1306 OLED | 2.54 mm I²C header and 128 × 64 SSD1306 module. Match GND, +5 V, SCL, SDA order and supply rating. |
| J4 | AVR ISP | AVR ISP | Samtec TSW-103-07-G-D |
| K51 | K51 | AQZ202G | Panasonic AQZ202G |
| L31 | L31 | 100 uH | Bourns RLB0914-101KL |
| Q1 | IRF4905 | IRF4905 | Infineon IRF4905PbF, G/D/S, live drain tab. Qualify alternatives separately. |
| Q2 | 2N2222A | 2N2222A | ST(先科) 2N2222A |
| Q51 | Q51 | BSS138LT1G | onsemi BSS138LT1G |
| R1 | 100K | 100k | Yageo RC0603FR-07100KL |
| R2 | 6.8K | 6.8k | Yageo RC0603FR-076K8L |
| R3 | 150K | 150k | Yageo RC0603FR-07150KL |
| R4 | 6.8K | 6.8k | Yageo RC0603FR-076K8L |
| R5 | 10K | 10k | Yageo RC0603FR-0710KL |
| R6 | 10K | 10k | Yageo RC0603FR-0710KL |
| R7 | 1K | 1k | Yageo RC0603FR-071KL |
| R8 | 1K | 1k | Yageo RC0603FR-071KL |
| R31 | R31 | 1k | YAGEO RC0603FR-071KL |
| R32 | R32 | 47k | YAGEO RC0603FR-0747KL |
| R33 | R33 | 4.7k | YAGEO RC0603FR-074K7L |
| R34 | R34 | 1k / 0.75 W | Vishay CRCW12061K00FKEAHP |
| R51 | R51 | 47k | YAGEO RC0603FR-0747KL |
| R52 | R52 | 47k | YAGEO RC0603FR-0747KL |
| R53 | R53 | 270 | YAGEO RC0805FR-07270RL |
| RT1 | 10K_NTC | 10k / B3950 probe | External epoxy-potted 10 kΩ B3950 probe leads to these pads. |
| SW1 | SW1 | Adjust / Confirm | 6 × 6 mm momentary NO, four pins. Check contact pairs and actual land spacing before fitting. |
| SW2 | SW2 | Mode / Menu | 6 × 6 mm momentary NO, four pins. Check contact pairs and actual land spacing before fitting. |
| SW3 | RESET | Reset | 6 × 6 mm momentary NO, four pins. Check contact pairs and actual land spacing before fitting. |
| U1 | ATMEGA328P | ATmega328P-AU | Microchip ATmega328P-AU, TQFP-32 |
| U2 | CH340C | CH340C | WCH CH340C |
| U31 | U31 | LM2576S-5.0/TR | HGSEMI LM2576S-5.0/TR |
| Y1 | 16MHZ | CSTCE16M0V53-R0 | muRata(村田) CSTCE16M0V53-R0 |

The free solder lands also require the XT60 panel pigtail, a separately fused battery harness and the optional USB service cable. Supply the two blade inserts, post fuse and inline holder, cable glands and strain relief, enclosure hardware, insulated TO-220 mounting kit, and any OLED/button seals. Refer to the build notes for fuse references and ratings.

Hardware licensed under CERN-OHL-P-2.0. Documentation licensed under CC BY 4.0.

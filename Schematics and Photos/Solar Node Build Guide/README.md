# Solar wind node: build guide

This guide walks through building a Coriolis wind node that runs on its own, on a post, powered by a small solar panel. It covers the parts list, printing, the electronics, the solar fixture, mounting, wiring the wind meter and the first power-up.

![Finished solar node on a wooden post](images/01_finished_node.png)

The pictures are rendered from the CAD files in this repo: `Solar Panel Fixture/Solar Node Complete.step` for the fixture and `STL's/Daughterboard Case V1.step` for the node case. Pin numbers come from the daughterboard PCB file (`Daughterboard/corialis_breakout.epro`) and the firmware.

**How it fits together.** A printed backer plate carries everything. The Coriolis node (the same case and electronics as any other node) bolts to the front of the plate. Two printed risers stick out from the top of the plate and hold a platform, and a 5 V solar panel sits on the platform like a roof over the node. The panel's USB lead plugs into the T-Beam, which charges the 18650 cell. The plate screws to a wooden post, or straps to any other post through its slots.

## Contents

1. [Parts list](#1-parts-list)
2. [Print the parts](#2-print-the-parts)
3. [Build the node electronics](#3-build-the-node-electronics)
4. [Flash the firmware and test on the bench](#4-flash-the-firmware-and-test-on-the-bench)
5. [Build the solar fixture](#5-build-the-solar-fixture)
6. [Mount the fixture](#6-mount-the-fixture)
7. [Bolt the node to the plate](#7-bolt-the-node-to-the-plate)
8. [Fit the solar panel](#8-fit-the-solar-panel)
9. [Wire the wind meter](#9-wire-the-wind-meter)
10. [Power up and deploy](#10-power-up-and-deploy)
11. [Weatherproofing checklist](#11-weatherproofing-checklist)

---

## 1. Parts list

The node itself uses the parts in [`Coriolis BOM`](../../Coriolis%20BOM) and [`Wind Meter BOM`](../../Wind%20Meter%20BOM). A solar node adds the fixture, the panel and a few longer bolts. Fastener sizes for the fixture are measured from the CAD; they are not in the repo BOM yet, so dry-fit before you buy in bulk.

### Printed parts

| Qty | Part | File |
|----|------|------|
| 1 | Main enclosure | [`STL's/Individual Case Parts/Main Enclosure.step`](../../STL%27s/Individual%20Case%20Parts/) |
| 1 | Screw-on antenna cover | `Individual Case Parts/Screw-On Cover for Factory Antenna.step` |
| 1 | Lid gasket (TPU) | `Individual Case Parts/TPU Lid Gasket.step` |
| 3 | Push buttons | `Individual Case Parts/Push Button.step` |
| 4 | PCB straps | `Individual Case Parts/PCB Strap.step` |
| 1 | Backer plate | [`STL's/Solar Panel Fixture Parts/Backer Plate.step`](../../STL%27s/Solar%20Panel%20Fixture%20Parts/) |
| 1 + 1 | Risers, left and right | `Solar Panel Fixture Parts/Riser Left.step`, `Riser Right.step` |
| 1 | Panel platform | `Solar Panel Fixture Parts/Panel Platform.step` |
| optional | Wind meter mounts | [`Wind Meter Mounting Options/`](../../STL%27s/Wind%20Meter%20Mounting%20Options/) (see step 9) |

The four fixture files are the parts from `Solar Panel Fixture/Solar Node Complete.step`, split out so you can load them into a slicer one at a time.

![Solar fixture parts](images/02_fixture_parts.png)

### Cut or machined parts

| Qty | Part | Notes |
|----|------|------|
| 1 | Lid | 2 mm cast acrylic, `Individual Case Parts/2mm Acrylic Lid.step` |
| optional | Aluminum bottom | `Individual Case Parts/Optional - Aluminum Bottom.step`. It changes the corner bolt length (below). |

### Electronics

| Qty | Part | Notes |
|----|------|------|
| 1 | Coriolis daughterboard, assembled | [`Daughterboard/`](../../Daughterboard/) has the PCBWay link |
| 1 | LilyGO T-Beam V1.2, 915 MHz in the US | Get the version with the OLED not soldered on |
| 1 | 18650 cell, **flat top** | e.g. Samsung 30Q |
| 1 | ATtiny85 (DIP-8) | Goes in the socket on the daughterboard |
| 1 | BMP180 module (GY-68) | **Required on a solar node**, see the note below |
| 1 | Wind meter | Inspeed WS2 cups + E-Vane, or the SparkFun weather meter parts (see `Wind Meter BOM`) |
| 1 | 5 V solar panel with a USB output | Not in the repo BOM. Any regulated 5 V USB panel up to 180 × 135 mm fits the platform; 2 to 6 W is a sensible range. |
| 1 | USB-A to micro-USB cable, outdoor rated | From the panel to the T-Beam |
| 2 | RJ45 plugs + crimp tool | SparkFun meter: crimped straight onto the meter cables (step 9) |
| 1 | Printed RJ45 box + lid, 2 RJ45 screw-terminal breakout boards, 2 outdoor patch cables | Inspeed meter: the meter wires land on the boards in the box, patch cables run to the node (step 9) |

> **Why the BMP180 is required.** Charging a lithium cell below freezing damages it, and the stock T-Beam has no temperature sensor on the cell. When the node is asleep on a post it only lets the cell charge if it can read the BMP180's temperature, and it stops charging at or below 3 °C (it resumes above 6 °C). Without a working BMP180 a sleeping solar node never charges. (`Coriolis/Node/src/main.cpp`, `COLD_CHARGE_*`.)

> **Use a 5 V USB panel, not a bare 6 V panel.** The panel feeds the T-Beam's USB input, and the T-Beam's power chip shuts off if that input goes over-voltage. The node firmware logs that case as "VBUS-over-voltage (solar?)".

### Hardware

| Qty | Part | Where it goes |
|----|------|------|
| 4 | 1/4"-20 × 2-1/2" bolts, washers, nuts | Case corners, through the lid, case and backer plate. Use 2-1/4" if you leave off the aluminum bottom, or 2-3/4" if you also put a washer under each head. (The BOM's 2" bolts are for a case on its own.) |
| 4 | M4 × 1" screws, washers, nuts, lock nuts | PCB straps (from the Coriolis BOM) |
| 4 | 1/4"-20 × 1-1/4" bolts, 8 washers, 4 nuts | Risers to the backer plate |
| 4 | 1/4"-20 × 1-1/2" button-head screws, washers, nuts | Platform to the risers. Button heads sit below the top of the platform so the panel lies flat. |
| 4 | #10 × 1-1/2" exterior washer-head screws | Backer plate to a 4×4 post, through the slots |
| or 4 | #12 × 2-1/2" exterior flat-head screws + 4 spacers about 1/2" (13 mm) thick | Backer plate to a post or wall at least 8" (200 mm) wide, through the countersunk corner holes |
| or 2 | Stainless hose clamps or UV-proof straps, up to 1" (25 mm) wide | Backer plate to a round or metal post, through the slots |
| | Outdoor VHB tape or clear silicone | Panel to platform, and sealing the USB lead |
| 1 | Arca-Swiss ballhead (1/4"-20 thread) | Meter mount on top of a post (step 9) |
| 4 | #10 countersunk wood screws | Ballhead post mount to the top of the post |
| 1 | M3 × 30 mm screw, nut, 2 washers | SparkFun: mounting arm into the SparkFun Arca mount |
| 1 | M4 × 35 mm screw, nut, 2 washers | Inspeed: top hole of the metal arm, through the Inspeed Arca mount and the RJ45 box |
| 1 | M4 screw at least 20 mm long with a low-profile head, 2 washers | Inspeed: bottom hole of the metal arm to the Inspeed Arca mount (the RJ45 box sits over its head) |

---

## 2. Print the parts

Settings from the repo BOM:

- Material: ASA or PETG (TPU for the gasket). If you use PETG, give the outdoor parts a coat of UV-resistant clear (e.g. Krylon UV) because PETG yellows and weakens in sun.
- Infill 20%, 4 walls, 4 top and 4 bottom layers.

The `.step` files open directly in Bambu Studio, PrusaSlicer, OrcaSlicer and Cura. Suggested orientations for the fixture, none of which need supports:

- **Backer plate:** flat on the bed.
- **Risers:** on their side, so the L shape lies flat.
- **Panel platform:** top face down. The counterbores and the window are open to the bed.

The backer plate is 203 × 178 × 6.35 mm (8 × 7 × 1/4 in). If it doesn't fit your printer you can cut it from 1/4" aluminum or HDPE sheet using the hole positions in the STEP file.

---

## 3. Build the node electronics

![Case parts, exploded](images/03_case_exploded.png)

1. **Push buttons.** Drop the three printed buttons into the round holes in the side of the enclosure, from the inside. They line up with the T-Beam's buttons. On a solar node this side faces down.
2. **ATtiny85.** Program it first (step 4), then press it into the 8-pin socket on the daughterboard. The notch on the chip goes to the notch on the socket (pin 1).
3. **BMP180.** Plug it into the 4-pin header marked **J4_SENSOR**. That header is VCC, GND, SCL, SDA in order, the same order as the pins on a GY-68 board. Check the labels before you push it home: the other sensor header, **J4_SENSOR1**, has GND and VCC the other way round.
4. **OLED.** Plug it into **J4_OLED** (VCC, GND, SCL, SDA). OLED boards don't all use the same pin order, so match the names printed on the OLED to the names on the board.
5. **Daughterboard into the case.** Lay it in the floor of the enclosure with the three RJ45 jacks facing the end opening.
6. **Straps.** Put a printed strap over each corner of the board and fix it with an M4 × 1" screw, washer, nut and lock nut.
7. **T-Beam.** Press the T-Beam onto the daughterboard's two 13-pin headers.
8. **Battery.** Fit the flat-top 18650 in the T-Beam's holder, matching the + and − marks.
9. **Antenna.** Screw the T-Beam's antenna on, feed it out through the hole in the top wall, and thread the printed antenna cover over it from outside. Never power the T-Beam without its antenna attached.

![Electronics going into the case](images/04_electronics.png)

For long outdoor deployments the BOM recommends a clear conformal coat on the exposed boards. Mask the connectors, the battery holder and the ATtiny socket first.

---

## 4. Flash the firmware and test on the bench

Do this before the node goes up the post.

1. **ATtiny85:** a new chip needs a one-time setup with an Arduino UNO. Follow the [ATtiny85 first-time setup guide](../../Coriolis/attiny85_bootloader/FIRST_TIME_SETUP.md) and flash the hex for your meter (SparkFun or one of the Inspeed builds). At power-up its yellow LED blinks **2 times for SparkFun, 3 times for Inspeed**. After this, later updates go over I2C through the node.
2. **T-Beam:** download `windlab_node_<version>_merged.bin` from [Releases](https://github.com/longrangelab/coriolis/releases) and write it with [espflash.app](https://espflash.app/) over the micro-USB port. Flashing a merged image resets the node number to 1.
3. **Node number:** every node in a system needs its own number (1 to 15). Hold the middle button to enter SET NODE ID, press it to step through 1 to 15, and hold it again on the number you want to save it. Never give two nodes the same number. It survives power cycles.
4. **Check it:** power on the base station, join its `WindStation` Wi-Fi (password `windwind12`) and open `http://192.168.4.1`. Spin the cups and turn the vane by hand and watch the numbers move.

---

## 5. Build the solar fixture

### 5a. Risers to the backer plate

Bolt each riser to the top of the plate with two 1/4"-20 × 1-1/4" bolts, washers on both sides, and the nuts on the back of the plate. The risers' arms point away from the plate.

![Risers bolted to the backer plate](images/06_risers.png)

### 5b. Platform onto the risers

Set the platform on the arms so its side lips hug the outside of the risers. Fit four 1/4"-20 × 1-1/2" button-head screws down through the counterbored holes, with a nut under each arm. The inner hole of each riser has a hex pocket that holds its nut; put a washer under the outer nut.

![Platform bolted to the risers](images/07_platform.png)

---

## 6. Mount the fixture

Mount the plate before you bolt the node on. The node sits over part of the slots, and the antenna cover gets in the way of a screwdriver.

**Which way up:** risers and platform at the top, so the panel roofs over the node. The node's buttons and USB port then face down and its jacks face sideways, which keeps rain out of them.

### On a 4×4 wooden post

Drive four #10 × 1-1/2" exterior washer-head screws through the slots either side of the center slot (two in the upper pair, two in the lower pair) into the post. The slots are 6 mm wide and sit inside a 3-1/2" post face. On a 4×4 the nuts on the back of the plate land beside the post, so the plate sits flat.

![Mounted on a 4x4 wooden post](images/09_wood_post.png)

### On a wider post, a board or a wall

The four countersunk corner holes take #12 flat-head screws, but they are 188 mm (7.4 in) apart side to side, so they only reach wood on a surface at least 8" wide. The nuts from the risers and the node also stick out about 10 mm behind the plate there. Put a spacer about 1/2" (13 mm) thick on each corner screw between the plate and the wood, and use 2-1/2" screws. Or drill shallow 1" recesses in the wood where the nuts land.

### On a round or metal post

Thread a hose clamp or strap (up to 1" wide) through the two upper side slots and around the post, and a second one through the two lower side slots. Tighten both.

![Strapped to a round pole](images/10_round_pole.png)

---

## 7. Bolt the node to the plate

The node's four corner bolts hold the lid on and fix the case to the plate in one go.

1. Lay the TPU gasket on the enclosure rim and the acrylic lid on the gasket.
2. Push the four 1/4"-20 × 2-1/2" bolts down through the lid corners and the case (and the aluminum bottom if you fitted one).
3. Offer the case up to the plate between the risers, with the antenna up, and feed the bolts through the four matching holes in the plate.
4. Put a washer and nut on each bolt behind the plate and tighten evenly until the gasket is just compressed. Don't crank down on the acrylic.

![Closing the case](images/05_close_case.png)

![Bolting the node to the plate](images/08_node_to_plate.png)

The underside of the case has the M4 strap screws on it. If their heads keep the case from sitting flat on the plate, add a washer on each corner bolt between the case and the plate as a spacer.

---

## 8. Fit the solar panel

1. Route the panel's lead through the window in the platform.
2. Stick the panel to the top of the platform with outdoor VHB tape or a bead of silicone around the edge. The platform's top is 180 × 135 mm.
3. Run the USB lead down the side of the fixture to the micro-USB port on the bottom of the case. Leave a drip loop below the port so water runs off the cable before it reaches the case.
4. Seal around the plug where it enters the case (a dab of silicone or self-fusing tape) once you've checked that the node charges.

![Solar panel on the platform, cable to the node](images/11_panel.png)

![How the solar node is wired](images/wiring_overview.svg)

---

## 9. Wire the wind meter

The three RJ45 jacks are at the end of the case. On a mounted solar node:

| Jack | Position | Use |
|----|----|----|
| J1 | bottom | Wind vane |
| J2 | middle | Anemometer (cups) |
| J3 | top | I2C expansion, spare |

The jacks are labeled J1 to J3 on the board; check the silkscreen before you plug in.

![RJ45 jacks on the end of the case](images/12_jacks.png)

![RJ45 pinout for each jack](images/rj45_pinout.svg)

**Making the leads.** For the SparkFun meter, cut its RJ11 plugs off and crimp an RJ45 plug straight onto each cable. The Inspeed meter goes through the RJ45 box instead (below). Only pins 1 to 3 are used; leave pins 4 to 8 empty. With the clip facing down and the plug's nose toward you, pin 1 is on the right. (Turn the plug to look down on its contacts, with the clip underneath and the cable toward you, and pin 1 is on the left. It is the same pin, seen from the other end.)

**SparkFun wind vane → J1:** yellow in pin 1 (3.3 V), green in pin 2 (vane signal), black in pin 3 (GND).

![SparkFun wind vane plug](images/sparkfun_vane_plug.svg)

**SparkFun anemometer → J2:** pin 1 empty, red in pin 2 (pulse signal), green in pin 3 (GND).

![SparkFun anemometer plug](images/sparkfun_anemometer_plug.svg)

**Never put a wire in pin 1 of the anemometer plug.** On J2 that pin goes straight to the ATtiny's reset pin, so anything on it can reset the chip.

**Inspeed → RJ45 box.** The Inspeed wires end in the printed RJ45 box, on two RJ45 screw-terminal boards. The left board is the anemometer and the right board is the vane. Screw terminal n is RJ45 pin n.

- **E-Vane (right board) → J1:** red in terminal 1 (3.3 V), white in terminal 2 (vane signal), black in terminal 3 (GND).
- **WS2 cups (left board) → J2:** terminal 1 empty, black in terminal 2, red in terminal 3. The cups are a switch, so these two can go either way round.

Then run a straight outdoor patch cable from each board's jack to the node: the anemometer board to J2 and the vane board to J1. As on the SparkFun plug, **leave terminal 1 of the anemometer board empty.**

![Inspeed wiring inside the RJ45 box](images/inspeed_rj45_box.svg)

Both signal pins have a 10 kΩ pull-up to 3.3 V on the board, so nothing else is needed.

### Mounting the meter

The `STL's/Wind Meter Mounting Options` folder has printed mounts. Each meter has an Arca mount for a tripod, and the same Arca mount clamps into an Arca ballhead on the **ballhead post mount** for a permanent post. The post mount screws to the top of a wooden post with four #10 countersunk screws, and its 1/4"-20 screw goes up into the ballhead.

![Wind meter mounting options](images/13_meter_mounts.png)

**SparkFun meter**

1. Assemble the wind vane and anemometer on SparkFun's mounting arm, following SparkFun's directions.
2. Set the arm into the **SparkFun arm Arca mount** and fix it with an M3 × 30 mm screw, a washer on each side.
3. Clamp the Arca mount on a tripod, or in the ballhead on the post mount.

**Inspeed meter**

1. Assemble the E-Vane with its metal arm.
2. **Bottom hole:** fix the arm to the **Inspeed Arca mount** with an M4 screw at least 20 mm long with a low-profile head, a washer on each side. The RJ45 box sits over this screw head, so a normal head gets in its way.
3. **Top hole:** an M4 × 35 mm screw with a washer each side and a nut fixes the arm to the Arca mount and holds the **RJ45 box** as well.
4. Wire the two screw-terminal boards in the box (above), fit the lid, and clamp the Arca mount on the ballhead.

For a short session on a tripod, velcro the RJ45 box to the Inspeed Arca mount instead. The system is mainly designed for year-round mounting on posts.

Put the meter well clear of the panel and the post top so they don't shelter it.

---

## 10. Power up and deploy

1. Press the T-Beam's power button through the case. The OLED wakes, and the ATtiny's LED blinks 2 or 3 times.
2. Turn the vane so it reads north, and point it at north with a real or phone compass. Then fix the mount so it can't turn.
3. Turn the base station on, join the `WindStation` Wi-Fi (password `windwind12`) and open `http://192.168.4.1`. In Wind Lab, check the node shows up with its number and live wind.
4. When the panel sees light, the battery level should rise over the day.
5. To leave the node on its own, press **Sleep** in Wind Lab. Sleeping nodes check in every 20 s when warm and charged, back off when the cell is low, and drop to once every 5 minutes below freezing. Press **Wake** before you shoot.

The node gets its position from GPS once and then turns the GPS off, so give it a clear view of the sky the first time it powers up in its final spot.

---

## 11. Weatherproofing checklist

- Gasket seated all the way round and the lid evenly tightened.
- Antenna cover threaded on firmly.
- Panel lead sealed where it enters the case, with a drip loop.
- Meter leads enter the jacks from the side or below, with drip loops.
- PETG parts UV-coated; ASA needs nothing.
- Boards conformal-coated if the node will stay out through the seasons.

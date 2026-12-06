#set page(paper: "us-letter", margin: 2cm)
#set text(size: 10.5pt)
#set par(justify: false)
#show heading.where(level: 1): set text(size: 18pt)
#show heading.where(level: 2): it => block(above: 1.3em, below: 0.7em, it)
#show table.cell.where(y: 0): set text(weight: "bold")
#set table(stroke: 0.5pt + gray, inset: 6pt)

= Acoustic imaging array: design plan

Draft of 2026-11-19, updated 2026-11-20 with Paul's decisions. Nothing has been built, prices and stock are search snapshots, and the beam figures are simulated.

== What it is

A board with 64 small digital microphones and an FPGA. The FPGA captures all 64 at the same instant and works out which direction each sound comes from. The result is a picture of sound, laid over a camera image: a bright spot where the noise is.

It is passive: it only listens. It is meant to work both in the audible range and in ultrasound, where rodents, air leaks and electrical arcing are loudest.

*Why an FPGA.* Each microphone sends a stream of single bits at about 3 to 5 MHz. Sixty-four of them have to be sampled on one clock, to a fraction of a microsecond, and filtered at once. No microcontroller has the inputs or the speed for that.

*Why Paul wants the FPGA on this board* (2026-11-19): to practise designing a circuit board with an FPGA on it. The board is therefore one piece, microphones and FPGA together, and it carries a fallback in case the FPGA section does not work first time (see "Bypass header").

== Uses

#table(
  columns: (auto, 1fr),
  [Use], [What it finds],
  [Pest inspection], [Rodent calls and scratching inside walls and ceilings. Fits the Nanobot inspection demo.],
  [Leak finding], [Compressed-air and gas leaks, which hiss in ultrasound.],
  [Machine health], [Failing bearings, arcing contacts.],
  [Robot hearing], [The direction of a voice, clap or alarm.],
  [Drone detection], [Propeller noise in the sky.],
  [Content], [A heat map of sound over live video.],
)

== Microphone layout

#grid(columns: (1fr, 1.15fr), gutter: 14pt,
  figure(image("array_layout.svg", width: 100%)),
  [
    The 64 microphones sit on a sunflower spiral 88 mm across, on a board 100 mm square, with the centre left clear for a small camera. Neighbouring microphones are about 9 mm apart. Paul chose 100 mm over 110 mm (2026-11-20): it costs under 1° of beam width and keeps the board in the cheapest fabrication size. He kept 64 microphones over 32: with 32 the strongest ghost at 40 kHz is only 6 dB below the real source.

    A spiral is used instead of a square grid because a grid at this spacing would show full-strength false images ("ghosts") above about 17 kHz. A spiral has no repeating spacing, so the ghosts are spread out and weaker.

    The positions come from `gen_array.py`, which also writes them to `mic_positions.csv` for the board layout.
  ],
)

#figure(image("beam_patterns.svg", width: 100%), caption: [Simulated response to one source straight ahead, over the whole forward hemisphere. A perfect array would show a single dot.])

#table(
  columns: (auto, auto, auto, 1fr),
  [Frequency], [Wavelength], [Beam width], [Strongest ghost, relative to the real source],
  [5 kHz], [69 mm], [47°], [none: the beam is too wide to have any],
  [10 kHz], [34 mm], [23°], [15 dB weaker],
  [20 kHz], [17 mm], [12°], [15 dB weaker],
  [40 kHz], [8.6 mm], [6°], [9 dB weaker],
)

These are simulated with the simplest method (delay and sum, source far away, ideal microphones). The beam width is how close two sources can be before they merge. The picture sharpens as frequency rises, and the ghosts get stronger. Below about 5 kHz this board is too small to give a useful image; it can still give a rough direction.

== Electronics

#table(
  columns: (auto, 1fr, 1fr),
  [Block], [Proposal], [Why, and what is unverified],
  [Microphones], [64 Knowles SPH0641LU4H-1, bottom-port digital (PDM) MEMS microphones.], [Confirmed by Paul 2026-11-21. It has a specified ultrasonic mode. Live JLCPCB check: \$3.61 each, 1,000 in stock. The cheaper TDK T3902 was dropped: nothing is published for it above 20 kHz and one distributor lists it obsolete.],
  [Microphone wiring], [Microphones in pairs share one data wire, one on each clock edge: 32 data wires and one clock. The clock is fanned out through buffers, about 8 microphones per buffer.], [Standard for these parts. Halves the FPGA pins needed.],
  [FPGA], [Artix-7 XC7A50T-2FGG484I: 484 balls, 1.0 mm pitch, 23 mm square.], [Confirmed by Paul 2026-11-21. Live JLCPCB check: \$36, 142 in stock. A Spartan-7 (XC7S50) was considered for variety but cost \$51 with 6 in stock; the Artix in the smaller 256-ball package cost \$65 to \$115. Same logic family as the Cmod A7-35T. This package brings out four high-speed transceivers that are not used; their pins need the tie-offs AMD specifies.],
  [Configuration], [SPI flash, plus a standard JTAG header.], [Paul has a 10-pin JTAG cable of unknown make. AMD cables use a 14-pin 2 mm header, so the cable must be identified before the header is chosen.],
  [Link to the PC], [USB-C through an FTDI FT232H, used as a plain serial port at first.], [The FPGA records a short burst of all channels into its own memory (about 30 ms, estimate) and sends it slowly, which is enough for development. The same chip has a fast parallel mode (rated up to about 40 MB/s; not tested by us) if continuous raw data is ever wanted, so its extra pins are wired.],
  [Power], [5 V from USB. Three rails for the FPGA: 1.0 V, 1.8 V, 3.3 V, brought up in that order.], [Currents are small, under 1 A in total (estimate).],
  [Camera], [A hole and mounting points in the centre for a small camera, read by the PC at first.], [Keeps the first board simple.],
  [Layers], [Six layers.], [Leaves room to escape the BGA and keep the microphone clock clean. To be confirmed at layout.],
)

*Board face.* Bottom-port microphones listen through a hole in the board. All parts, including the FPGA, go on the back. The front is a plain face with 64 small holes and a camera opening.

== Bypass header

The 32 microphone data wires and the clock also go to a pin header. If the on-board FPGA section has a fault, the header lets the microphones be driven from the Cmod A7-35T or from the AXKU5's 40-pin connector, so a mistake in the hard part of the board does not waste the microphones. In normal use the header is a test point for a logic analyser.

== How the processing is split

#table(
  columns: (auto, 1fr, 1fr),
  [Stage], [First version], [Later],
  [Capture 64 bit-streams on one clock], [FPGA], [FPGA],
  [Filter each stream down to audio samples], [FPGA], [FPGA],
  [Form the image (steer a beam to each pixel)], [PC, in Python], [FPGA, for a live image with no PC],
  [Overlay on the camera picture], [PC], [PC or host robot],
)

Doing the image-forming on the PC first means the algorithm can be changed in minutes. Moving it into the FPGA is a second project once it is known to work.

== Rough cost

Parts for one board come to roughly \$300 (estimate from live prices on 2026-11-21): about \$231 for 64 microphones, \$36 for the FPGA, \$10 for the USB chip, and the rest small parts. The six-layer board and assembly fees are not priced yet. Adding the FPGA to the first board raises both the cost and the chance of a respin compared with a microphone-only board.

== Risks

- *BGA on a first FPGA board.* Power sequencing, decoupling, configuration pins and ball escape all have to be right. The bypass header limits the damage.
- *Microphone footprint and port hole.* A wrong hole size or solder under the port ruins the part. Boards with these microphones must not be washed after assembly.
- *Clock distribution.* All microphones must see the same clock edge. Buffer placement and equal trace lengths matter.
- *Ultrasonic performance.* Microphone response above 20 kHz varies a lot between parts and is less well specified.
- *Ghost images at 40 kHz.* Only 9 dB below the real source in simulation. More microphones or a tighter centre would improve it.

== Decisions

Decided 2026-11-20: 64 microphones, 100 mm board, USB, FPGA on board (Artix-7 XC7A50T), Knowles SPH0641LU4H-1 microphones, schematic and layout generated by script as for the Nanobot board.

Still open: the make of Paul's 10-pin JTAG cable.

== Next steps

+ Prove the capture and filter logic on the Cmod A7-35T with two or four microphones on a breakout. Paul chose to start the board design in parallel.
+ Generate the schematic by script, then the layout from `mic_positions.csv`.

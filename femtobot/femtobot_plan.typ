#set page(paper: "us-letter", margin: 2cm)
#set text(size: 10.5pt)
#set par(justify: false)
#show heading.where(level: 1): set text(size: 18pt)
#show heading.where(level: 2): it => block(above: 1.3em, below: 0.7em, it)
#show table.cell.where(y: 0): set text(weight: "bold")
#set table(stroke: 0.5pt + gray, inset: 6pt)

= Femtobot: concept geometry

Draft of 2026-11-19. These drawings follow the 3D model in `cad/gen_chassis.py`, which is a review model and not ready to order. Nothing has been built.

== What it is

A wheeled inspection robot low enough to drive under a fridge or stove, where the walking robot cannot go. It has a camera and headlights at one end and a small lidar at the other, and is driven by remote control over a live video link. The lidar end is the robot's face. On a mission it drives camera-first.

#table(
  columns: (auto, 1fr),
  [Item], [Choice],
  [Space to fit], [38 mm (1.5 in) under the fridge and stove, holding all the way back. Target height 33 to 35 mm.],
  [Size], [About 100 × 56 mm footprint, 32 mm tall. Paul accepts going past 80 × 50 for version 1. The wheel tops are the highest point.],
  [Drive], [Four Adafruit N20 gear motors with magnetic encoders (product 4638, 1:50, 6 V, already on hand), one per wheel, steered like a tank.],
  [Wheels], [Pololu 32 × 7 mm, press fit on the 3 mm D-shaft.],
  [Brain], [Raspberry Pi Zero 2 W on its own: camera, Wi-Fi video and motor control.],
  [Power], [Tethered at first, on 5 V. Battery later.],
)

== Layout

#figure(image("geom_top.svg", width: 100%))

The motors do not sit end to end across the body, because two of them plus two wheels would be about 79 mm wide. Each motor lies across the body and drives one wheel, and the left and right motors sit side by side. As a result the right wheels are 12 mm closer to the lidar end than the left wheels.

Each motor has an encoder board at its back end that is 19 mm across, 9 mm more than the motor, and the cable leaves from that overhang. With the motor on its wide flat side the board would stand upright into the space the Pi needs. So each motor lies on its narrow side, 12 mm tall, and its encoder board points along the robot, away from the neighbouring motor: toward either end or into the middle gap. One of them sits beside the camera, which is why the camera is slightly off-centre.

#figure(image("geom_side.svg", width: 100%))

#grid(columns: (1fr, 1.25fr), gutter: 14pt,
  figure(image("geom_front.svg", width: 100%)),
  [
    *Height, from the floor*
    #table(
      columns: (1fr, auto),
      [Layer], [Top at],
      [Ground clearance under the motors], [10 mm],
      [Motors on their narrow side (12 mm tall, on the axle line)], [22 mm],
      [Printed tray deck], [24 mm],
      [Pi Zero, flat, no header], [about 30 mm],
      [Wheel tops], [32 mm],
      [Underside of the appliance], [38 mm],
    )
  ],
)

== Where the parts go

#table(
  columns: (auto, 1fr),
  [Part], [Position],
  [Camera], [Raspberry Pi Camera Module 3, at the camera end, facing outward between the two end wheels and below the wheel tops. It sits about 5 mm left of centre to clear a motor's encoder board. The board is 25 × 24 mm and screws to four standoffs on the tray's end plate, hole pattern 21 × 12.5 mm (Raspberry Pi's drawing, not measured).],
  [LED headlights], [Two white 3 mm LEDs, one above the other, in a tab beside the camera. It is dark under an appliance, so these are required.],
  [Printed tray], [One printed part, about 92 × 39 × 26 mm, between the wheels. Each motor sits in a pocket under the deck and is held up by one of two identical clamp bars, each with two M2 screws. The gearbox face rests against the side wall and the back end against a screw boss, so the motor cannot slide.],
  [Pi Zero 2 W], [Flat on four posts on top of the tray, hole pattern 58 × 23 mm (not measured), camera connector toward the camera end. No pin header; wires are soldered on.],
  [Motor driver], [Adafruit DRV8833 breakout, already on hand. Measured 25 × 17 mm and just under 3 mm thick. It stands upright in a slot across the robot just behind the lidar, without header pins. It is too big for the gap in the middle between the motor pairs.],
  [Lidar], [TF-Luna at the nose, facing outward, held by two M2 screws through its side ears into two pillars. Measured: 35 mm wide over the ears, body 26 mm wide and 13 mm deep, about 21 mm tall with the connector block, ear holes 2 mm at 30.5 mm centres and 9 mm above the underside. Its wires leave upward and pass over the driver to the Pi. Its underside is 5.75 mm off the floor, the lowest point of the robot.],
  [Tether], [Leaves from the lidar end, because it has to trail behind the robot on a mission.],
  [Capacitor], [Optional for version 1. If fitted, it goes in the gap between the motor pairs. It keeps motor start-up surges from resetting the Pi.],
)

== Sensors

#table(
  columns: (auto, auto, 1fr),
  [Sensor], [When], [Why],
  [Camera], [Version 1], [The whole point of the robot. Camera Module 3 is chosen over the AI Camera: it focuses by itself at close range, and this robot is driven by a person, so on-camera object detection adds little.],
  [Wheel encoders], [Version 1], [Built into these motors: about 700 counts per wheel turn (catalogue figure). They give speed control and distance travelled. Each needs two Pi input pins.],
  [LED headlights], [Version 1], [Not a sensor, but the camera sees nothing without them.],
  [Motion sensor (IMU)], [Version 1 if spare], [Tells the Pi when the robot is tilted, stuck or spinning in place. A small board fits on top beside the Pi's connectors.],
  [TF-Luna lidar], [Version 1], [The robot's face, mostly for looks. It measures one point from about 0.2 m to 8 m. On a mission it points back the way the robot came, so it reports roughly how far in the robot has gone, not what is ahead.],
  [Close-range distance sensor], [Version 2], [A small time-of-flight sensor at the camera end gives distance to an obstacle or the back wall, which is hard to judge from video alone.],
  [Thermal camera], [Version 2], [Finds warm animals and nests. The breakout on hand is 18 mm wide, so it only fits beside a much smaller camera module.],
  [Water contacts], [Version 2], [Two bare pads under the belly detect a puddle from a leaking fridge or dishwasher.],
)

Left out on purpose: lidar (too tall) and gas sensors (too tall and power hungry).

== Limits of this drawing

- Measured: the motors, the driver board, the Pi's height and the TF-Luna (its body height is scaled from photos). Not measured: the wheels, which are not bought yet, and the camera and Pi hole patterns.
- The tightest points are the 2 mm gap between same-side wheels and about 1.4 mm between the Pi and the wheel tops.
- The motor end stops assume the measured 30.5 mm runs from the gearbox face to the very back of the encoder board.
- The camera ribbon has to run from the camera end to the Pi's camera connector, so the Pi is turned with that connector toward the camera.
- A battery does not fit above the Pi. Adding one later will lengthen the robot or replace the capacitor space.
- A thin tether loses voltage at motor current. Use 22 AWG wire or thicker, or send a higher voltage and regulate on the robot.

== Next steps

+ Buy two pairs of 32 × 7 mm wheels. Everything else is on hand.
+ Measure a wheel and correct the model if needed.
+ Order one tray and two clamp bars in nylon, plus M2 self-tapping screws.
+ Assemble, drive it under the fridge on the tether, and test the Wi-Fi link.

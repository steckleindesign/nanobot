# Screws and small hardware (updated 2026-12-04)

Quantities are for ONE nanobot (rev E + deck, MG92B legs with the printed parts) and one Femtobot. Double the
nanobot rows for a second robot. Buy a few spares of each.

## To buy

Steel (zinc-plated) M2 pan-head machine screws on DigiKey come from BFirst Industrial, series "MPMS 002", in
5, 8 and 12 mm only (2026-12-04). The Essentra 50M020040P0xx screws are NYLON: do not use them on the hip
brackets or feet. Everything below is planned around 12 mm.

| Size | Type | Qty | Where it goes |
|---|---|---|---|
| M2 x 12 | pan head, steel machine screw | 29 + spares (buy about 40) | Paul 2026-12-04: one length for everything, because the 8 mm ones cost more. Hip brackets, 4 per leg (16): 4.4 mm of thread shows past each nut, alongside the servo case ends, clear of moving parts in the model; snug the nuts and re-check, or use threadlocker. AI Camera (4): about 4 mm shows behind the board, ending 1.5 mm past the deck's front edge, clear. Feet (4) and sticky pad (2): designed length. Lidar (3): only with spacers of 5 mm or less; check against the lidar's flange |
| M2 nut, 4 mm across flats | hex, steel | 29 | One for every M2 machine screw above (37 if the knee plates need new ones too) |
| spacer, 5 mm, 2 mm bore | plain, unthreaded | 3 | Under the lidar |
| M2 x 4 | pan head, SELF-TAPPING for plastic | 4 | Femtobot: Pi onto its posts (longer would hit a motor) |
| M2 x 5 | pan head, self-tapping | 2 | Femtobot: TF-Luna ears (longer would reach the driver board) |
| M2 x 6 | pan head, self-tapping | 4 | Femtobot: camera |
| M2 x 8 | pan head, self-tapping | 4 | Femtobot: motor clamp bars |
| M2.5 standoff, 22 mm, metal | female-female | 4 | Deck pillars. Optional at first: the nylon set can stand in (10 + 12 mm stacked), but metal before walking with the deck on |

Paul's M2 stock is not recorded yet; strike rows he already has.

## Already on hand (Paul, 2026-12-04)

| Size | Type | Needed | Have | Where it goes |
|---|---|---|---|---|
| M2.5 x 6 | machine | 14 | about 30 | Deck pillars top and bottom (8); Pi standoffs from under the deck (4); Pi's two rear holes (2) |
| M2.5 x 10 | machine | 6 | about 30 | Camera bracket arms onto the Pi's two front holes (2); thermal camera onto the bracket (4, in place of M2.5 x 8: about 2 mm of thread shows behind, clear in the model) |
| M2.5 x 4 | machine | 0 | about 30 | Spare; suits the Pi's two rear holes if a 6 mm screw bottoms out |
| M2.5 nut | hex | 4 | in the Adafruit black nylon M2.5 set | Thermal camera screws |
| M2.5 standoff, about 11 mm | female-female | 4 | nylon set (measure the Pi's socket stack first) | Under the Pi |
| M2 x 5 | flat head, machine | 8 | from the earlier knee plates (to confirm) | Knee link plates, 2 per leg |

Not listed: the hip servos bolt to rev E's 3 mm corner holes with the screws that come with the servos' horns.

Cables: 20-pin ribbon with 1.27 mm CONNECTOR pitch (0.635 mm wire pitch), socket both ends: Samtec
FFSD-10-D-06.00-01-N, DigiKey SAM8224-ND (the Adafruit 5294 is 2.54 mm connector pitch and does not fit); JST PH 2-pin jumper, plug both ends,
100 mm, pin 1 to pin 1 (Adafruit 4714 / DigiKey 1528-4714-ND; check straight vs crossed with a multimeter);
Qwiic cables (on hand); lidar cable (in the kit; check pin order against deck J3).

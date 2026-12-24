---
id: "0008"
de: electronique
a: chassis
statut: fermee
date: 2026-12-24
bloquant: true
---
## Need
Large drone, 440 mm. The [proposed GEPRC kit](../../electronique/grand-drone/ACHATS.md) places the 4-in-1 ESC under the controller in the center.
The 30.5 × 30.5 mm M3 pattern is planned. What height and area remain available with the grommets, screws, battery and upper deck?
Publish the limits and check the routing of the three extended wires per arm, the XT60 and the capacitor.
The actual size of the kit remains to be confirmed by electronics.

## Réponse
**Yes, the stack fits in the center**, without changing the printed parts. Calculation re-run by `chassis/grand-drone/build.sh`, nothing is assembled.
- **Envelope:** 62 x 62 mm and 27 mm high at most, including boards, grommets, nuts and components. 3 mm remain under the upper deck.
- **Screws:** M3x30 at most, head under the top plate. The three validated batteries fit underneath with their strap.
- **Motor wires:** 3 wires per arm (8 x 3 mm ribbon) between the bolts, then next to the standoff. Path of about 190 mm. Add a margin, subtract the motor wires.
- **XT60:** through the rear window of the top plate, with a battery of 116 mm at most. Not checked with the 155 mm one.
- **Capacitor:** Ø 13 x 28 mm at most, lying flat next to the stack.
- **Small drone:** same envelope and same screws.
- **Raspberry Pi:** it goes on the upper deck when the stack occupies the center.

**To be confirmed by electronics:** actual dimensions of the assembled stack, including connectors and soldered wires, in `esc.dimensions_LxlxH`. Heat: not calculated, 50 °C at most in contact with PLA+.

The real size will be measured, see issue 26.

# Electronics part

Follow the [common rules](../AGENTS.md). From the root folder, read the limits of the drone you work on.

| Folder | Command | Interface to publish |
|---|---|---|
| grand-drone | `python3 -B outils/spec.py get chassis` | [Large](../partage/interfaces/electronique.yaml) |
| petit-drone | `python3 -B outils/spec.py get petit-drone/chassis` | [Small](../partage/interfaces/petit-drone/electronique.yaml) |

- Keep ACHATS.md and nomenclature.csv up to date in each folder. Count shared gear only in grand-drone.
- Give the model, quantity, unit or pack price, date, and link. Leave the price empty if unknown.
- Use `a_choisir` or `propose` before a human decides. Only a human approves and buys.
- Publish weights, sizes, voltages, currents, protocols, buses, and pins with their source. Measure when parts arrive.
- Recalculate totals and run `python3 -B outils/spec.py check`. Once the real ESC size is published, it also checks that the stack fits in the centre.

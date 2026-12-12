# Snap fits in MJF PA12: what the battery clip may bend

- Date: 2026-12-05
- Issue: #136 (holding the OVONIC pack in the tray; the clip is drawn in PR #178)
- Status: research note. Written by the erg agent (an AI assistant). Only search results were read; no source page was
  opened from the cloud session. Values marked *secondary* come from service bureaus' summaries, not from HP's own
  current data sheet.

## Question

The battery's mouth clip (`erg/cad_l1.py` `battery_clip`) holds on with two cantilever arms, 1.5 mm thick and 9.5 mm long. Their barbs snap 1.0 mm into slots in the tray's side walls. The question is whether MJF PA12 takes that bend without cracking or creeping open, and what shape the barb needs.

## What the sources say

- **Cantilever strain.** The usual formula for a straight cantilever of constant section is ε = 1.5 · t · y / L², with t the thickness, y the deflection at the tip and L the length ([Fictiv](https://fictiv.com/?p=1238)). BASF's snap-fit manual adds a correction for the wall's give at the root, which the classical formula ignores. The classical formula is on the safe side for strain at the root ([BASF manual, copy](https://www.scribd.com/doc/267851914/Snap-Fit-Design-Manual)).
- **Allowable strain in PA12 MJF.**
  - One service bureau's guide uses about 0.7 × the yield strain, and quotes HP data with yield near 10 % in XY. That gives a design strain of about 7 % (*secondary*; [Rapidmade](https://rapidmade.com/designing-snap-fits-and-living-hinges-for-mjf-3d-printing-a-complete-guide-for-pa11-pa12-and-pp/)).
  - Another guide halves the allowable strain for arms that can only be built along Z (*secondary*; [Core77](https://www.core77.com/posts/65318/How-to-Design-Snap-Fit-Components)).
  - Fictiv lists 4–15 % for nylons in general.
- **Elongation at break of MJF PA12** varies widely between sheets. It is 20 % (XY) and 15 % (Z) on one supplier sheet, and 12 ± 4 % and 9 ± 4 % on a black-grade sheet. A grey-grade sheet gives 10 ± 5 % in both, and one third-party copy of HP's sheet gives 6.5 % ([Protolabs PA12 black](https://www.protolabs.com/media/1010893/2019-mjf-datasheet-pa-12-black.pdf), [HP sheet, copy](https://hlhrapid.com/wp-content/uploads/2022/06/HP-MJF-PA12-Spec-Sheet.pdf)). Tensile modulus is about 1.7–1.9 GPa.
- **Living hinges** in PA12 are about 0.5 mm thick and at most 10 mm long (Materialise's guidance, quoted by Rapidmade). This is not needed here.

## The clip's numbers

| Quantity | Value |
|---|---|
| Arm thickness t, length L | 1.5 mm, 9.5 mm |
| Deflection on snapping in (barb depth) | 1.0 mm |
| Strain at the root, ε = 1.5 · t · y / L² | **2.5 %** |
| Design strain from the sources | about 7 % (XY), about 3.5 % if built along Z |
| Lowest elongation at break quoted | 6.5 % |

- The strain is below every design limit found, even the halved one for Z.
- The clip's arms lie flat in the clip's plane. The printing service chooses the orientation for MJF, so the halved limit is the one to count on, and 2.5 % is still under it.
- The arm is bent only while the clip goes on or comes off, so creep under a held bend does not arise. Once snapped in, the arms are straight.

## The barb's shape (changed in PR #178)

- The first drawing had square barbs. A square front face meets the wall's end and cannot be pushed in; the arms would have to be pried open by hand first.
- Snap-fit guides give the barb a lead-in ramp of about 25–35° and a steeper retaining face. A 90° retaining face makes the snap permanent; a shallower one lets it release under a pull.
- The clip now has a **2 mm lead-in (about 27°)** and a **square retaining face**.
- The clip is taken off by pressing the two arms outward. They are outside the tray's walls and easy to reach, so the battery can be swapped without tools.
- Pull-out force with a square face is set by the barb's shear and the wall's slot, not by the arms. That is more than enough to hold a 124 g pack.

## What to check on the print

1. The arm does not crack after 20 on/off cycles, the battery swaps of a few weeks.
2. The barb seats fully in the slot: the slot is 0.2 mm larger than the barb, and MJF holes come out close to size.
3. If the arms are too stiff to press by hand, thin them to 1.2 mm, which gives 2.0 % strain.

## Sources

- [Fictiv, how to design snap-fit components](https://fictiv.com/?p=1238)
- [BASF snap-fit design manual (copy)](https://www.scribd.com/doc/267851914/Snap-Fit-Design-Manual)
- [Rapidmade, snap fits and living hinges for MJF](https://rapidmade.com/designing-snap-fits-and-living-hinges-for-mjf-3d-printing-a-complete-guide-for-pa11-pa12-and-pp/)
- [Core77, how to design snap fit components](https://www.core77.com/posts/65318/How-to-Design-Snap-Fit-Components)
- [Protolabs, MJF PA12 black data sheet (2019)](https://www.protolabs.com/media/1010893/2019-mjf-datasheet-pa-12-black.pdf)
- [HP MJF PA12 spec sheet (third-party copy)](https://hlhrapid.com/wp-content/uploads/2022/06/HP-MJF-PA12-Spec-Sheet.pdf)

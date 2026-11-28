# Prior work: rule-based leg coordination (Walknet) and graph-network policies

Date: 2026-11-28. Issue: #107. Written by an AI assistant during a scheduled run; not yet reviewed by the maintainer.

This note closes the two topics left open by the first research note
([2026-11-27-decentralized-legged-control.md](2026-11-27-decentralized-legged-control.md)): hand-designed rules that
coordinate per-leg controllers (Walknet), and learned policies built as graph neural networks over the body (NerveNet).
It changes no design decision.

**How far the statements were checked.** The summaries come from abstracts, publisher and project pages, and short
excerpts; the full texts were not read for this note. The content of the individual coordination rules in particular
was not checked against the primary source and is described only in general terms.

## Terms

- **Swing and stance**: the two phases of a leg's step: in the air moving forward (swing), and on the ground pushing
  the body (stance).
- **Graph neural network (GNN) policy**: a policy made of one small network per body part (a node of the body's graph),
  whose parts exchange learned values along the graph's edges (the physical connections) for a few rounds before
  each outputs its action.

## 1. Walknet: per-leg controllers coordinated by local rules

### Cruse (Trends in Neurosciences, 1990) and Schilling, Hoinville, Schmitz, Cruse (Biological Cybernetics, 2013)

[doi:10.1016/0166-2236(90)90057-H](https://doi.org/10.1016/0166-2236(90)90057-H) (the coordination mechanisms);
[doi:10.1007/s00422-013-0563-5](https://doi.org/10.1007/s00422-013-0563-5) (the review of Walknet,
[open copy](https://pmc.ncbi.nlm.nih.gov/articles/PMC3755227)).

- Structure: from studies of stick insects, one controller per leg decides only whether its leg swings or stands, and
  drives the leg's joints in that phase. Neighbouring legs influence each other through a small set of
  **coordination rules**. In general terms these shift a leg's moment of lifting or touching down depending on the
  state of its neighbours (for example, delaying a swing while a neighbour is in the air). The exact rules are in the
  1990 paper and the 2013 review.
- Reported (2013 review, abstract): the decentralized network coordinates up to 18 joints during stance, walks
  forwards and backwards over uneven ground and through curves, copes with the loss of a leg, and produces a
  continuum of gaits that is not programmed in but emerges from the rules.
- What is exchanged between legs: a few discrete or low-dimensional values about each neighbour's phase and position,
  in the order of a handful per leg pair, which is the same order as erg's messages (13 values).

### HECTOR: Walknet's ideas on a real hexapod (Frontiers in Neurorobotics, 2019)

[doi:10.3389/fnbot.2019.00088](https://doi.org/10.3389/fnbot.2019.00088) (review of the HECTOR platform).

- A hexapod of 13 kg and 95 cm, with 18 compliant actuators and electronics built for decentralized control.
- Reported (excerpts of the review and of a related dissertation, *secondary* for the details): Walknet could not be
  used on HECTOR as it was, because the robot needs to stay statically stable at all times. New coordination
  mechanisms were built on Walknet's concepts, adding static stability, joint limits and torque limits.

**Relevance to erg.**

1. **Same split, no learning.** Walknet splits control exactly as erg's split form does (one controller per leg,
   neighbours only) but with hand-made rules. It shows that neighbour-to-neighbour exchange of a few values is enough
   for coordinated, adaptive walking on six legs.
2. **The step from insects to robots is not free.** HECTOR needed rules for static stability and actuator limits on
   top of the biological ones. erg's four legs and trot are dynamically, not statically, stable, which is further
   from Walknet's setting than HECTOR is. Rules that rely on several legs always being on the ground do not carry
   over to a trot directly.
3. **A possible rule-based baseline.** erg's base controller (#71, a per-leg oscillator with foot placement and
   attitude reflexes) is already a hand-made split controller. Adding Walknet-style neighbour rules to it (for
   example, a leg delays its swing until the neighbouring leg on its own side has touched down) would give a non-learned split
   controller that uses the same messages. Comparing it with the learned split policy would show what learning adds.
   This is a suggestion for discussion; it would be a new comparison and needs a decision before it is planned.

## 2. Graph-network policies

### Wang, Liao, Ba, Fidler — NerveNet (ICLR 2018)

[Project page](https://www.cs.toronto.edu/~tingwuwang/nervenet.html),
[ICLR 2018 poster](https://iclr.cc/virtual/2018/poster/66).

- Structure: the policy is a graph neural network over the body's graph: each body part has its own small network;
  values are passed between connected parts for a fixed number of rounds before each joint's action is output. The
  weights are shared among parts of the same type.
- Reported (project page): on standard simulated walking tasks, about the same sample efficiency and final
  performance as an ordinary fully connected policy; better transfer to bodies of other sizes (for example, more
  segments of a centipede) and to bodies with disabled parts, in some cases without further training.
- What is exchanged: learned vectors, several rounds per control step, all inside one computer.

### Follow-ups already in the first note

Huang, Mordatch, Pathak (shared modular policies, ICML 2020) and Kurin et al. (Amorpheus, ICLR 2021) are summarized in
the first research note. Amorpheus found that, in its benchmarks, restricting communication to the body's graph did
not help, and that letting every part attend to every other did better.

**Relevance to erg.**

1. **Rounds of messages per step.** NerveNet passes messages several times within one control step, so information
   crosses the whole body before any action. erg's legs exchange **one** message per 20 ms step, and the information
   from a leg two hops away arrives two steps later. erg's split form is therefore closer to a graph network with
   one round per step and a delay, which is the physically possible version on separate boards. The literature
   found here does not measure what that costs; erg's comparison does (#41, #45).
2. **Shared weights.** erg's design record already shares one policy across the four legs (with a leg identifier),
   as NerveNet shares weights among parts of the same type.
3. **Transfer to a damaged body.** NerveNet's transfer to bodies with disabled parts is close to erg's expected
   advantage 1 (walking on when one leg's controller stops). In erg the leg is held, not removed, and the other legs'
   controllers keep running on their own boards, which is a different fault from a disabled part in simulation.

## What this suggests for erg (for discussion, not decided)

1. A rule-based split baseline (Walknet-style neighbour rules added to the base controller) could separate what the
   split structure gives from what learning gives. Recommended only if it can be added without changing the agreed
   training budget; it is a new comparison and needs the maintainer's decision.
2. When reporting erg's results, the closest learned counterpart is a graph-network policy limited to one round of
   messages per step with delay. Saying so places erg's split form among known methods without claiming novelty.

## Research list

With this note, the topics listed as not covered in the first three notes are all addressed, except a primary source
for ESP-NOW delay distributions (open from the hardware note), which is expected from Dyne's measurement on boards
(dyne#167).

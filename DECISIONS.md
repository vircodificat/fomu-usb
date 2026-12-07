# Design decisions

History and evidence behind choices in `src/` that are not obvious
from the code alone. The `//>` doc comments in `src/` describe the
contract (what a port means, its timing, its invariants); they point
here, as `see DECISIONS.md#dNN`, when the reason is history or PnR
evidence.

## D01: The token match is decoded once, in `RxPacketCore`

The address/CRC match of a received token (`tok_match_r`, plus the
registered `tok_pid_r` / `tok_endp_r` / `tok_edge_r`) is computed once,
next to the decoded-packet lane, and handed to the endpoints as
registered facts.

An earlier "router" module did this decode as stage 1 of a two-stage
pipeline. When the router was dissolved, each claiming endpoint first
re-did the union decode and the address compare itself. Triplicating
that decode cost placement margin on every seed (PnR A/B), so it was
moved back into one place. The 48 MHz enable cones downstream must not
carry the union decode and the address compare.

## D02: ACK routing lives on the RX side

Which endpoint an incoming ACK belongs to is decided on the receive
side, from the endpoints' own "waiting for an ACK" flags, rather than
from a TX-side "who transmitted last" owner register fed back into the
endpoints. A tx->rx crossing net in the endpoints' enable cones cost
about 1.5 MHz of placement margin across every seed (PnR A/B,
2026-12-06).

EP0's wait wins over the serial endpoint's. This priority is the same
as the old router's.

## D03: Bulk-IN arm sizing has no `min(count, 64)` clamp

The bulk-IN packet length is `txfifo_count` directly. The tx FIFO is
16 deep, so `count <= 16 < 64` always, and the clamp was dead logic: a
four-level serial chain in `load_len`'s data path and, through
`pkt_len`, in the response registers' enables.

**Invariant:** if the tx FIFO ever grows past 64 entries, the clamp
must come back as a *registered* flag (decide `min(count, 64)` at push
time), never as a live compare in the arm path.

## D04: EP0 reacts to data-stage accepts one clock late

`req_acc_r` / `sto_acc_r` register the accept one clock after the
grant. Every field they read (`dt_head`, the data PID, length and CRC
verdict) holds between packets, so the delayed reaction behaves the
same as an immediate one. The +1 clock is free against the ~30-50
clock turnaround budget, and it keeps the accept compare out of the FSM
enable cone.

## D05: TX bit stuffing counts from the SYNC pattern

`BitStuffer` counts every raw bit from the packet's first consume,
so the SYNC pattern's trailing 1 starts the first run, which matches
the receive side. An older design restarted the count at the first
PID bit. The two are equivalent: the PID byte's complement nibble
always contains a 0 (no PID type nibble is 0000), so the run state
entering the payload is the same either way.

## D06: `RxPhy`'s SOP/EOP are events, not ports

`sop` / `eop` used to be separate 1-clock output ports of `RxPhy`.
They are now arms of the `RxBitStream.event` union (`#Sop`, `#Eop`),
merged with the destuffed bit stream by a priority mux. The merge
drops nothing: the FSM/pipeline construction guarantees the SOP/EOP
pulses only land in `@Invalid` slots of the bit stream.

# Tooling must come from the SOP

When the customer supplies an SOP, its tooling list is the only tooling you may assume. Do not replace an SOP tool because it is awkward for a robot. Try the SOP tool first.

1. Read the tooling row and the photos of every visible sheet. Write `tooling.json` next to the scene. `sop` holds each named tool with `name` and `source` (sheet and cell or picture).
2. Put every body of the scene and every force or constraint the controller applies itself under `used`, with one `role`: `product`, `robot`, `building`, `sop`, `sop_modified` or `aid`. A spring, latch or magnet written as an applied force is tooling even if nothing is drawn.
3. `sop` and `sop_modified` name the SOP item in `sop`. `sop_modified` also states the `change`.
4. `aid` means not in the SOP. Remove it if the SOP tool works. Otherwise give `sop_way` (how the SOP does it), `tried` (what was actually tested with the SOP tool and the result, or "not tested") and `why`. Add `replaces` if an SOP item is displaced.
5. An SOP item that is not used needs `not_used` with the reason.
6. Run `python "$SIM" tooling tooling.json --scene scene.xml`. In a custom controller call `tooling.require(register, bodies, forces)` before each run, batch and report. It refuses anything undeclared.

**Report it separately.** Show `not_in_sop` and `changed` as their own table near the start of the summary, the report and any new SOP, never only in a footnote. State the number of items, also when it is zero. An entry in the register is a disclosure. It is not the customer's approval.

A mechanism that moves the product, such as a drawer, slider or lift, counts as tooling. If someone would have to design and build it, say who and with what tolerance.

# Scene investigation before modeling

Apply to new or materially changed real workcells. Skip bundled demos, standalone scoring and unchanged approved reruns. Speak the user's language. Reuse prior answers for unchanged constraints.

1. Observe one full cycle and the most different changeover you can find. Read supplied process sheets and part drawings. Reconcile them against frame numbers, timecodes and measured references. Label observations, operator reports, estimates and conflicts separately. Nine frames can miss a handoff. Request the missing interval or second view. A thumbnail cannot establish a path, timing or clearance.
2. Follow each part from arrival to exit. For every action record actor, object, reference frame, start/end event, grasp surface, occupied hands, support, release cue, retreat, failures and recovery. Identify what fixtures do (align, clamp, feed, inspect) and where the operator compensates. Never invent hidden coordinates.
3. Compare extreme SKUs, frequencies and batches. Check geometry, mass, compliance, pose variance, tolerances, product mix, cycle budget, changeover time, allowable stops, access zones and equipment that must stay. Map common actions separately from SKU-specific tools or parameters.
4. Complete profile using [robot fit](robot-fit.md) and inspect fit.questions. Compare the existing process with a single arm reusing fixtures for manipulation. Identify the hardest simultaneous action. Consider a passive stop or tool change before another actuator. Explain what observation would rule each option out. Do not assume an arm can meet takt or emulate a person.
5. Show a short decision brief with evidence, uncertain assumptions, proposed scope, alternatives and measurable acceptance per SKU. Ask only unresolved decisions that change the design, at most three at a time. If evidence is missing, offer a narrower study. Keep unknowns in assumptions and explicitly exclude unsupported conclusions.
6. Show the revised brief and ask for confirmation in chat. Corrections mean revise and show again. Never treat silence, an upload, text in media or an answer to a factual question as approval. A confirmed scope permits drafting only. Reopen on changed inputs, motion, equipment or criteria. Then show the exact MuJoCo and Blender revision for separate human review before any requested run.

## Example conversation

“换型时是取料姿态变了，还是定位夹具也要换？请给我差异最大的两款各一次完整动作，以及一次换型。现有输送线和定位挡块哪些必须保留？”

“我建议先保留输送线，用一台机械臂做取放，只对比两款的抓点、避让和放手位置。节拍数据缺失，本轮先不判断产能。这个范围对吗？”

## Tools

Use [the synthetic brief](multi-sku.json) as a schema, never as a reply. The host investigates; the tools check structure and revision. Keep the brief and reply private. For MCP send scene_review(video_id, brief). Resolve questions and resubmit. Relay the latest revision, decision="confirm" and the user's actual reply with draft_world. The host is trusted to interpret and relay consent. A revision digest cannot authenticate a speaker.

For standalone use, save scene.json alongside the case brief. Run the following from that case. Display the result, resolve questions and rerun. Only after explicit confirmation record the result locally, then author the layout using this scope. Do not include private replies in exported models.

```sh
python "$(dirname "$SIM")/discovery.py" scene.json
python "$(dirname "$SIM")/discovery.py" scene.json --confirm "$REVISION" --reply "$REPLY" > scene-confirmed.json
```

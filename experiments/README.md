# Follow the additional replays

The [signed optical alert replay](signed_optical_alerts/README.md) uses the original STAR-RIS allocator and SUMO drives with optical framing, signed messages and modeled RF pilot feedback. See [the paper experiments](../docs/reproduction.md) for the main optical and controller studies.

The [optical direction check](optical_direction_check/README.md) uses the same road and traffic to see where a car can send back through the panel in a separate turn.

The [optical reply and placement study](../results/optical_replies/README.md) then checks whether A can reply after the panel switches settings and whether moving the panel helps B reach C.

# Follow the paper experiments

C’s headlamps carry a message for A and B. The roadside panel gives each car a light path around the building. As the cars move, the controller needs to know how well each path will work by the time its next setting takes effect.

![Figure 3. The upper row shows how we train and validate a ridge model on simulated drives. The lower row shows how its corrected link estimates go into the exact allocator, which sets the reflected path for A and the transmitted path for B.](../figures/pilot_feedback_framework.png)

*Figure 3. How we learn a link correction and use it to set the active STAR-RIS.* [Full-size figure](../figures/pilot_feedback_framework.png)

**Before the replay.** We use SUMO for vehicle motion and a Python optical model for the links and test flashes. We train ridge regression to learn how far the optical estimate is from the simulated reference when the panel setting takes effect. On separate validation drives, we choose a margin to adjust the prediction before using it.

**As the cars move.** The controller uses the predicted vehicle positions and the latest available test-flash reading and its age. The ridge model corrects the estimate for that moment. The exact allocator uses the sizing rule to choose how many tiles and how much gain each path gets within one shared panel. On fresh drives, we compare on-time delivery to both cars and the modeled cost of tiles and gain.

| Guide | What it explains |
| --- | --- |
| [Study results](../results/README.md) | When both light paths work and what the learned correction changes in each test. |
| [Signed alert experiment](../experiments/signed_optical_alerts/README.md) | How C sends the alert by light and how A and B report back to the controller by radio. |
| [Optical direction check](../results/optical_direction_check/README.md) | Where a reply can use the panel when the cars send in separate turns. |
| [Paper results figures](../figures/paper_results/README.md) | The input tables and Python code for the two results figures. |
| [Equation map](equations.md) | How we calculate the links, size each path and choose the two settings together. |
| [Reproduction guide](reproduction.md) | The tools, drive splits and commands to repeat the tests shown here. |
| [Folder map](folder-map.md) | Where to find the code, inputs, figures and results behind each step. |

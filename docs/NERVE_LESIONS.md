# Nerve-Lesion Lessons (N1)

**What the lesson does:** choose a nerve or a branch, and the model loses every muscle that nerve supplies. The lesson shows which movements the hand can no longer produce.

**What it shows:** the **motor effect of removing these actuators in this model.**

**What it does not show:**
- sensory loss;
- atrophy or contracture;
- recovery or adaptation;
- anatomical variations;
- the level along the nerve where an injury happens.

## How to use it

1. Start the live server (`scripts/biohand.py live`) and choose **Live** in the viewer.
2. Open the **Anatomy** tab, then **Nerve lesion**.
3. Choose a nerve or branch, choose how shared muscles are treated, and press **Apply lesion**.
4. **What you see:**
   - the removed muscles turn grey and cannot be excited, in muscle mode and in neural mode;
   - the text lists the joint directions that keep less than half their active torque, weakest first.

**Lesion targets:** the 3 nerves and the 4 branches that the Gray 1918 links name:
- median, ulnar, radial;
- the anterior interosseous branch of the median;
- the common palmar digital branches of the median;
- the deep branch of the ulnar;
- the deep branch of the radial.

## Rules

| Question | Rule | File |
|---|---|---|
| Which actuators does a lesion remove? | Those of every part a matching link names. A muscle-level link means all its parts; a part-level link means only those parts (for example lumbricals 3–4 for the ulnar nerve). A nerve lesion matches all its branches; a branch lesion only links naming that branch | `simulation/lesions.py`, `data/anatomy/innervation.yaml` |
| Muscles supplied by two nerves | Flexor digitorum profundus: the 1918 source gives no split by digit. **"Keep"** (default) leaves it active; **"remove"** removes it. The two are bounds, not an answer | same |
| How does a lesion act? | Only on excitation: removed actuators get exactly zero, applied after every other limit. MuJoCo still computes their passive force | `neuromuscular/loop.py`, `livelink/core.py` |
| What is measured? | Active isometric torque capacity per joint and direction at the current posture: the sum of the positive (or negative) contributions of the available actuators at full activation. Exact for activation in [0, 1] (checked against a linear-programming solver) | `simulation/lesions.py` |

## Results at the neutral posture (`reports/N1/lesion_capacity.json`)

| Lesion (shared muscles kept) | Actuators removed | Joint directions below 10 % of intact |
|---|---|---|
| Radial nerve | 12 | Wrist extension; thumb extension at CMC, MP and IP; extension at all finger MCP and DIP joints; **supination** |
| Radial nerve, deep branch | 10 | As above, except wrist extension and supination |
| Ulnar nerve | 15 | Ulnar deviation of the index MCP (moving the index toward the middle finger) |
| Median nerve | 14 | Thumb IP flexion |
| Median, anterior interosseous branch | 2 | Thumb IP flexion |

**With shared muscles removed:**
- an ulnar lesion also loses DIP flexion of all fingers (PIP flexion stays through flexor digitorum superficialis, a median muscle);
- a median lesion also loses PIP and DIP flexion of all fingers, and pronation.

## Read these results with care

- **Supination is lost entirely with a radial lesion because of the model.** The supinator and biceps are not in the model, so the radially supplied extensors are its only supinators.
- **A median lesion loses almost nothing below 10 %**, because other muscles in this model can still move the same joint directions. **Capacity per joint direction is not dexterity.** Thumb opposition, which is lost clinically, involves several joints at once and is not measured here.
- **Every result depends on the model's moment arms.** These are compared with measurement only at the wrist and index MCP (P8).
- **The deep branch of the radial nerve keeps wrist extension here.** The source supplies ECRL and ECRB through the radial nerve itself, not the deep branch. ECU, supplied through the deep branch, is lost.

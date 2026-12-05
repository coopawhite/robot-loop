# The data problem: scaling, diversity and data quality for this cell

Roadmap chapter: **the data problem (scaling laws)**. Built and measured 4 December 2026, **simulator only**.
CPU only (two cores shared with five other jobs); budgets below. Nothing here has run on the real arm.

## 1. Scaling law for the place task (`datasci/scaling.py`)

**Setup.** The kit's own behaviour-cloning policy (`il/policy.py` ChunkMLP, 3 x 512, chunks of 10),
trained with the kit's own `il.train.train` (unchanged; 30 epochs, seed 0, its default 10 % of episodes held
back for validation) and evaluated with the kit's own `il.rollout.rollout_sim` (unchanged; 20 s limit) on
the **same 20 held-out seeds, 50000-50019**, which no demonstration uses (demos are seeds 20000-20299).
Training sets are **nested** random subsets of the 299 successful runs in `runs/demos_place` (one fixed
order: the 10 are inside the 25, and so on), so each point adds data to the one before.

```
python -m datasci.scaling point size:50 --episodes 20      # train + evaluate one point (resumable)
python -m datasci.scaling report                            # table, fit, SVG -> datasci/out/
```

**Budget.** 20 evaluation episodes per point (fewer than wanted: Wilson intervals are about +-20 points);
train 13-123 s and evaluate 85-535 s per point on the shared CPU; the whole sweep about 25 CPU minutes.

| Demonstrations | Success (simulator, 20 seeds) | Wilson 95 % |
|---|---|---|
| 10 | 5/20 (25 %) | 11 % to 47 % |
| 25 | 15/20 (75 %) | 53 % to 89 % |
| 50 | 16/20 (80 %) | 58 % to 92 % |
| 100 | 19/20 (95 %) | 76 % to 99 % |
| 200 | 19/20 (95 %) | 76 % to 99 % |
| 299 (all) | 20/20 (100 %) | 84 % to 100 % |

Fits on log10(demonstrations): a straight line gives +45 points per tenfold more data (R squared 0.81, but a
line must leave [0, 1]); a logistic fit by maximum likelihood gives logit(success) = -4.42 + 3.59 log10(n),
which crosses 90 % at about **70 demonstrations**.

<svg xmlns="http://www.w3.org/2000/svg" width="560" height="300" font-family="sans-serif" font-size="12">
<text x="60" y="18" font-size="13">Place task: success vs demonstrations (simulator)</text>
<line x1="60" x2="540" y1="255.0" y2="255.0" stroke="#ddd"/><text x="54" y="259.0" text-anchor="end">0%</text>
<line x1="60" x2="540" y1="198.8" y2="198.8" stroke="#ddd"/><text x="54" y="202.8" text-anchor="end">25%</text>
<line x1="60" x2="540" y1="142.5" y2="142.5" stroke="#ddd"/><text x="54" y="146.5" text-anchor="end">50%</text>
<line x1="60" x2="540" y1="86.2" y2="86.2" stroke="#ddd"/><text x="54" y="90.2" text-anchor="end">75%</text>
<line x1="60" x2="540" y1="30.0" y2="30.0" stroke="#ddd"/><text x="54" y="34.0" text-anchor="end">100%</text>
<text x="88.6" y="271" text-anchor="middle">10</text>
<text x="202.6" y="271" text-anchor="middle">25</text>
<text x="288.9" y="271" text-anchor="middle">50</text>
<text x="375.1" y="271" text-anchor="middle">100</text>
<text x="461.3" y="271" text-anchor="middle">200</text>
<text x="511.8" y="271" text-anchor="middle">300</text>
<text x="300.0" y="292" text-anchor="middle">demonstrations (log scale)</text>
<polyline points="60.0,202.5 68.1,198.3 76.3,193.9 84.4,189.2 92.5,184.4 100.7,179.3 108.8,174.1 116.9,168.8 125.1,163.3 133.2,157.7 141.4,152.0 149.5,146.3 157.6,140.6 165.8,134.8 173.9,129.2 182.0,123.5 190.2,118.0 198.3,112.6 206.4,107.4 214.6,102.3 222.7,97.4 230.8,92.6 239.0,88.1 247.1,83.8 255.3,79.8 263.4,75.9 271.5,72.3 279.7,68.9 287.8,65.7 295.9,62.8 304.1,60.0 312.2,57.5 320.3,55.1 328.5,52.9 336.6,50.9 344.7,49.0 352.9,47.3 361.0,45.8 369.2,44.3 377.3,43.0 385.4,41.8 393.6,40.7 401.7,39.7 409.8,38.8 418.0,38.0 426.1,37.3 434.2,36.6 442.4,36.0 450.5,35.4 458.6,34.9 466.8,34.4 474.9,34.0 483.1,33.6 491.2,33.3 499.3,33.0 507.5,32.7 515.6,32.4 523.7,32.2 531.9,32.0 540.0,31.8" fill="none" stroke="#999" stroke-dasharray="4 3"/>
<line x1="88.6" x2="88.6" y1="229.8" y2="149.5" stroke="#2a6fdb" stroke-width="2"/><circle cx="88.6" cy="198.8" r="4" fill="#2a6fdb"/>
<line x1="202.6" x2="202.6" y1="135.5" y2="55.2" stroke="#2a6fdb" stroke-width="2"/><circle cx="202.6" cy="86.2" r="4" fill="#2a6fdb"/>
<line x1="288.9" x2="288.9" y1="123.6" y2="48.1" stroke="#2a6fdb" stroke-width="2"/><circle cx="288.9" cy="75.0" r="4" fill="#2a6fdb"/>
<line x1="375.1" x2="375.1" y1="83.1" y2="32.0" stroke="#2a6fdb" stroke-width="2"/><circle cx="375.1" cy="41.3" r="4" fill="#2a6fdb"/>
<line x1="461.3" x2="461.3" y1="83.1" y2="32.0" stroke="#2a6fdb" stroke-width="2"/><circle cx="461.3" cy="41.3" r="4" fill="#2a6fdb"/>
<line x1="511.4" x2="511.4" y1="66.3" y2="30.0" stroke="#2a6fdb" stroke-width="2"/><circle cx="511.4" cy="30.0" r="4" fill="#2a6fdb"/>
</svg>

**What the curve shows.**
* Success climbs steeply from 10 to about 100 demonstrations, then flattens against the ceiling of this
  evaluation. Most of the gain is in the first decade.
* The failures change as data grows. At 10 demos, 15 failures: 3 never released ("still held") and 12
  ended far from the zone. From 25 to 200 demos the failures shrink to the same few hard seeds (50000, 50006,
  50008, 50016, 50019). Seed 50008 ("63 mm from the centre zone centre") fails at 25, 50, 100 and 200 demos and
  is solved only by the full set.

**What it does not show.**
* It is not a scaling law in the language-model sense: six points, 20 episodes each, one task, one
  simulator, and a ceiling at 100 %. With 20 episodes, 95 % and 100 % cannot be told apart, and "70 demos for
  90 %" has wide error bars (the 50-demo point's interval reaches 92 %).
* Equal epochs means the small sets get far fewer gradient steps (10 demos: 3 batches an epoch; all: 90).
  Part of the low-data penalty may be under-training, not too little data. The brief asked for equal epochs;
  equal steps would be the other fair choice.
* The demos come from one scripted expert, perfect part positions and the kit's guessed cell. Human teleop
  demos and camera noise would move every point down, and probably the knee to the right.
* Nothing here says how many **real** demonstrations the real arm would need.

## 2. Diversity at a fixed size (50 demonstrations)

Same training and evaluation; 50 demonstrations made of **L distinct layouts x 50/L demos each** (a layout
is the three parts, where they are and which goes where). Extra demos of a layout come from the same
scripted expert with different DART noise (`datasci/scaling.py demo_same_layout`, layout and noise seeded
separately, because `il/expert.py run_episode` draws both from one seed and would repeat a demo exactly).
L = 50 is the size:50 point above. Generating the 85 extra demos took about 5 CPU minutes, all 85 successful.

| Demos | Distinct layouts | Demos per layout | Success (simulator, 20 seeds) | Wilson 95 % |
|---|---|---|---|---|
| 50 | 5 | 10 | 4/20 (20%) | 8% to 42% |
| 50 | 10 | 5 | 10/20 (50%) | 30% to 70% |
| 50 | 50 | 1 | 16/20 (80%) | 58% to 92% |
| 10 (size sweep, for comparison) | 10 | 1 | 5/20 (25%) | 11% to 47% |
| 25 (size sweep, for comparison) | 25 | 1 | 15/20 (75%) | 53% to 89% |

<svg xmlns="http://www.w3.org/2000/svg" width="560" height="300" font-family="sans-serif" font-size="11">
<rect width="560" height="300" fill="white"/>
<text x="62" y="18" font-size="13">Success vs distinct layouts (simulator, 20 seeds each)</text>
<line x1="62" x2="430" y1="255.0" y2="255.0" stroke="#e5e5e5"/><text x="57" y="259.0" text-anchor="end">0</text>
<line x1="62" x2="430" y1="198.8" y2="198.8" stroke="#e5e5e5"/><text x="57" y="202.8" text-anchor="end">25</text>
<line x1="62" x2="430" y1="142.5" y2="142.5" stroke="#e5e5e5"/><text x="57" y="146.5" text-anchor="end">50</text>
<line x1="62" x2="430" y1="86.2" y2="86.2" stroke="#e5e5e5"/><text x="57" y="90.2" text-anchor="end">75</text>
<line x1="62" x2="430" y1="30.0" y2="30.0" stroke="#e5e5e5"/><text x="57" y="34.0" text-anchor="end">100</text>
<text x="62.0" y="270" text-anchor="middle">5</text>
<text x="124.4" y="270" text-anchor="middle">10</text>
<text x="206.8" y="270" text-anchor="middle">25</text>
<text x="269.1" y="270" text-anchor="middle">50</text>
<text x="331.5" y="270" text-anchor="middle">100</text>
<text x="430.0" y="270" text-anchor="middle">299</text>
<text x="246" y="290" text-anchor="middle">distinct layouts (log)</text>
<text transform="translate(14 142) rotate(-90)" text-anchor="middle">success %</text>
<polyline points="124.4,198.8 206.8,86.2 269.1,75.0 331.5,41.3 393.8,41.3 430.0,30.0" fill="none" stroke="#2a6fdb" stroke-width="2"/>
<circle cx="124.4" cy="198.8" r="3" fill="#2a6fdb"/>
<circle cx="206.8" cy="86.2" r="3" fill="#2a6fdb"/>
<circle cx="269.1" cy="75.0" r="3" fill="#2a6fdb"/>
<circle cx="331.5" cy="41.3" r="3" fill="#2a6fdb"/>
<circle cx="393.8" cy="41.3" r="3" fill="#2a6fdb"/>
<circle cx="430.0" cy="30.0" r="3" fill="#2a6fdb"/>
<rect x="440" y="30" width="10" height="10" fill="#2a6fdb"/><text x="454" y="39">1 demo per layout (size sweep)</text>
<polyline points="62.0,210.0 124.4,142.5 269.1,75.0" fill="none" stroke="#e0703a" stroke-width="2"/>
<circle cx="62.0" cy="210.0" r="3" fill="#e0703a"/>
<circle cx="124.4" cy="142.5" r="3" fill="#e0703a"/>
<circle cx="269.1" cy="75.0" r="3" fill="#e0703a"/>
<rect x="440" y="46" width="10" height="10" fill="#e0703a"/><text x="454" y="55">50 demos in total</text>
</svg>

* **Distinct layouts matter far more than repeats.** At a fixed 50 demonstrations: 5 layouts give 20 %,
  10 give 50 %, 50 give 80 %. The 5-layout set (10 repeats each) does no better than 10 demos of 10
  different layouts (25 %). Repeating a layout with new expert noise adds little the policy can use.
* Repeats are not worthless: 10 layouts x 5 (50 %) beats 10 layouts x 1 (25 %), but stays below 25
  distinct layouts with half the demos (75 %). The intervals overlap (30-70 % vs 11-47 %), so this is
  suggestive, not shown.
* Practical reading for teaching the real cell: when recording demos, move the parts and change the target
  between every demo. Ten demos of one setup are worth about one.
* Budget: 85 extra expert demos (about 5 CPU minutes), two trainings (21 s each), 2 x 20 rollouts (about 4 min).


## 3. Data quality tools (`datasci/quality.py`) and the data card for `runs/demos_place`

```
python -m datasci.quality runs/demos_place --out datasci/out/card_demos_place.md
```

For any runs folder: per-episode statistics; duplicates (identical seeds, identical start layouts,
near-duplicate cup paths with a mean gap under 3 mm); coverage of start layouts (map and grid occupancy);
outlier episodes (robust z over 3.5 **and** at least 25 % above the median: slow, jerky, hesitant, long path);
an action multimodality check; and a markdown data card. The card for the place demos (multimodality on
300 query frames, about 1 CPU minute):

#### Data card: `runs/demos_place`

* Episodes: 300 (299 successful, 1 failed); sources {'scripted': 300}; tasks {'place': 300}
* Seeds 20000 to 20299; recorded at 10 Hz in the simulator (MuJoCo, the kit's guessed cell layout), not on the real arm
* Total 25812 frames, 40.8 minutes

##### Per-episode statistics

| Statistic | min | median | p95 | max |
|---|---|---|---|---|
| frames | 76 | 86 | 94 | 98 |
| duration_s | 7.2 | 8.16 | 8.93 | 9.31 |
| path_mm | 668 | 844 | 990 | 1.1e+03 |
| mean_speed | 91.9 | 103 | 112 | 118 |
| peak_speed | 200 | 200 | 200 | 200 |
| jerk_mm | 11.8 | 12.5 | 13.7 | 15.3 |
| idle_frac | 0.112 | 0.157 | 0.195 | 0.22 |
| vacuum_switches | 2 | 2 | 2 | 2 |
| pick_attempts | 1 | 1 | 1 | 1 |

##### Duplicates

* repeated seeds: 0; repeated start layouts (same parts, positions and target): 0
* near-duplicate cup trajectories (mean gap under 3 mm): 0

##### Coverage of start layouts

* task part start positions fill 134 of 156 20 mm cells of the spawn area (86%)
* a random spawn point is a median 7 mm (95th percentile 14 mm) from the nearest start in the data
* targets: {'left': 102, 'back': 47, 'right': 77, 'front': 47, 'centre': 27}
* parts: {'purple_box': 36, 'red_cylinder': 14, 'red_box': 30, 'orange_cylinder': 17, 'yellow_box': 37, 'orange_box': 38, 'blue_box': 34, 'green_box': 29, 'blue_cylinder': 17, 'green_cylinder': 13, 'yellow_cylinder': 16, 'purple_cylinder': 19}

<svg xmlns="http://www.w3.org/2000/svg" width="420" height="420" font-family="sans-serif" font-size="10">
<rect width="420" height="420" fill="white"/>
<rect x="20.0" y="20.0" width="316.7" height="380.0" fill="#f4f4f4" stroke="#bbb"/>
<rect x="89.1" y="103.5" width="149.7" height="129.5" fill="none" stroke="#2a6fdb" stroke-dasharray="4 3"/>
<rect x="80.5" y="63.2" width="63.3" height="63.3" fill="none" stroke="#e0703a"/><text x="112.1" y="97.8" text-anchor="middle" fill="#e0703a">left</text>
<rect x="184.1" y="63.2" width="63.3" height="63.3" fill="none" stroke="#e0703a"/><text x="215.8" y="97.8" text-anchor="middle" fill="#e0703a">right</text>
<rect x="184.1" y="166.8" width="63.3" height="63.3" fill="none" stroke="#e0703a"/><text x="215.8" y="201.5" text-anchor="middle" fill="#e0703a">front</text>
<rect x="80.5" y="166.8" width="63.3" height="63.3" fill="none" stroke="#e0703a"/><text x="112.1" y="201.5" text-anchor="middle" fill="#e0703a">back</text>
<rect x="132.3" y="115.0" width="63.3" height="63.3" fill="none" stroke="#e0703a"/><text x="163.9" y="149.7" text-anchor="middle" fill="#e0703a">centre</text>
<rect x="45.9" y="25.8" width="51.8" height="46.1" fill="none" stroke="#e0703a"/><text x="71.8" y="51.8" text-anchor="middle" fill="#e0703a">bin_a</text>
<rect x="230.2" y="25.8" width="51.8" height="46.1" fill="none" stroke="#e0703a"/><text x="256.1" y="51.8" text-anchor="middle" fill="#e0703a">bin_b</text>
<circle cx="170.7" cy="121.4" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="99.7" cy="163.7" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="172.3" cy="105.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="189.9" cy="229.9" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="164.0" cy="147.1" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="198.0" cy="205.3" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="206.0" cy="103.5" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="137.4" cy="155.5" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="224.3" cy="231.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="157.5" cy="202.9" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="108.3" cy="180.0" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="122.1" cy="164.9" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="155.1" cy="111.0" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="208.4" cy="121.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="144.6" cy="231.8" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="205.1" cy="161.3" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="137.9" cy="124.1" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="139.5" cy="161.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="222.3" cy="134.3" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="203.9" cy="111.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="218.8" cy="111.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="190.9" cy="103.9" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="196.1" cy="163.0" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="119.8" cy="178.3" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="124.7" cy="130.5" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="229.9" cy="150.0" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="119.2" cy="224.5" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="105.0" cy="214.7" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="202.9" cy="167.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="224.4" cy="218.8" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="225.4" cy="206.2" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="225.8" cy="106.9" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="213.5" cy="132.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="120.1" cy="118.7" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="119.6" cy="167.7" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="99.6" cy="188.3" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="166.4" cy="225.5" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="132.6" cy="105.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="138.4" cy="233.0" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="115.2" cy="141.7" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="180.5" cy="228.4" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="124.8" cy="231.2" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="142.1" cy="136.2" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="115.5" cy="142.1" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="236.2" cy="222.0" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="151.6" cy="224.7" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="216.9" cy="144.5" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="227.6" cy="179.9" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="99.2" cy="216.0" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="201.4" cy="175.0" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="147.6" cy="214.7" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="103.3" cy="227.4" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="233.9" cy="113.1" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="134.6" cy="173.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="109.4" cy="167.7" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="179.9" cy="113.0" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="95.2" cy="133.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="134.7" cy="180.4" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="193.9" cy="143.5" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="150.3" cy="138.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="135.6" cy="212.2" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="217.3" cy="202.2" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="208.8" cy="201.7" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="110.8" cy="127.4" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="235.5" cy="165.7" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="229.9" cy="230.2" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="227.2" cy="113.4" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="199.1" cy="218.9" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="160.3" cy="163.0" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="119.5" cy="105.5" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="156.4" cy="191.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="110.9" cy="222.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="128.3" cy="220.4" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="213.5" cy="160.2" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="195.8" cy="106.5" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="151.9" cy="208.4" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="174.0" cy="211.5" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="103.0" cy="152.3" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="91.4" cy="187.3" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="203.4" cy="201.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="229.6" cy="114.3" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="210.8" cy="145.2" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="93.4" cy="218.9" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="127.0" cy="160.7" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="149.0" cy="120.3" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="104.1" cy="134.0" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="200.1" cy="149.0" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="121.7" cy="133.8" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="164.3" cy="125.1" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="220.9" cy="232.4" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="216.3" cy="229.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="199.9" cy="210.7" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="149.3" cy="183.1" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="237.0" cy="147.1" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="215.7" cy="206.5" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="206.1" cy="221.7" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="236.7" cy="224.2" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="140.6" cy="110.9" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="187.1" cy="179.2" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="161.5" cy="123.8" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="89.2" cy="125.0" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="237.7" cy="114.5" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="110.2" cy="104.2" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="175.8" cy="148.0" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="165.3" cy="180.7" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="151.6" cy="181.5" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="109.5" cy="137.5" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="171.1" cy="142.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="98.7" cy="113.4" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="89.5" cy="174.2" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="237.0" cy="178.9" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="129.4" cy="216.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="102.0" cy="158.4" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="131.2" cy="152.2" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="98.3" cy="205.4" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="215.3" cy="134.7" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="138.3" cy="107.7" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="171.1" cy="156.1" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="216.5" cy="175.8" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="127.6" cy="194.2" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="179.2" cy="105.4" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="217.1" cy="193.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="193.5" cy="125.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="155.8" cy="203.8" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="109.3" cy="152.7" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="171.1" cy="215.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="139.2" cy="210.3" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="109.0" cy="193.7" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="221.3" cy="127.8" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="238.0" cy="230.7" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="106.4" cy="110.0" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="202.4" cy="122.9" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="102.5" cy="196.5" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="183.2" cy="231.0" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="105.7" cy="180.8" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="230.7" cy="203.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="122.8" cy="116.5" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="159.4" cy="141.5" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="98.5" cy="147.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="194.1" cy="232.4" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="158.1" cy="124.5" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="181.9" cy="217.0" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="115.1" cy="108.7" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="158.3" cy="196.1" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="232.5" cy="228.3" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="184.0" cy="123.0" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="200.9" cy="106.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="128.6" cy="122.9" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="166.0" cy="184.1" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="172.5" cy="213.2" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="205.5" cy="128.9" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="116.3" cy="185.8" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="91.6" cy="177.8" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="209.5" cy="120.4" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="163.4" cy="113.2" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="183.2" cy="140.1" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="162.9" cy="203.1" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="113.5" cy="120.8" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="224.4" cy="104.0" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="200.8" cy="117.1" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="98.8" cy="212.3" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="98.9" cy="204.4" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="92.3" cy="147.8" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="157.9" cy="225.5" r="2.2" fill="#c0392b" opacity="0.7"/>
<circle cx="223.1" cy="106.2" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="177.3" cy="194.0" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="161.1" cy="231.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="223.2" cy="146.4" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="167.0" cy="122.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="215.7" cy="230.7" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="186.7" cy="209.3" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="122.0" cy="177.9" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="108.5" cy="228.3" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="94.2" cy="180.0" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="165.4" cy="120.8" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="98.4" cy="207.2" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="105.1" cy="119.8" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="107.6" cy="119.5" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="202.2" cy="168.2" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="191.8" cy="112.3" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="114.6" cy="105.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="182.5" cy="188.5" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="194.6" cy="209.0" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="188.8" cy="181.9" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="129.9" cy="231.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="179.4" cy="206.8" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="234.3" cy="197.1" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="126.8" cy="153.2" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="179.9" cy="183.2" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="93.0" cy="167.4" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="154.6" cy="212.7" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="114.9" cy="195.8" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="208.6" cy="139.4" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="92.9" cy="109.0" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="94.6" cy="173.5" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="129.5" cy="203.7" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="103.5" cy="205.7" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="207.3" cy="134.0" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="227.4" cy="200.5" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="129.7" cy="107.2" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="235.5" cy="163.2" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="189.2" cy="125.5" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="133.2" cy="195.4" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="151.6" cy="224.9" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="186.3" cy="150.0" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="176.4" cy="212.9" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="95.5" cy="172.3" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="123.8" cy="132.4" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="223.4" cy="197.9" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="182.4" cy="116.1" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="147.5" cy="218.5" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="191.3" cy="133.3" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="176.1" cy="184.9" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="222.8" cy="190.7" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="110.0" cy="186.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="118.7" cy="108.3" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="202.0" cy="120.7" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="91.0" cy="168.3" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="198.9" cy="153.9" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="193.2" cy="230.5" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="90.3" cy="114.4" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="238.1" cy="174.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="98.1" cy="209.2" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="158.2" cy="165.8" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="99.1" cy="105.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="186.4" cy="111.5" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="199.2" cy="209.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="192.8" cy="196.1" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="228.8" cy="144.9" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="214.0" cy="231.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="208.2" cy="199.8" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="134.3" cy="210.9" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="131.7" cy="135.3" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="214.0" cy="199.7" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="219.1" cy="205.5" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="203.6" cy="134.7" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="224.8" cy="120.4" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="126.6" cy="127.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="151.2" cy="131.9" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="132.1" cy="218.2" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="221.7" cy="203.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="182.4" cy="138.9" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="190.7" cy="195.7" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="235.4" cy="139.1" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="114.3" cy="147.8" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="212.0" cy="120.4" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="134.9" cy="230.8" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="227.0" cy="154.1" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="90.1" cy="153.3" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="196.6" cy="164.8" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="166.5" cy="215.3" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="229.4" cy="201.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="98.2" cy="218.0" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="139.2" cy="211.2" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="110.5" cy="118.1" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="188.7" cy="229.1" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="219.5" cy="222.9" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="129.0" cy="164.4" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="137.3" cy="139.5" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="176.0" cy="144.1" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="146.6" cy="172.0" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="91.4" cy="121.3" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="208.6" cy="162.4" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="149.3" cy="221.9" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="208.0" cy="116.9" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="145.8" cy="190.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="227.6" cy="219.9" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="164.4" cy="120.2" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="168.6" cy="120.4" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="219.2" cy="169.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="201.2" cy="116.1" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="226.2" cy="180.9" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="182.2" cy="114.5" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="226.3" cy="125.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="91.9" cy="151.1" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="238.7" cy="156.7" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="216.4" cy="208.8" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="189.0" cy="112.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="134.6" cy="164.9" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="105.4" cy="202.9" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="126.6" cy="167.1" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="122.9" cy="105.9" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="99.1" cy="224.0" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="226.5" cy="232.9" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="171.7" cy="115.7" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="108.1" cy="123.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="142.2" cy="183.4" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="193.2" cy="190.9" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="127.3" cy="182.8" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="188.3" cy="168.2" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="186.4" cy="221.7" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="93.9" cy="194.7" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="126.3" cy="194.1" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="91.5" cy="191.2" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="123.2" cy="137.3" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="113.8" cy="159.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="166.3" cy="223.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="159.6" cy="109.4" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="216.9" cy="167.6" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<circle cx="223.9" cy="106.5" r="2.2" fill="#3a9e5f" opacity="0.7"/>
<text x="20" y="14" font-size="12">Task part start positions (green ok, red failed); blue: spawn area; orange: zones</text>
</svg>

##### Outlier episodes (robust z > 3.5)

None.

##### Action multimodality

* 108 of 269 moving neighbourhoods (40%) have two clearly separate next-action modes (300 query frames, 20 nearest frames from other episodes each)
* of those, 22 are a choice between two directions of travel (modes more than 45 degrees apart) and 86 are move-or-pause / fast-or-slow (one mode near still): neighbours caught either side of a waypoint, where the expert stops and turns
  * frame 20448: modes [[-0.1, 18.4, -0.0], [-0.8, -0.1, 2.8]] mm per step, weights [0.8, 0.2], vacuum 1, holding 1
  * frame 6921: modes [[-15.4, -10.2, 0.0], [-1.3, -0.7, 3.8]] mm per step, weights [0.25, 0.75], vacuum 1, holding 1
  * frame 21010: modes [[0.0, -0.0, -5.6], [-0.0, 0.0, -0.1]] mm per step, weights [0.75, 0.25], vacuum 0, holding 0

##### Known limits

* Scripted expert with DART-style noise: one strategy, so little real multimodality; human teleop data will differ
* Perfect part positions from the simulator; the real cell's cameras add error
* Same three part shapes family (boxes/cylinders), one cup, one table layout


**Reading the card.** The set is clean and narrow. No duplicates, no outliers, every episode one pick and
one release, 86 % of the spawn area's 20 mm cells hold a start, and any spawn point is within about 14 mm of a
start in the data. The **multimodality** result is the interesting one. 108 of 269 neighbourhoods have two
separate next-action modes, but 86 of them are move-or-pause: frames either side of a waypoint, where the
expert stops, then turns. Only 22 are genuine direction choices. That is the averaging hazard of plain
regression BC (it would blend "stop" and "go"), and the reason the kit's policy predicts chunks of 10
actions with temporal ensembling (ACT) rather than one step. Human teleop data would add real strategy
modes (approach from the left or the right) that this scripted set does not have.

The first version of the outlier test (robust z alone) flagged 50 "jerky" episodes. The jerk values span only
11.8-15.3 mm, so the MAD was tiny and trivial differences scored z = 4 to 14. The test now also requires the
value to be 25 % above the median. A small example of a data tool being wrong in a plausible-looking way.

## 4. Cross-embodiment and egocentric human video for this arm (reading notes, not results)

**These are reading notes. Nothing in this section was run or measured here.**

* **Cross-embodiment datasets** (Open X-Embodiment and the policies trained on it, RT-X, Octo, OpenVLA;
  pi0 and GR00T-style generalist policies) pool demonstrations from many arms. What could transfer to a
  6-axis arm with a 42 mm suction cup:
  * scene and object understanding: where the parts are, which one is "the red block", task language.
    That is the vision-language half, and it is embodiment-independent;
  * coarse end-effector motion in Cartesian space: approach from above, lift, carry, set down. Most such
    datasets record end-effector deltas, which map onto this kit's cup-delta action (`il/dataset.py`) once
    frames and scales are aligned;
  * the pre-trained backbone as a starting point for fine-tuning on a few dozen of this cell's demos, the
    usual way such models are used (the kit's LeRobot / GR00T export, `il/export_lerobot.py`, exists for
    exactly this).
* What would not transfer, or would mislead:
  * **grasp semantics.** Almost all of that data is parallel-jaw grippers: closing fingers around an
    object, from the side, with width as the action. A suction cup needs a flat face at least as big as the
    lip, square to the cup, pressed a few mm, with the vacuum switched before lift, and releases by venting.
    "Gripper closed" is not "sealed" (this kit's world model had to learn seals separately, and still invents
    them). Grasp-point choice (`lab/grasp.py`) must stay cup-specific;
  * contact timing and force. Suction succeeds or fails on millimetres of offset and degrees of tilt
    (`lab/sim.py` seal test), below the precision of most cross-embodiment action labels;
  * joint-space actions from other arms (different kinematics, and the FANUC J2/J3 coupling, `docs/ROS2.md`);
  * the workshop: timber parts are porous, dusty and warped, which suction cares about and lab datasets
    rarely show.
* **Egocentric human video** (Ego4D, EPIC-KITCHENS and newer hand-object datasets; methods that retarget human
  hand motion to robots or learn affordances and object motion from video):
  * could transfer: which object to move, where it goes, the order of steps (task structure), and object
    trajectories (lift, carry, place) as goals for this arm's planner. The kit's "watch a person"
    teaching (`lab/watch.py`, `lab/teach.py`) is a small instance: it uses the motion of the parts, not of the
    hand;
  * could not: human hand poses and finger contacts have no counterpart on a single suction cup. A person
    pinches a thin part from its edge; the cup cannot. Retargeting hand trajectories gives approach
    directions at best;
  * the practical route for this cell: use human video (or the owner demonstrating at the bench) for
    *what* and *where*, and the kit's own skills, grasp planner and a few teleop demos for *how*.
* Implication for the scaling result above: if pre-trained cross-embodiment models deliver what they
  claim, the 70-demo knee would move left for the "where to go" part and not at all for "does the cup seal".
  The kit could test that by fine-tuning an exported LeRobot model on 10 and 25 demos and evaluating on the
  same seeds (not done here: no GPU).

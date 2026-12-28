// Charts of docs/design/image-pipeline.md, one per page. From the repository's root:
//   typst compile docs/design/assets/rig-image-pipeline/charts.typ 'docs/design/assets/rig-image-pipeline/chart-{p}.svg'
#set page(width: 260mm, height: auto, margin: 7mm, fill: white)
#set text(font: "DejaVu Sans", size: 9pt, fill: rgb("#191919"))
#set par(justify: false)

#let ink2 = rgb("#666666")
#let blue = rgb("#257de0")
#let orange = rgb("#f47230")
#let aqua = rgb("#00b894")
#let yellow = rgb("#f2a600")
#let grey = rgb("#8a8a8a")
#let small(b) = text(size: 7.5pt, b)
#let note(b) = text(size: 7.5pt, fill: ink2, b)
#let title(b) = block(below: 8pt, text(size: 12pt, weight: "bold", b))

// A box; its colour says where the data is
#let node(c, name, sub, h: 1.7cm) = rect(
  width: 100%, height: h, fill: c.lighten(82%), stroke: 1pt + c, radius: 4pt, inset: 4pt,
  align(center + horizon)[*#name* \ #small(sub)],
)
#let to(label) = align(center + horizon, stack(spacing: 2pt, small(text(fill: ink2, label)), text(size: 14pt, sym.arrow.r)))
#let down(label) = align(center + horizon)[#text(size: 13pt, sym.arrow.b) #small(text(fill: ink2, label))]
#let key(c, name) = box[#box(baseline: 1.5pt, width: 10pt, height: 9pt, fill: c.lighten(82%), stroke: 1pt + c, radius: 2pt) #small(name)]
#let places = [#key(grey, "camera or fixed video hardware") #h(10pt) #key(aqua, "GPU memory") #h(10pt) #key(orange, "CPU memory, small data only") #h(10pt) #key(blue, "file") #h(10pt) #key(yellow, "ROS topic")]

// ---------------------------------------------------------------- 1
#title[1. One pipeline, two sources]
#key(grey, "camera or fixed video hardware") #h(10pt) #key(aqua, "GPU memory") #h(10pt) #key(orange, "CPU, stamps only") #h(10pt) #key(blue, "file")
#v(4pt)
#grid(
  columns: (4.2cm, 1.1cm, 1fr, 1.1cm, 1fr, 1.1cm, 1fr, 1.1cm, 1fr, 1.1cm, 1fr), rows: (1.9cm, 0.5cm, 1.9cm), align: horizon,
  node(grey, "Live: cameras", "3 units, 6 lenses, 60 fps"),
  grid.cell(rowspan: 3, to("")),
  grid.cell(rowspan: 3, node(orange, "Pick", [by stamp: every set, or every second one], h: 2.6cm)),
  grid.cell(rowspan: 3, to("")),
  grid.cell(rowspan: 3, node(aqua, "Rectify", [only the picked ones; ZED SDK], h: 2.6cm)),
  grid.cell(rowspan: 3, to("")),
  grid.cell(rowspan: 3, node(aqua, "Match", [6 images of one instant: a frame set], h: 2.6cm)),
  grid.cell(rowspan: 3, to("")),
  grid.cell(rowspan: 3, node(aqua, "Queue", [live: drop the oldest \ replay: wait], h: 2.6cm)),
  grid.cell(rowspan: 3, to("")),
  grid.cell(rowspan: 3, node(aqua, "Track, estimate", [cuVSLAM, then IMU and wheel], h: 2.6cm)),
  [],
  node(blue, "Replay: SVO2 files", "from the bag; hardware decoder"),
)
#note[Only the source and the queue's rule know whether the run is live. Everything else is the same code. From Rectify on, the arrows pass a pointer, not pixels.]

#pagebreak()
// ---------------------------------------------------------------- 2
#title[2. Live run: who holds what]
#places
#v(4pt)
#rect(width: 100%, stroke: (paint: ink2, thickness: 1pt, dash: "dashed"), radius: 5pt, inset: 7pt)[
  #small[*Process: rig_localization.* The only program that opens the cameras.]
  #v(2pt)
  #grid(
    columns: (1fr, 2.1cm, 1fr, 2.1cm, 1fr, 2.1cm, 1fr), row-gutter: 3pt, align: horizon,
    node(grey, "3 cameras", "60 fps, exposure capped"), to("60 or 30 fps"),
    node(aqua, "6 rectified images", "5 buffers per camera, reused"), to("pointer"),
    node(aqua, "cuVSLAM", "motion since the last set"), to("a pose"),
    node(orange, "Estimator", "with IMU and wheel speed"),
    down("all 60 fps"), [], [], [], [], [], [],
    node(grey, "Video encoder", "H.265, both lenses in one picture"), to("16 MB/s"),
    node(blue, "SVO2 files", "packed into the bag afterwards"), [], [], [], [],
  )
]
#grid(
  columns: (1fr, 2.1cm, 1fr, 2.1cm, 1fr, 2.1cm, 1fr), row-gutter: 5pt, align: horizon,
  [], [], [], [], [], [], down("position, speed"),
  node(grey, "Robin-W lidar", "10 scans/s, over Ethernet"), to("raw scan"),
  node(aqua, "Lidar filters", "one container, CUDA"), to("small cloud"),
  node(aqua, "CUDA NDT", "own speed input: wheel and gyro"), to("position"),
  node(yellow, "Compare, show, record", "rig against NDT"),
)

#pagebreak()
// ---------------------------------------------------------------- 3
#title[3. How far the car moves between two frame sets at 3 m/s]
#let W = 15cm
#let cmax = 34
#let x(v) = v / cmax * W
#let row(name, cm, note_) = (
  align(right + horizon, name),
  box(width: W, height: 0.75cm)[
    #place(left + top, dx: x(13.9), line(angle: 90deg, length: 0.75cm, stroke: (paint: ink2, thickness: 1.2pt, dash: "dashed")))
    #place(left + horizon, rect(width: x(cm), height: 0.42cm, fill: blue, radius: (right: 4pt)))
    #place(left + horizon, dx: x(cm) + 4pt, box(fill: white, inset: 1.5pt, small[*#cm cm*]))
  ],
  align(horizon, small(note_)),
)
#grid(
  columns: (2cm, W, 1fr), column-gutter: 7pt,
  [], box(width: W, height: 0.45cm, place(left + top, dx: x(13.9) - 3.2cm, box(width: 6.4cm, align(center, note[13.9 cm works in simulation])))), [],
  ..row("60 fps", 5, "agreed rate; same step as simulation at 8.3 m/s"),
  ..row("30 fps", 10, "agreed rate; same step as simulation at 4.2 m/s"),
  ..row("15 fps", 20, "not tested anywhere"),
  ..row("10 fps", 30, "not tested; no camera mode"),
)
#note[Simulation: 5 km/h at 10 fps works (13.9 cm). About 80 cm fails. Nothing in between was tried. Blur, vibration and sharp turns are not in this picture.]

#pagebreak()
// ---------------------------------------------------------------- 4
#title[4. GPU load of a full live run, upper estimate]
#let G = 17.5cm
#let gx(v) = v / 120 * G
#let seg(v, c, dark: false, at: center) = rect(width: gx(v) - 2pt, height: 0.62cm, fill: c, inset: (x: 5pt), align(at + horizon, text(size: 7.5pt, fill: if dark { rgb("#0b0b0b") } else { white })[#v]))
#let bar(name, total, ..s) = (
  align(right + horizon, name),
  box(width: G, height: 0.85cm)[
    #place(left + horizon, stack(dir: ltr, spacing: 2pt, ..s.pos()))
    #place(left + top, dx: gx(100), line(angle: 90deg, length: 0.85cm, stroke: 1.4pt + rgb("#191919")))
  ],
  align(horizon)[*#total %*],
)
#let lk(c, n) = box[#box(baseline: 1.5pt, width: 10pt, height: 9pt, fill: c) #small(n)]
#lk(blue, "images: 60 fps, all rectified") #h(10pt) #lk(orange, "tracking") #h(10pt) #lk(aqua, "lidar filters") #h(10pt) #lk(yellow, "CUDA NDT")
#grid(
  columns: (3.4cm, G, 1fr), column-gutter: 7pt,
  [], box(width: G, height: 0.45cm, place(left + top, dx: gx(100) - 2cm, box(width: 4cm, align(center, note[100 % of the GPU])))), [],
  ..bar("tracking at 30 fps", 86, seg(28, blue), seg(30, orange), seg(23, aqua), rect(width: gx(5) - 2pt, height: 0.62cm, fill: yellow, inset: 0pt, align(center + horizon, text(size: 7.5pt, fill: rgb("#0b0b0b"))[5]))),
  ..bar("tracking at 60 fps", 115, seg(28, blue), seg(59, orange), seg(23, aqua, at: left), rect(width: gx(5) - 2pt, height: 0.62cm, fill: yellow, inset: 0pt, align(center + horizon, text(size: 7.5pt, fill: rgb("#0b0b0b"))[5]))),
)
#note[Percent of GPU time. Added up from parts measured one at a time; no run has had all four. Each part is counted at its highest: tracking as if its whole 9.8 ms were GPU work, the lidar's 22.8 ms per scan at a low clock. NDT's 5 ms per scan is its package's figure, not measured on car C.]

#pagebreak()
// ---------------------------------------------------------------- 5
#title[5. Roadmap]
#let stage(c, n, name, work, done) = rect(width: 100%, height: 4.2cm, fill: white, stroke: 1pt + c, radius: 4pt, inset: 6pt)[
  *#n #name* \ #v(1pt) #small(work) #v(1fr) #small[*Done when:* #done]
]
#let next = align(center + horizon, text(size: 13pt, sym.arrow.r))
#grid(
  columns: (1fr, 0.55cm, 1fr, 0.55cm, 1fr, 0.55cm, 1fr, 0.55cm, 1fr), align: horizon,
  stage(blue, "M1", "Record", [Cameras at 60 fps, lidar and wheel speed in one bag. Exposure capped.], [10 minutes standing and one slow drive pass the check]), next,
  stage(blue, "M2", "Replay", [The bag through the rig localizer at 60 or 30 fps, and through NDT.], [the same bag gives the same result twice, at both rates]), next,
  stage(blue, "M3", "Choose the rate", [Drives at 1.4, 2 and 3 m/s, each replayed at 60 and 30 fps. Resolution, after the capture card change.], [the lower rate that drifts at most 2 % at 3~m/s is known]), next,
  stage(blue, "M4", "Live, slow", [Localizer, NDT, view and recording together at 1.4 m/s.], [99 % of the sets are tracked before the next one; 5 loops in a row]), next,
  stage(blue, "M5", "Live, 3 m/s", [2, 2.5, then 3 m/s on the straights.], [5 runs in a row drift at most 2 %]),
)
#v(3pt)
#grid(columns: (1fr, 1fr), gutter: 8pt,
  note[*No driving needed:* M1's 10-minute run, all of M2, and the first test of M4 (record and track in one process).],
  note[*A driver needed:* M1's slow drive, M3, M4 and M5.],
)

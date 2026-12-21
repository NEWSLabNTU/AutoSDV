# AutoSDV starter environment

The desktop image is the quickest way to try AutoSDV. It opens a Linux desktop
in your browser, with RViz, a terminal, ROS 2 Humble, Autoware 1.5.0 and every
AutoSDV prerequisite already installed. You build and run your own checkout
inside it, so nothing but Docker goes onto your machine.

## Quick start

**Prerequisites**

- Docker: Docker Desktop on Windows or macOS, Docker Engine on Linux. On Docker
  Desktop, give the VM at least 8 GB of memory.
- Disk space for the image, which is tens of gigabytes.
- An NVIDIA GPU is optional. Without one RViz renders in software and the
  CPU paths below run unchanged; Apple Silicon and Intel Macs are both
  supported.

**Start it**

```bash
git clone --recurse-submodules https://github.com/NEWSLabNTU/AutoSDV.git
cd AutoSDV
./docker/desktop/autosdv.sh            # Linux, macOS
```
```powershell
.\docker\desktop\autosdv.ps1            # Windows (PowerShell)
```

The first run pulls `jerry73204/autosdv:desktop`. Then open
<http://localhost:6080>. Your checkout is mounted at `/workspace` in the
container, and the terminal starts there. Run the script again for a second
terminal in the same container; `--stop` (`-Stop` on Windows) removes it.
`--gpu` passes an NVIDIA GPU through on Linux.

**First things to try**, in the container's terminal:

```bash
just build              # build the workspace (a long first build on a laptop)
just sim planning       # Autoware planning simulator on the COSS Park map
just sim rc             # RC car simulator: the real vehicle interface plus a plant model
just demo run           # COSS NDT replay end to end: fetches the recording (~2.8 GB), launches, reports
```

In either simulator, set a goal with RViz's **2D Goal Pose** and press
**Engage**. RViz may draw nothing for about 90 seconds after start-up; that is
load time, not a failure.

**Without a GPU.** The planning and RC simulators need none. Anything that
localizes against the map should use the CPU matcher with perception off
(`pose_source:=ndt launch_perception:=false`), which also skips the 10-30
minute TensorRT engine build:

```bash
POSE_SOURCE=ndt just demo run     # the demo defaults to cuda_ndt
just coss logging-sim             # the recorded drive, CPU path by default;
just coss play-rosbag             #   replay it from a second terminal
```

`just coss download-rosbag` fetches the recording if the demo has not already.

**Learning more.** The AutoSDV book, <https://newslabntu.github.io/autosdv-book/>,
covers the platform, the sensors and the vehicle. The rest of this file is
reference: how the image is built, published and run, and why it is built
that way.

## The container images

One Dockerfile, two targets.

| target | what it is | who uses it |
|---|---|---|
| `base` | prerequisites, **no workspace**. The user's own checkout is bind-mounted at `/workspace` and built there. | the development container for a workspace that is not a full AutoSDV checkout |
| `desktop` | `base` plus the two setup steps that read the source tree (`ros-deps`, `range-libc`), after which the tree is deleted again -- **still no workspace** | anyone building a full AutoSDV checkout at `/workspace` |

Both open a browser onto a desktop with RViz and a terminal, with no ROS 2, no
Autoware and no AutoSDV build on the user's own laptop -- and, since
2026-09-24, none in the image either. The code is yours in both: it lives in
your checkout, your own editor is already looking at it, and it survives
`docker rm`. Everything a user writes belongs in that mount.

**Which to reach for.** `desktop` if the mount is an AutoSDV checkout: `just
build` works in it with no further install step. `base` if the mount is a
workspace that needs neither of the two extra steps (a plain ROS 2 workspace). Neither gives you a
simulation without a build; for that there is a third, frozen image:

```bash
./docker/desktop/autosdv.sh --image jerry73204/autosdv:sim
```

`jerry73204/autosdv:sim` is the desktop image as it was before 2026-09-24,
`/opt/AutoSDV` built in, preserved unchanged for a quick simulation
walkthrough and a live demo. It is a re-pointed manifest of the old
per-architecture images, not a rebuild, and nothing here rebuilds it -- if it
ever must be, the recipe is the old `desktop` stage in git history. Until that
date `desktop` **was** `:sim`: two checkouts in one container, `/opt/AutoSDV`
(nobody's) and `/workspace` (the user's), and the sourced one was the wrong
one. That is why the workspace came out.

```bash
./docker/desktop/build.sh                        # amd64 desktop, on this machine
TARGET=base ./docker/desktop/build.sh            # amd64 base
PLATFORM=linux/arm64 ./docker/desktop/build.sh   # arm64, ON THE ORIN
```

The tag follows the target (`autosdv:base-dev`, `autosdv:desktop-dev`) unless
`TAG=` says otherwise, so building one cannot quietly overwrite the other.

## Who the container runs as

Everything created through these images — colcon's `build/`, `install/` and
`log/`, a recorded bag, a file your editor did not make — is written into a
bind mount that belongs to your account on the host. So the container user is
bent to fit the host's UID/GID rather than the other way round: the launchers
pass `HOST_UID`/`HOST_GID`, and the entrypoint reconciles the built-in
`autosdv` account to them before dropping to it with `gosu`.

Without that, on Linux, those files land root-owned inside your own git
checkout: your editor cannot save, `rm -rf build` needs sudo, and git refuses
with `fatal: detected dubious ownership in repository at '/workspace'`. On
macOS (VirtioFS) and Windows (drvfs) ownership is mapped or masked and this is
a harmless no-op.

The **mount is never chowned**. Matching the uid is exactly what makes that
unnecessary, and rewriting the ownership of somebody's checkout from inside a
container is not a thing this does.

## Building the mounted workspace

In `desktop`, a full AutoSDV checkout mounted at `/workspace` builds as it does
on a workstation:

```bash
just build
just sim planning        # or just launch; both source your own install/
```

`base` omits the two setup steps that read `src/`, because it has no `src/`.
Before the first `colcon build` of a full AutoSDV checkout there:

```bash
./setup.sh --run --only ros-deps range-libc --yes
```

A workspace of your own packages needs neither — `colcon build` from
`/workspace/my_ws` sees that workspace's packages and nothing else, which is also what keeps a stray
`colcon build` from starting an 852-package Autoware build on a laptop.

```bash
docker run -it --rm -p 6080:6080 \
  -v "$PWD/data:/opt/AutoSDV/data" \
  -v "$PWD:/workspace" \
  -e HOST_UID="$(id -u)" -e HOST_GID="$(id -g)" \
  --shm-size=2gb --cap-add=NET_ADMIN \
  jerry73204/autosdv:desktop
# then open http://localhost:6080
```

Note that `/workspace` and `/opt/AutoSDV/data` are two different mounts.
`/workspace` is the checkout you work in, and in `:desktop` it is the only one
that matters: the maps and rosbags a launch reads are the checkout's own
`data/`, already inside the mount. The data mount is there for `:sim`, whose
prebuilt workspace **is** `/opt/AutoSDV` -- mounting the checkout over it would
shadow the prebuilt `install/` and break the `source install/setup.bash` every
shell in that image runs -- and the launcher passes both so one command serves
either image.

**For `:sim`, the `-v data` mount is not optional.** Maps and rosbags are
deliberately kept out of the image (`.dockerignore` excludes `data/`), so
without it the planning simulation comes up 33/34 with the map container half
empty:

```
PCD load failed: /opt/AutoSDV/data/COSS-map-planning/pointcloud_map.pcd
Composable node '/map/lanelet2_map_loader' crashed: killed by signal 11
```

`lanelet2_map_loader` **segfaults** on a missing map rather than reporting one,
so the first line a user reads is a crash, not the cause. `compose.yaml`
carries the mount already; this plain `docker run` form is the one that needs it
spelled out.

## Running it: one script, three platforms

The `docker run` line has grown past what anyone should type, and getting it
wrong fails in ways that do not name themselves. Use the launcher:

```bash
./docker/desktop/autosdv.sh          # Linux, macOS
```
```powershell
.\docker\desktop\autosdv.ps1        # Windows
```

**Run it again for a second terminal.** It starts the container the first time
and opens another shell in the same container every time after, which is what
the logging simulation needs: one terminal for the stack, one for the rosbag
replay. `--stop` / `-Stop` removes it.

Each shell it opens has ROS 2 and Autoware already sourced; `just build` and
`just launch` source your own `install/` themselves, and in `:sim` the prebuilt
workspace is sourced too. A shell without ROS 2 has no `ros2` command at all,
and the error says only `command not found`.

It also sets `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, without which a second
terminal cannot see the running stack at all -- see below.

### `--container-mode observable`

Pass it to every `play_launch` invocation inside the container. Measured on the
logging simulation, same image, same host:

| `--container-mode` | processes | memory |
|---|---|---|
| `isolated` (the default) | 126 | **4.56 GiB** |
| `observable` | **49** | **2.05 GiB** |

The default forks one process per composable node. On a Docker Desktop VM with
its default memory allocation that is enough to get nodes OOM-killed, which is
how it was first reported -- from an Apple Silicon machine, where the VM is the
only memory there is. It is not a flag the launcher can set for you: it belongs
to `play_launch`, not to `docker run`.

## Sharing the files offline (optional)

For an event, or a site with slow internet: many laptops pulling from Docker
Hub at once does not work: the amd64 image is
**14.34 GB compressed** and the arm64 image **5.37 GB** (measured on the
prebuilt image, now `:sim`; the current `desktop`, which drops the build, has
not been re-measured), and Docker Hub rate limits per address. Export once,
serve locally.

```bash
OUT_DIR=/srv/autosdv ./docker/desktop/export-images.sh          # both, + the recording
OUT_DIR=/srv/autosdv ./docker/desktop/export-images.sh amd64    # one arch
OUT_DIR=/srv/autosdv ROSBAG=0 ./docker/desktop/export-images.sh # images only
./docker/desktop/serve-images.sh /srv/autosdv                   # serve them
```

**The recording comes out with them**, because the image alone does not get a
user through the replay: the logging simulation and `just demo run` are
`ros2 bag play`, and a user who has loaded the
image but has no recording is stuck exactly as badly as one who never got the
image -- except that it looks like their own mistake.
`outdoor_20251226_153115.zip` is 1.7 GB, and every copy would otherwise cross
the site uplink, one user at a time.

The script looks for the archive in four places before it will download
anything: `ROSBAG_ZIP=`, the output directory, `data/rosbags/`, and an unpacked
`data/rosbags/outdoor_20251226_153115/`, which it re-zips. That last one is the
normal state of a machine that has run the simulation -- `just bag download`
deletes the archive after extracting it -- so a workstation that already holds
the bytes never fetches them twice. Failing all four it calls `synology-dl`,
reading the share URL out of `scripts/rosbag/download-test-rosbag.sh` rather
than repeating it.

`serve-images.sh` lists what it is about to serve, with sizes, so an export that
did not finish is visible before anyone starts downloading, and prints the
URL for every usable interface -- a machine handing out files usually has
several addresses and only one of them is the one users can reach. Docker
and virtual bridges are filtered out. `PORT=8080` overrides the port.

gzip rather than zstd or xz, though both compress better: `docker load`
decompresses gzip itself, so a user needs no decompression tool -- which
matters most on Windows, which ships none.

The saved image is tagged `jerry73204/autosdv:desktop`, the multi-architecture
name, not `:desktop-amd64`. What a user loads has to carry the tag the
launchers and docs already use, or `docker run` reports "image not found" on a
machine that demonstrably has the image.

### Sharing a different image

`AUTOSDV_VARIANT` selects which one, `desktop` by default:

```bash
OUT_DIR=/srv/autosdv AUTOSDV_VARIANT=base ./docker/desktop/export-images.sh
```

The files are then `autosdv-base-<arch>.tar.gz` and
`AutoSDV-base-for-…​.tar.gz`, so two exports can share one directory without
either being mistaken for the other. Setting `AUTOSDV_IMAGE` instead works too;
the variant is read back out of it, so the name on the file and the bytes in it
cannot disagree.

The recording is fetched only for `desktop`. `base` is the getting-started export and
turtlesim replays nothing, so it would be 1.7 GB of a file nobody using it
opens. `ROSBAG=1` forces it if a workspace needs both.

### User instructions

Two files are published, named for the laptop rather than for the instruction
set, because "arm64" is not something to ask users to determine about
themselves:

| Their laptop | File |
|---|---|
| Windows, Linux, **Intel** Mac | `AutoSDV-for-Windows-Linux-and-Intel-Mac.tar.gz` |
| **Apple Silicon** Mac (M1-M4) | `AutoSDV-for-Apple-Silicon-Mac.tar.gz` |

Apple menu > About This Mac settles which Mac they have. For a `base` export
the same two rows read `AutoSDV-base-for-…` instead.

Plus `outdoor_20251226_153115.zip`, which everyone needs -- including users
installing natively on Ubuntu 22.04, who take no image at all. It unzips into
`AutoSDV/data/rosbags/`, the same destination on both installation paths,
because `autosdv.sh` mounts the repository's `data` directory into the
container. It is unzipped on the laptop, not inside the container.

Three steps, identical on every platform -- terminal on macOS and Linux,
PowerShell on Windows:

```bash
curl -O http://SERVER:8000/AutoSDV-for-Windows-Linux-and-Intel-Mac.tar.gz
docker load -i AutoSDV-for-Windows-Linux-and-Intel-Mac.tar.gz
docker images jerry73204/autosdv
```

`SERVER` is the serving laptop's address on the local network -- its real
address, not `localhost`. `ip addr` on Linux, `ipconfig getifaddr en0` on
macOS. They can equally click the link in a browser and load the file from
their Downloads folder.

The third command should show a line tagged `desktop`. After that,
`autosdv.sh` / `autosdv.ps1` finds the image locally and pulls nothing.

`READ-ME-FIRST.txt` is written into the same directory and repeats all of the
above, for a user who reaches the file listing with no other context.

**If `docker load` fails with a tar or gzip error, the download was
incomplete** -- download it again rather than retrying the load. A checksum is
published beside each file for anyone who wants to confirm first:

```bash
sha256sum -c AutoSDV-for-Windows-Linux-and-Intel-Mac.tar.gz.sha256   # Linux
shasum -a 256 -c AutoSDV-for-Windows-Linux-and-Intel-Mac.tar.gz.sha256   # macOS
Get-FileHash AutoSDV-for-Windows-Linux-and-Intel-Mac.tar.gz -Algorithm SHA256   # Windows
```

### One thing to watch when sharing these

The file a user needs follows their **processor**, and a Mac shell can
disagree with Docker about that: under Rosetta a terminal reports `x86_64` on
an Apple Silicon machine. A user who checks with `uname -m` and picks the
Intel file gets a working but emulated image that runs at a fraction of the
speed, with nothing on screen to say why. "About This Mac" does not have that
failure mode, which is why the table above asks for that instead.

If someone ends up with the wrong one, `docker images jerry73204/autosdv` and
`docker image inspect jerry73204/autosdv:desktop --format '{{.Architecture}}'`
show which was loaded.

## The two architectures are two platforms, not one image twice

This is the thing to understand before changing anything here.

| | amd64 | arm64 |
|---|---|---|
| Runs on | Windows, Intel Mac, Linux | **Apple Silicon** |
| Built on | any x86 machine | **a standard Ubuntu 22.04 arm64 server** |
| Base image | `nvidia/cuda:12.8.1-cudnn-devel-ubuntu22.04` | `ubuntu:22.04` |
| Autoware | `1.5.0-2ubuntu2204` | **`1.5.0-2jetpack62`** |
| CUDA / TensorRT | NVIDIA's x86 CUDA repository | **the Jetson repository** |

**The arm64 image is a Jetson-flavoured image that happens to run on Apple
Silicon.** It is not a generic-arm64 build, because there is no generic-arm64
Autoware: the only arm64 localrepo NVIDIA and this project publish is the
JetPack one. It works off a Jetson because JetPack 6.2 is Ubuntu 22.04
underneath and Apple Silicon is arm64.

Two consequences that are easy to get wrong:

- **Do not use `nvidia/cuda`'s arm64 tag as the BASE IMAGE.** It exists, and it
  will build. But it is the SBSA (server-ARM) platform, and pairing SBSA CUDA
  with JetPack Autoware packages mixes two platforms in one image. Plain Ubuntu
  plus the Jetson repository keeps it on one.

  **This is a rule about the base image, not about the build machine.** The
  arm64 image is built on a standard Ubuntu 22.04 SBSA server, and that is
  fine: SBSA is the host's platform, not the image's. Nothing from the host
  enters the image -- the base is `ubuntu:22.04` from Docker Hub and every
  Jetson-flavoured package is fetched from the Jetson repository inside the
  container. What is forbidden is putting SBSA *CUDA packages* in the image,
  and no step does that.
- **"Supported arm64 host" and "arm64 build machine" are different questions.**
  The only arm64 platform this project supports *running* AutoSDV on is the
  Orin. Building the image is unrelated: it takes nothing from the host except
  its instruction set, so an SBSA server produces the same image an Orin would,
  usually faster.

  A Jetson is arguably the *worse* builder. JetPack installations commonly set
  `nvidia` as Docker's default runtime, which injects the host's Tegra
  libraries into every container -- including the ones `docker build` runs. An
  image built that way can pick up JetPack libraries that are not in any of its
  layers, and it then fails on Apple Silicon, where they do not exist. A plain
  Ubuntu server has no such runtime and cannot leak anything. If you do build
  on a Jetson, check `docker info | grep -i runtime` first.

## Building the arm64 image

Built on **a standard Ubuntu 22.04 arm64 (SBSA) server** -- not on a Jetson,
and not on the x86 workstation. The reason is only speed: arm64 under qemu on
an x86 host compiles the entire ROS 2 workspace through emulation and takes
hours. `build.sh` warns when it detects that.

**The build host does not have to be, and here is not, a Jetson.** Everything
Jetson-flavoured about this image -- the `jetpack62` Autoware localrepo, the
Jetson apt repository for CUDA and TensorRT -- is fetched from the network
INSIDE a plain `ubuntu:22.04` container. The host contributes its instruction
set and nothing else, so an SBSA server and an Orin produce the same image.
Either way it targets Apple Silicon and is never run on a Jetson.

```bash
# on the arm64 server
cd ~/AutoSDV
git pull
PLATFORM=linux/arm64 ./docker/desktop/build.sh
./docker/desktop/publish.sh push
```

Being on SBSA does not make it an SBSA image: `container.desktop_base_arm64` is
`ubuntu:22.04`, and the rule against `nvidia/cuda`'s arm64 tag is about that
base-image choice, not about the machine doing the building.

## Publishing: one tag, every platform

A user types the same line on every machine they own:

```bash
docker pull jerry73204/autosdv:desktop
```

That tag is a **manifest list**, and the client resolves it by its own platform:

| Host | Docker asks for | Gets |
|---|---|---|
| Windows (Docker Desktop / WSL2) | `linux/amd64` | the amd64 image |
| Linux x86 | `linux/amd64` | the amd64 image |
| macOS on **Intel** | `linux/amd64` | the amd64 image |
| macOS on **Apple Silicon** | `linux/arm64` | the arm64 image |

Apple Intel needs nothing special -- it is an amd64 machine.

Each architecture is built and pushed natively on a machine of that
architecture, then the two are joined registry-side:

```bash
./docker/desktop/publish.sh push     # on the amd64 workstation
./docker/desktop/publish.sh push     # on the arm64 machine -- same command
./docker/desktop/publish.sh link     # on either, once both are pushed
./docker/desktop/publish.sh check    # what is published right now
```

`push` reads the architecture off the image itself and picks
`:desktop-amd64` or `:desktop-arm64` accordingly, so the operator types the
same thing in both places. Neither machine has to reach the other, or even be
up at the same time.

**Publish amd64 first and link it alone.** `link` writes a valid single-entry
index, so amd64 users can start straight away; re-running it when the arm64
build lands updates the same tag in place, and nobody changes what they type.

`publish.sh` refuses a flattened image. A single layer cannot download in
parallel or resume, so a pull that dies at 90% on a slow or shared link starts over --
see the flatten note in `build.sh`.

It uses `docker buildx imagetools create` rather than `docker manifest create`:
the former is GA where `docker manifest` is still experimental, works purely
registry-side by digest without pulling either image, and writes an OCI index
correctly.

The repository and tag live in `versions.yaml` (`container.desktop_repo`,
`container.desktop_tag`), not in the script.

## What is established, and how

Every row here was measured, not assumed. The design rests on them.

| Claim | Evidence |
|---|---|
| No NVIDIA **driver** is needed | `readelf -d` over every shipped library: **0 of 840** amd64 and **0 of 1053** arm64 link `libcuda.so.1` |
| Only the runtime is needed, and only by perception | 6 amd64 / 9 arm64 libraries link `libcudart`; all are perception |
| JetPack's arm64 CUDA installs on plain Ubuntu arm64 | probe against `repo.download.nvidia.com/jetson r36.4`: `cuda-cudart-12-6` pulls three config packages, `libnvinfer10` pulls **nothing** |
| TensorRT 10.3 matches what Autoware links | Autoware needs `libnvinfer.so.10`; the Jetson repo serves 10.3 |
| Only `zed_components` needs the ZED SDK | `zed_wrapper`, which the TF path xacros, builds without it |
| Software rendering is fast enough | 2 fps stock, **31 fps** with the map point cloud hidden; see [the report](../../docs/reports/gpu-less-simulation-and-rviz.md) |

## Design decisions worth not re-litigating

**It runs `setup.sh`, not a parallel install list.** A separate list would drift
from the one the book teaches, and the container's value is that it is a clean
machine running the documented procedure. Two steps are skipped because a
container cannot do them: `cyclonedds-sysctl` (`net.core.rmem_max` is not
namespaced) and `multicast-lo` (no systemd). The entrypoint checks the first
and sets the second.

**Nothing is patched around in the Dockerfile.** When the image fails because
a setup step is broken on a clean machine, the fix goes in the step, not here.
There were two `COLCON_IGNORE` workarounds during development and both were
removed once the underlying packages learned to skip themselves. A package
added here to get the build moving hides the same gap on a user's laptop,
which is the machine this image exists to stand in for.

**The workspace is not built in** -- reversed on 2026-09-24. It used to be, so
that a user reached a running simulation in minutes rather than watching
colcon for forty; the cost was two checkouts in one container, `/opt/AutoSDV`
(nobody's) and `/workspace` (the user's), with the sourced one the wrong one,
and that confusion outweighed the forty minutes. Every user mounts
their own checkout and builds it. The prebuilt image is frozen as
`jerry73204/autosdv:sim` for the one audience that wants the simulation without
a build -- a quick simulation walkthrough and a live demo.

**Graphics are decided at run time.** The container always runs TurboVNC and
serves it over noVNC, so the run command is identical everywhere; the
entrypoint picks the fastest renderer the host exposes (Mesa d3d12 on WSL2,
VirtualGL on a Linux GPU, software otherwise) and says which it chose. macOS
always lands on software: Hypervisor.framework exposes no vGPU to a container
and no flag changes that.

**`Dockerfile.dockerignore` excludes `setup/.markers`.** `setup.sh` imports
those as "already installed", so a build that copied a developer's markers
would skip ROS 2 and Autoware entirely and produce a broken image with no
error. The Dockerfile deletes them too, because a mistake there is silent.

## State of play, and what the amd64 build taught

The amd64 image has not completed a build yet. That is not a warning sign
about the design -- every failure so far has been a real defect in the
clean-install path, fixed at source, and the build reaches further each time:

| Attempt failed on | Fixed by |
|---|---|
| host `setup/.markers` copied into the image | `Dockerfile.dockerignore` + a defensive `rm` |
| `range-libc`: no Cython | the step installs `cython3` and `python3-dev` |
| `cyclonedds-sysctl` ran despite `--skip` | `--skip` accumulates (`action="extend"`) |
| `blickfeld_driver`: SDK hard-required | skips itself |
| `zed_components`: SDK and CUDA hard-required | skips itself |
| `autoware-debian`: no `libnvinfer10` | the `tensorrt` step |
| `rosdep update` fetch failure | three retries |

**Expect the same shape on arm64.** Every one of these was a package or step
assuming something the developer's machine happened to provide. The Orin has
JetPack, so it will provide things an Apple Silicon container will not -- which
is the same trap in a new place.

### Two mistakes worth not repeating

Both of mine, and both cost a build cycle.

**A skip that fails in its own right.** Twice, a package taught to skip itself
failed while skipping:

- `zed_components` called `ament_package()` at a point above where the file
  finds `ament_cmake`, giving `Unknown CMake command "ament_package"`
- `blickfeld_driver` used `find_package(... QUIET full)`, but a bare word is
  only a component after `REQUIRED` or `COMPONENTS`, giving
  `find_package called with invalid argument "full"`

In both cases the skip's warning still printed, so the log read as though the
skip had worked. Check the exit status, not the message.

**Testing the skip on a machine that has the dependency.** This workstation has
the ZED SDK, CUDA, Cython and TensorRT -- every dependency whose absence broke
something. A local `cmake` run took the normal path and reported success,
proving nothing. Verify a skip in a container that genuinely lacks the thing,
or in an isolated CMake snippet.

## Size

Everything in this section was measured on the image that still carried the
build, now `:sim`. The current `desktop` drops `src/`, `build/` and `install/`
as well and has not been re-measured.

The first working image was **34.8 GB**, which is not a number a user pulls.
Measured from inside it, most of that was not the workspace:

| What | Size | Why it was there |
|---|---|---|
| Autoware localrepo pool | 1.9 GB | the 333 debs, still unpacked after being installed |
| the localrepo `.deb` | 1.9 GB | the download it was unpacked from -- a third copy |
| `libnvinfer_builder_resource_win.so` | 1.9 GB | TensorRT's **Windows** engine-builder resource |
| CUDA static archives (`*.a`) | 3.6 GB | from the `devel` base; nothing loads them at run time |
| Nsight Compute | 1.1 GB | a profiler, from the same base |
| `~/.cargo/registry` + rustdoc | 1.3 GB | crate sources and documentation |

All are now deleted by the Dockerfile, and the first three in the same `RUN` that
created them -- **a deletion in a later layer reclaims nothing**, it only writes
a whiteout while the bytes stay in the image. The last three arrived in the base
image, whose layers this build does not own, so they need `FLATTEN=1`.

**Measured on the first build that carried all of it: 34.8 GB -> 26.7 GB**, with
20.7 GB actually in use inside the container. The ~6 GB difference is the
whiteouted base-image content, which is what `FLATTEN=1` would reclaim.

The Autoware localrepo is `apt-get purge`d rather than `rm`ed, so dpkg and apt
stay consistent; it takes its `sources.list` and preferences pin with it, and
nothing cascades (verified: 0 packages removed, 333 Autoware debs still
installed, `ros2 pkg list` unchanged).

**`build/`, `src/` and `install/` are all gone** since 2026-09-24, with the
build that produced them. While the image shipped a build, `build/` and `src/`
had to stay however tempting 1.5 GB was: `just build` passes
`--symlink-install`, so the 25 MB `install/` tree was 1071 symlinks pointing back
into them, and deleting either emptied the workspace with no error at all. That
constraint still binds `:sim`.

### TensorRT was installed twice, and PyYAML is why

6.9 GB of the original image was two TensorRTs:

- **apt `libnvinfer10` 10.16.1.11+cuda13.2**, 2.5 GB, from `install-tensorrt.sh`.
- **`/opt/tensorrt/10.8.0`**, 4.4 GB, from the `tensorrt-runtime` step, to
  repair the engine-ABI mismatch the first install had just created.

The image's own apt history names the cause exactly:

```
Commandline: apt-get install -y --no-install-recommends \
             libnvinfer10 libnvinfer-plugin10 libnvonnxparsers10
```

**Bare package names.** `pinned_packages()` should have asked for
`libnvinfer10=10.8.0.43-1+cuda12.8`, and that version *is* in NVIDIA's
`ubuntu2204` repo -- all three packages offer it. The pin did not fail for want
of a candidate; it never ran.

`ENGINE_ABI` is read with `get-version.sh`, which parses `versions.yaml` using
**PyYAML**, and a clean machine has no PyYAML. In this image `python3-yaml`
arrived at **21:43**; the TensorRT step ran at **18:02**. So `get-version.sh`
failed, `2>/dev/null || true` swallowed it, `ENGINE_ABI` was empty, the pin
degraded silently to bare names, and apt took the newest.

The degradation was invisible: no warning, and an image that works, because the
second TensorRT that `tensorrt-runtime` installed shadows the wrong one through
`LD_LIBRARY_PATH`. The cost was 4.4 GB and a step whose only job was repairing
the previous step.

Both halves are now fixed:

- `install-tensorrt.sh` installs `python3-yaml` when it is missing rather than
  degrading past it, reads the version lazily so a machine that already has
  TensorRT still exits at tier 1 without an `apt-get update`, and prints a loud
  warning naming the consequence if it ends up unpinned anyway.
- `install-tensorrt-runtime.sh` skips when the **system** TensorRT is already the
  pinned version. It previously checked only whether `/opt/tensorrt/<version>`
  existed, so it would extract a second copy of libraries already installed.

Verified on the exact base image that failed: from a clean
`nvidia/cuda:12.8.1-cudnn-devel-ubuntu22.04` with no PyYAML, the pin now resolves
`10.8.0.43-1+cuda12.8` for all three packages.

**Both verified on the next build.** The image now carries
`libnvinfer10 10.8.0.43-1+cuda12.8` -- the pinned engine ABI, not 10.16 -- and
`/opt/tensorrt` does not exist at all, because `tensorrt-runtime` found the
system TensorRT already correct and skipped. The 6.9 GB duplication is gone.

That build also exposed a third instance of the same assumption, and this one
was fatal rather than silent: `registry.py` reads `versions.yaml` at import
time, so `setup.sh` died 0.25 s in with `ModuleNotFoundError: No module named
'yaml'`. Ubuntu 22.04 ships python3 without PyYAML and nothing here installed
it. `setup/setup.sh` now installs it before handing over to `main.py`.

## The simulations use the stock `autoware.rviz`

Decided deliberately, against this repository's own measurements, so do not
"fix" it by pointing `just sim planning` at `lightweight.rviz`.

`lightweight.rviz` is the stock layout with the map point cloud display turned off.
It renders at 31 fps where the stock layout manages 2, and the gap is entirely
that one display -- it holds even an RTX 5090 to 10 fps. But hiding the map is
the wrong trade for a first look: watching the live scan settle onto the map is the
thing the logging simulation exists to show, and a layout with the map hidden
shows a scan floating in nothing.

The cost is real and lands on the user: on a laptop with no graphics path --
which on macOS is every laptop, since Hypervisor.framework exposes no vGPU --
the viewer runs at 2 fps. The pipeline itself is unaffected; NDT holds its full
10 Hz on four cores.

`lightweight.rviz` stays in the tree for anyone who wants it, and the entrypoint
still mentions it when it falls back to software rendering. Nothing selects it
automatically.

## Known gaps

The verification figures below (34/34 nodes, image sizes, RViz drawing the map)
were measured on the prebuilt image, now `:sim`. The current `desktop` has been
built but not re-verified end to end with a mounted checkout.

- **The arm64 image is built and verified**, at 11.2 GB -- less than half the
  amd64 image, which carries a CUDA `devel` base this one does not. The planning
  simulation reaches 34/34 nodes, 15/15 containers and 70/70 composables in it,
  a second shell sees 138 nodes and 564 topics, and RViz draws the lanelet
  network and the map point cloud. Built on an arm64 server, not a Jetson.
- **Autoware's TensorRT nodes need two stub libraries on arm64.** The Jetson
  build of `libnvinfer` links `libnvdla_compiler.so` and `libcudla.so.1`, which
  ship only in the L4T board-support package, so the loader refuses `libnvinfer`
  outright on Apple Silicon and every node linking TensorRT dies on dlopen.
  `install-tensorrt.sh` installs empty stubs where there is no
  `/etc/nv_tegra_release`. Nothing calls into them -- DLA is requested
  explicitly and Autoware builds GPU engines -- but this is the one place the
  arm64 image is not plain Autoware, so read the comment there before removing
  it.
- **The WSL `/dev/dxg` profile in `compose.yaml` is unverified** — written from
  Microsoft's documented requirements, never run on a Windows host.
- **`autosdv.ps1` failed on the PowerShell Windows actually ships.** It was
  written and tested on PowerShell 7.x, where it works; on Windows PowerShell
  5.1 -- the default, the one a user has -- `$ErrorActionPreference = 'Stop'`
  turns a native command's stderr into a terminating `NativeCommandError`, and
  every `docker ... 2>$null` here writes to stderr routinely. The
  preference is now `Continue` and the exit codes are checked explicitly, which
  they already were. **Not verified on 5.1 from this side** -- there is no
  Windows machine here -- so the next Windows tester is the confirmation.
- **No 4-core measurement.** Most performance numbers are from a 32-thread
  workstation, four to eight times a user laptop. The one laptop-shaped
  measurement is 8 cores and 8 GB, below -- still not four.
- **`--container-mode observable` is what a laptop needs**, measured in an
  arm64 container pinned to 8 cores and 8 GB: all nodes ready in **7 s against
  ~90 s**, **3.09 GiB against 5.71 GiB**, 49 processes against 119. The default
  (`isolated`) forks one process per composable node; on a memory-capped Docker
  Desktop VM that gets nodes killed, which reads as scattered `signal 6
  (Aborted)` across unrelated nodes rather than as memory pressure. The
  launchers say so in their banner.
- **`libnvinfer10` is a 1.8 GB download** on a native install, 2.6 GB
  installed. An argument for the container over a native setup.
- **The amd64 image is built and verified**, at 26.7 GB. The planning
  simulation reaches 34/34 nodes, 15/15 containers and 70/70 composables in it,
  and a screenshot of its desktop shows the lanelet network, the map point
  cloud, a live AutowareStatePanel and TF axes.
- **RViz draws nothing for about 90 seconds after `Startup complete`.** The
  first screenshot of a fresh run is a black viewport; this is load time, not a
  failure. Worth knowing before anyone debugs it.

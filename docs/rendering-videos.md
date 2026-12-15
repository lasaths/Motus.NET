# Render videos of Motus results

This guide tells you how to make a video, a still, and a storyboard from real Motus output. All videos show planning and preview only. They do not control a robot.

## Rules

1. Use Three.js. Do not use matplotlib.
2. Use data from real solver or planner output only. Write that output to a JSON file first (a plan, a frames file, or a scene file). Do not type values by hand.
3. Keep the kinematics, poses and lock states exactly as in the JSON. Do not re-orient the world frame. The world frame is +Z up.
4. Use the Dark studio look. Do not change it per video.
5. Render and check stills before you render the full video.

## The look

| Item | Value |
| --- | --- |
| Background | Dark `#111214` |
| Side panes (Annotated) | `#15171A` with 1 px lines `#282B31` |
| Locked grippers and accents | Matte Signal Vermilion `#E64A19` |
| Open grippers | Matte graphite |
| Bamboo and timber | Low-sheen matte (high roughness, no metal) |
| Fixed host posts | Vertical, base on the ground at z = 0 |

Do not use yellow. Keep the text short.

## The three outputs

Make all three for each result.

1. **Clean.** One 16:9 hero view. Only a quiet stage label.
2. **Annotated.** A hero view and two side panes: PLAN VIEW and ELEVATION. It also shows stage labels and numbers.
3. **Storyboard.** One PNG with key frames in time order.

Video format for all videos: 1920 x 1080 pixels, 30 fps, H.264, `yuv420p`.

## Timeline styles

The Warren truss renderer (`tools/studio/`) draws a task timeline under the hero view. You choose the style with `--timeline`:

- `simple` (style A): a 2 px hairline. The active task is vermilion.
- `detailed` (style C): a segmented bar. One segment is one task.
- `off`: no timeline.

Clean uses `simple` by default. Annotated uses `detailed` by default. See `tools/studio/README.md` for all flags.

The deformation renderer (`tools/video/deformation/`) has no task timeline. It has its own fixed phases: title, build stages, mount, joint path, limit check, end.

## Two pipelines

| Pipeline | Use it for | Folder |
| --- | --- | --- |
| Warren truss studio | Task plans (pick, place, walk) | `tools/studio/` |
| Deformation video | Structure load and deflection with a robot on it | `tools/video/deformation/` |

The rest of this guide describes the deformation pipeline. It has four steps: harness, stills, videos, and storyboard.

## Before you start

- .NET SDK 8 or later.
- Node.js 18 or later.
- Google Chrome or Chromium. Set `CHROME_PATH` if it is not at `/usr/bin/google-chrome`.
- `ffmpeg`.
- Python 3 with Pillow (for the storyboard).

Run all commands from the repository root. The viewer uses `tools/studio/vendor/three.r128.min.js`.

## Step 1: Run the solver and write the data

The harness is a small C# program. It is not part of the Motus.NET libraries. It builds a frame, runs the real staged solver and the trajectory check, and writes one JSON file.

```
mkdir -p tools/video/deformation/out
dotnet run --project tools/video/deformation/harness -c Release -- tools/video/deformation/harness/ur10e_mass.urdf tools/video/deformation/out/demo.json
```

The harness prints a short summary. Read it. Check that it says `valid(all, stress) True`, or that the failure is the one you want to show.

The JSON file holds the member geometry, the stages, one record for each path sample, and the limit check. The file is about 1.5 MB. The viewer reads only this file.

To show other structure data, change `Program.cs`. Then run the harness again. Never edit the JSON file by hand.

## Step 2: Check stills

Render stills first. The `--stills` option takes frame numbers or the key names `stage`, `mid` and `limit`.

```
node tools/video/deformation/render/render.mjs --scene tools/video/deformation/out/demo.json --mode annotated --stills stage,mid,limit --outdir tools/video/deformation/out
```

This writes `annotated_stage.png`, `annotated_mid.png` and `annotated_limit.png`. Open them and check:

- The structure and the robot are fully inside the frame.
- The members are vermilion where the utilisation is high.
- The text does not overlap anything.
- The PLAN VIEW and ELEVATION panes show the same state as the hero view.
- The numbers are the same as in the harness summary.

Do not render the full video until the stills are correct. Repeat with `--mode clean` for the Clean video.

## Step 3: Render the videos

Chrome runs without a window. It uses software WebGL (SwiftShader). The script takes a screenshot of each frame and sends it to `ffmpeg`. A full video takes several minutes.

```
node tools/video/deformation/render/render.mjs --scene tools/video/deformation/out/demo.json --mode clean --video tools/video/deformation/out/deformation_clean.mp4
node tools/video/deformation/render/render.mjs --scene tools/video/deformation/out/demo.json --mode annotated --video tools/video/deformation/out/deformation_annotated.mp4
```

The `ffmpeg` step is fixed in `render.mjs`: `-framerate 30 -c:v libx264 -preset medium -crf 18 -pix_fmt yuv420p -movflags +faststart`. The demo has 1152 frames. That is 38.4 s.

Check each file with `ffprobe`. The resolution must be 1920 x 1080. The frame rate must be 30. The pixel format must be `yuv420p`.

## Step 4: Make the storyboard

Take 8 stills at key frames. Use frame numbers. Then tile them.

```
for f in 100 300 500 600 700 800 900 1060; do node tools/video/deformation/render/render.mjs --scene tools/video/deformation/out/demo.json --mode clean --stills $f --outdir tools/video/deformation/out; done
python3 tools/video/deformation/render/storyboard.py tools/video/deformation/out/storyboard.png tools/video/deformation/out/clean_{100,300,500,600,700,800,900,1060}.png
```

The tiler makes 4 columns of 640 x 360 panels on the Dark background. Look at the PNG before you use it.

## True scale and exaggerated values

Say this in the caption. The viewer also prints it in the lower right corner.

| Value | Scale |
| --- | --- |
| Member deflection | **Exaggerated x100** (`S` in `viewer.html`) |
| Robot base movement | Exaggerated with the structure (x100) |
| Robot tilt | True scale |
| Numbers in the text (max deflection, TCP drift, grip load) | True values from the solver, in mm and N |
| Utilisation colour | Stress divided by the stress limit (40 MPa in the demo). The ramp is fixed at 0 to 0.2 and clips above 0.2 |
| Faint lines | The undeformed shape |

## Inputs that are demo values

The section (a timber tube), the material values, the 4 kg payload and the masses in `ur10e_mass.urdf` are demo inputs. They are not data of a real project or a vendor. Check them before you quote a result.

## What to report after a render

1. The paths of the files.
2. The `ffprobe` result for each video.
3. What you did not check (for example: not every frame).
4. Risks (for example: demo values, exaggerated deflection).

## Do not commit

Do not commit videos, stills, or `out/` folders. `tools/video/deformation/out/` is in `.gitignore`.

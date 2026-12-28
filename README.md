# Rayforge simulators

Two small Python programs to try out [Rayforge](https://github.com/rayforge-org/rayforge)
without a laser cutter. Together they imitate a Creality Falcon A1 Pro:

| Folder | What it simulates |
| --- | --- |
| [`laser-simulator`](laser-simulator) | The laser controller: accepts G-code from Rayforge and draws the result on screen |
| [`camera-simulator`](camera-simulator) | The built-in camera: returns real photos taken by a Falcon A1 Pro |

You can use them separately. This is a hobby project, not made by or connected
to Creality or the Rayforge project.

**No real laser is involved, but do check which machine is selected in Rayforge
before you start a job.**

## Requirements

- Python 3.10 or newer
- Laser simulator: Tkinter, which comes with most Python installations but cannot
  be installed with pip. On Debian/Ubuntu: `sudo apt install python3-tk`
- Camera simulator: Flask, installed in the steps below

The steps below use a virtual environment for each simulator. On Windows, use
`.venv\Scripts\` instead of `.venv/bin/`.

## Laser simulator

![Laser simulator with seven burned circles and a power test](screenshots/laser-simulator.png)

```bash
cd laser-simulator
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
.venv/bin/python laser-simulator-telnet.py
```

It needs no extra packages, so running it with your normal Python works too.

A window opens, and the simulator listens on `127.0.0.1` port `2323`. It speaks
a small part of the GRBL protocol, enough for Rayforge to connect, home, jog and
run jobs.

- The window shows the position, laser and fan state, the burned lines, and logs
  of the commands and all network traffic.
- Zoom with the scroll wheel, pan by dragging with the middle mouse button.
- **Simulate burn intensity** draws lines darker with more power or less speed.
- **High-speed preview** speeds up the drawing by the **Preview speed** factor,
  so set that higher than 1.
- **Clear work area** removes the burned lines.
- Autofocus (`$HZ1`) is imitated by moving to the centre of the work area.

The settings are in `laser-simulator-config.json`. Most can be changed in the
window; click **Save settings** to keep them. The work area is 400 x 400 mm. Set
it to 363 x 273 mm to match the Falcon A1 Pro.

## Camera simulator

![Control page of the camera simulator](screenshots/camera-simulator.png)

```bash
cd camera-simulator
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
.venv/bin/python falcon_camera_sim.py
```

- Camera image, same path as on the real machine:
  <http://127.0.0.1:8080/media/getCapturePhoto>
- Control page: <http://127.0.0.1:8080/>

Rayforge keeps requesting images. On the control page you choose what it gets:

| Mode | Effect |
| --- | --- |
| Next image on every request | Steps through all photos (default) |
| Every image twice, then the next | The same, at half the speed |
| Manual | Stays on one photo until you click another one, or **Next** / **Previous** |

**Manual** is the easiest mode for calibration and alignment.

Options: `--dir` (folder with your own `.jpg` files), `--host` and `--port`.

### The photos

All photos are 1440 x 1080 pixels, in `camera-simulator/images`:

| Photos | Content | Use for |
| --- | --- | --- |
| `000`, `125` | Bed with 7 marked circles | Image alignment |
| `001` to `085` | ChArUco card in different places | Lens calibration |
| `090` to `120` | Dot card in different places | Lens calibration |

Centres of the circles in mm, measured from the front left corner of the work
area:

| Circle | X | Y |
| --- | --- | --- |
| Front left | 20 | 20 |
| Front right | 340 | 20 |
| Back left | 20 | 250 |
| Back right | 340 | 250 |
| Between front left and centre | 80 | 100 |
| Centre | 180 | 140 |
| Between centre and back right | 260 | 200 |

`camera-simulator/points.ryp` is a Rayforge project with circles at these
positions. Open it to check the alignment: they should cover the circles in the
photo.

## Set up a simulated Falcon A1 Pro in Rayforge

### 1. Add the machine

1. Start both simulators.
2. Open **Machine → Manage Machines…** and click **Add Machine**.
3. Pick the **Creality Falcon A1 Pro** profile and finish the wizard. Use a name
   that you cannot confuse with a real machine, such as `SIM Falcon A1 Pro`.
4. Select the new machine and open **Machine → Current Machine Settings →
   General**. Change these settings:

   | Setting | Value |
   | --- | --- |
   | Select driver | grblHAL (Telnet) |
   | Hostname or IP address | `127.0.0.1` |
   | Port | `2323` |
   | Poll device status during jobs | on |
   | Deadlock detection | off |

The laser simulator now shows that Rayforge is connected.

### 2. Connect the camera

1. Open **Machine → Current Machine Settings → Camera** and select
   **Falcon A1 Pro Camera**. If it is not there, click **+** and add a camera of
   the type **HTTP snapshot URL**.
2. Set **Source** to `http://127.0.0.1:8080/media/getCapturePhoto` and press
   Enter.
3. Turn on **Enabled**.

### 3. Calibrate the lens

1. Set the camera simulator to **Manual** and select photo `001`.
2. In Rayforge, start the **Camera Wizard**, continue to the lens calibration and
   choose **Automatic**.
3. Set the **Pattern Type** and geometry of the card, as listed below.
4. Click **Capture Frame**, select another photo in the simulator, wait until
   Rayforge shows it, and repeat. Use at least 8 photos, spread over the whole
   bed.
5. Click **Calibrate** and save the result.

ChArUco card, the recommended one:

| Field | Value |
| --- | --- |
| Columns | 5 |
| Rows | 7 |
| Square Size | 20 mm |
| Marker Size | 15 mm |

Dot card:

| Field | Value |
| --- | --- |
| Columns | 4 |
| Rows | 11 |
| Dot Spacing | 20 mm |
| Row Spacing | 10 mm |
| Row Offset | 10 mm |
| Dot Diameter | 8 mm |

Detecting the dot card in these photos needs a Rayforge version newer than
1.15.0-beta7, with
[pull request #1035](https://github.com/rayforge-org/rayforge/pull/1035).

### 4. Align the image

1. Select photo `000` in the camera simulator, still in **Manual** mode.
2. In the image alignment step, place a point on the centre of each circle and
   enter its position from the table above. Then click **Apply**.
3. Open `points.ryp` to check the result.

## Use from another computer

Both simulators only accept connections from the computer they run on. To allow
others, start the camera simulator with `--host 0.0.0.0`, and set `"host"` to
`"0.0.0.0"` in `laser-simulator-config.json`. They have no password or
encryption, so only do this on a network you trust.

## License

[MIT](LICENSE). This also covers the photos.

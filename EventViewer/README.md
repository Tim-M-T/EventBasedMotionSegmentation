# EventViewer — DVS Event Camera Data Explorer

A Blazor WebAssembly application for visualising Dynamic Vision Sensor (DVS) event data, with real-time time-windowing and motion compensation via constant-velocity warping.

---

## Prerequisites

- [.NET 8 SDK](https://dotnet.microsoft.com/download/dotnet/8.0)

---

## Running Locally

```bash
cd EventViewer
dotnet run
```

Then open your browser at `https://localhost:5001` (or the URL shown in the terminal).

---

## CSV Format

The viewer accepts CSV files with the following format:

```
timestamp_us, x, y, polarity
```

- **timestamp_us** — event timestamp in **microseconds** (integer)
- **x** — pixel column (float)
- **y** — pixel row (float)
- **polarity** — `1` = ON event, `0` = OFF event

Lines beginning with `#` are treated as comments and ignored.

**Example:**
```csv
# My DVS recording
# timestamp_us, x, y, polarity
0,120.0,80.5,1
150,121.2,80.1,1
320,119.8,81.0,0
```

---

## Features

### Time Window
- **Window Start** — slide or type to set the start time of the viewing window
- **Window Size** — controls the duration of the window
- Quick-jump buttons: Start / Mid / End of the full recording

### Motion Warp (Contrast Maximisation)
Enable warping to apply a **constant velocity compensation** to all events in the window.

Each event at time `t` is displaced by:
```
x_warped = x + vx * (t_ref - t)
y_warped = y + vy * (t_ref - t)
```

Where `t_ref` is the **warp target time**, selectable as:
- **Start** — beginning of the window
- **Middle** — centre of the window
- **End** — end of the window
- **Custom** — any arbitrary timestamp in µs

Set `vx` and `vy` in **pixels per second**.

### Display Options
- **Point Size** — rendered radius of each event dot
- **Opacity** — transparency of events
- **Show Grid** — reference grid and crosshair overlay
- **Color by Time** — colour events by their timestamp within the window (green → blue), rather than by polarity (green = ON, red = OFF)

---

## Architecture

```
EventViewer/
├── Models/
│   └── EventData.cs          # EventData record, WarpedEvent, WarpTargetMode enum
├── Services/
│   └── EventService.cs       # CSV parsing, windowing, warping logic
├── Pages/
│   └── Index.razor           # Main UI + Blazor component logic
├── Shared/
│   └── MainLayout.razor
├── wwwroot/
│   ├── css/app.css           # All styling
│   ├── js/canvas.js          # Canvas 2D rendering (JS interop)
│   ├── sample_events.csv     # Example data
│   └── index.html
├── App.razor
├── _Imports.razor
├── Program.cs
└── EventViewer.csproj
```

The rendering pipeline uses **Canvas 2D + JS Interop**:
- For datasets > 50,000 events with small point sizes, pixel-level `ImageData` rendering is used for performance
- For smaller datasets or larger points, `arc()` calls are used for anti-aliased circles

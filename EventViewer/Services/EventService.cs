using EventViewer.Models;

namespace EventViewer.Services;

public class EventService
{
    public List<EventData> AllEvents { get; private set; } = new();
    public bool HasData => AllEvents.Count > 0;
    public long MinTimestamp => HasData ? AllEvents[0].TimestampUs : 0;
    public long MaxTimestamp => HasData ? AllEvents[^1].TimestampUs : 0;
    public long TotalDurationUs => MaxTimestamp - MinTimestamp;
    public string LastLoadDiagnostics { get; private set; } = "";

    public void LoadFromCsv(string content)
    {
        var events = new List<EventData>();
        var inv = System.Globalization.CultureInfo.InvariantCulture;
        var floatStyle = System.Globalization.NumberStyles.Float;

        int totalLines = 0, commentLines = 0, blankLines = 0;
        int tsFail = 0, xFail = 0, yFail = 0, polFail = 0, colFail = 0;

        // Normalise all line endings
        var lines = content
            .Replace("\r\n", "\n")
            .Replace("\r", "\n")
            .Split('\n');

        foreach (var line in lines)
        {
            totalLines++;
            var trimmed = line.Trim();

            if (string.IsNullOrWhiteSpace(trimmed)) { blankLines++; continue; }
            if (trimmed.StartsWith('#') || trimmed.StartsWith('%')) { commentLines++; continue; }

            // Support comma OR whitespace/tab delimiters
            string[] parts;
            if (trimmed.Contains(','))
                parts = trimmed.Split(',');
            else
                parts = trimmed.Split(new char[] { ' ', '\t' }, StringSplitOptions.RemoveEmptyEntries);

            if (parts.Length < 4) { colFail++; continue; }

            var p0 = parts[0].Trim();
            var p1 = parts[1].Trim();
            var p2 = parts[2].Trim();
            var p3 = parts[3].Trim();

            // Timestamp: try integer first, then double (handles scientific notation e.g. 1.5e6)
            long ts;
            if (!long.TryParse(p0, out ts))
            {
                if (double.TryParse(p0, floatStyle, inv, out var tsD))
                    ts = (long)tsD;
                else { tsFail++; continue; }
            }
            ts *= 1000000; // Convert ms to us if needed (common in event data)
            
            if (!float.TryParse(p1, floatStyle, inv, out var x)) { xFail++; continue; }
            if (!float.TryParse(p2, floatStyle, inv, out var y)) { yFail++; continue; }

            // Polarity: accept 0/1, 0.0/1.0, true/false, on/off, pos/neg
            bool pol;
            if (float.TryParse(p3, floatStyle, inv, out var polF))
                pol = polF != 0f;
            else if (p3.Equals("true", StringComparison.OrdinalIgnoreCase) ||
                     p3.Equals("on", StringComparison.OrdinalIgnoreCase) ||
                     p3.Equals("pos", StringComparison.OrdinalIgnoreCase))
                pol = true;
            else if (p3.Equals("false", StringComparison.OrdinalIgnoreCase) ||
                     p3.Equals("off", StringComparison.OrdinalIgnoreCase) ||
                     p3.Equals("neg", StringComparison.OrdinalIgnoreCase))
                pol = false;
            else { polFail++; continue; }

            events.Add(new EventData(ts, x, y, pol));
        }

        events.Sort((a, b) => a.TimestampUs.CompareTo(b.TimestampUs));
        AllEvents = events;

        LastLoadDiagnostics =
            $"Lines: {totalLines} | Comments: {commentLines} | Blank: {blankLines} | " +
            $"Parsed OK: {events.Count} | " +
            $"Failures - cols<4: {colFail}, timestamp: {tsFail}, x: {xFail}, y: {yFail}, polarity: {polFail}";
    }

    public List<EventData> GetWindowedEvents(long windowStartUs, long windowSizeUs)
    {
        long end = windowStartUs + windowSizeUs;
        return AllEvents
            .Where(e => e.TimestampUs >= windowStartUs && e.TimestampUs <= end)
            .ToList();
    }

    public List<WarpedEvent> WarpEvents(
        List<EventData> events,
        long referenceTimeUs,
        float velocityX,
        float velocityY)
    {
        var result = new List<WarpedEvent>(events.Count);
        foreach (var ev in events)
        {
            double dtSeconds = (referenceTimeUs - ev.TimestampUs) / 1_000_000.0;
            float wx = ev.X + (float)(velocityX * dtSeconds);
            float wy = ev.Y + (float)(velocityY * dtSeconds);
            result.Add(new WarpedEvent(wx, wy, ev.Polarity, ev.TimestampUs));
        }
        return result;
    }

    public long GetWarpTargetTime(
        WarpTargetMode mode,
        long windowStartUs,
        long windowSizeUs,
        long arbitraryTimeUs)
    {
        return mode switch
        {
            WarpTargetMode.Start => windowStartUs,
            WarpTargetMode.Middle => windowStartUs + windowSizeUs / 2,
            WarpTargetMode.End => windowStartUs + windowSizeUs,
            WarpTargetMode.Arbitrary => arbitraryTimeUs,
            _ => windowStartUs
        };
    }
}
